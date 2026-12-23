/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * The RDC's owner: a process that holds the only capabilities to the RDC's
 * registers and to those of the CSU, which decides who may reach the RDC. The
 * CSU's page is held so that nobody else can have it, and is not mapped.
 *
 * It closes everything to the device domains before it answers its first call.
 *
 * argv[0]: endpoint slot; argv[1]: virtual address of the RDC's page;
 * argv[2], argv[3]: start and end of the memory that may be given to devices.
 */
#include <stdlib.h>

#include <sel4/sel4.h>

#include "owner_protocol.h"
#ifdef RDC_WATCH
#include "watch.h"
#endif

static volatile uint32_t *rdc_page;

uint32_t rdc_read(uint32_t offset)
{
    return rdc_page[offset / 4];
}

void rdc_write(uint32_t offset, uint32_t value)
{
    rdc_page[offset / 4] = value;
}

typedef struct {
    rdc_error_t error;
    seL4_Word words;
} answer_t;

static answer_t violations(bool clear, bool all, uint32_t domain)
{
    uint32_t record[RDC_RECORDS];
    rdc_error_t error = rdc_violations(record, clear);
    if (error) {
        return (answer_t) { error, 0 };
    }
    for (uint32_t i = 0; i < RDC_RECORDS; i++) {
        bool shown = all || (record[i] & RDC_STATUS_DENIED && RDC_STATUS_DOMAIN(record[i]) == domain);
        seL4_SetMR(i, shown ? record[i] : 0);
    }
    return (answer_t) { RDC_OK, RDC_RECORDS };
}

static answer_t serve_driver(seL4_Word domain, seL4_Word call, seL4_Word length)
{
    if (call != OWNER_VIOLATIONS || length != 1 || seL4_GetMR(0) != 0) {
        return (answer_t) { RDC_E_CALLER, 0 };
    }
    return violations(false, false, (uint32_t)domain);
}

static answer_t serve_manager(seL4_Word call, seL4_Word length)
{
    const seL4_Word a = seL4_GetMR(0), b = seL4_GetMR(1), c = seL4_GetMR(2), d = seL4_GetMR(3);
    uint64_t handle;
    rdc_error_t error;

    /* Words that a message does not carry hold what an earlier one left. */
    if (call == OWNER_CHECK && length == 0) {
        error = rdc_check();
        rdc_difference_t difference = rdc_first_difference();
        seL4_SetMR(0, difference.offset);
        seL4_SetMR(1, difference.expected);
        seL4_SetMR(2, difference.found);
        return (answer_t) { error, 3 };
    } else if (call == OWNER_ASSIGN && length == 2) {
        return (answer_t) { rdc_assign(a, b), 0 };
    } else if (call == OWNER_OPEN && length == 4) {
        error = rdc_open(a, b, c, d, &handle);
        if (error) {
            return (answer_t) { error, 0 };
        }
        seL4_SetMR(0, handle);
        return (answer_t) { RDC_OK, 1 };
    } else if (call == OWNER_CLOSE && length == 1) {
        return (answer_t) { rdc_close(a), 0 };
    } else if (call == OWNER_RETIRE && length == 1) {
        return (answer_t) { rdc_retire(a), 0 };
    } else if (call == OWNER_VIOLATIONS && length == 1 && a <= 1) {
        return violations(a, true, 0);
#ifdef RDC_WATCH
    } else if (call == OWNER_WATCH && length == 4) {
        error = watch_close(a, b, c, d);
        return (answer_t) { error, WATCH_WORDS };
#endif
    }
    return (answer_t) { RDC_E_CALL, 0 };
}

static answer_t serve(seL4_Word badge, seL4_Word call, seL4_Word length)
{
    if (badge == OWNER_BADGE_MANAGER) {
        return serve_manager(call, length);
    }
    for (seL4_Word domain = RDC_M7_DOMAIN + 1; domain < RDC_DOMAINS; domain++) {
        if (badge == OWNER_BADGE_DRIVER(domain)) {
            return serve_driver(domain, call, length);
        }
    }
    return (answer_t) { RDC_E_CALLER, 0 };
}

int main(int argc, char **argv)
{
    seL4_CPtr ep = strtoul(argv[0], NULL, 10);
    rdc_page = (volatile uint32_t *)strtoul(argv[1], NULL, 10);
    /* If this fails, every call is refused, the check included. */
    rdc_start(strtoul(argv[2], NULL, 10), strtoul(argv[3], NULL, 10));

    seL4_Word badge;
    seL4_MessageInfo_t info = seL4_Recv(ep, &badge);
    for (;;) {
        answer_t answer = serve(badge, seL4_MessageInfo_get_label(info),
                                seL4_MessageInfo_get_length(info));
        info = seL4_ReplyRecv(ep, seL4_MessageInfo_new(answer.error, 0, 0, answer.words), &badge);
    }
}
