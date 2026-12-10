#include "ats_probe.h"

#define REG_ID      0x00
#define REG_IOVA    0x08
#define REG_REQUEST 0x10
#define REG_PERM    0x18
#define REG_ADDR    0x20
#define REG_COUNT   0x28

#define ATS_PROBE_ID 0x41545350ull

static inline uint64_t rd(ats_probe_t *p, int off)
{
    return *(volatile uint64_t *)(p->regs + off);
}

static inline void wr(ats_probe_t *p, int off, uint64_t v)
{
    *(volatile uint64_t *)(p->regs + off) = v;
}

int ats_probe_init(ats_probe_t *p, void *regs)
{
    p->regs = regs;
    return rd(p, REG_ID) == ATS_PROBE_ID ? 0 : -1;
}

int ats_probe_request(ats_probe_t *p, uint64_t iova, ats_answer_t *a)
{
    a->perm = 0;
    a->addr = 0;
    uint64_t before = rd(p, REG_COUNT);
    wr(p, REG_IOVA, iova);
    wr(p, REG_REQUEST, 1);
    if (rd(p, REG_COUNT) != before + 1) {
        return -1;
    }
    a->perm = rd(p, REG_PERM);
    a->addr = rd(p, REG_ADDR);
    return 0;
}
