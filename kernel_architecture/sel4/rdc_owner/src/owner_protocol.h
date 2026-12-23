/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * Calls to the RDC's owner. The endpoint capability says that a process may
 * call at all, and the badge on it says who the caller is:
 *
 * - The manager may make every call.
 * - A device's driver may read the violations of its device's own domain, which
 *   it could not see otherwise, since a refused transfer looks like a good one.
 *   Every other call of a driver is refused.
 * - Any other badge, or none, is refused.
 *
 * A message carries exactly the arguments listed. An answer's label is an
 * rdc_error_t.
 */
#pragma once

#include "rdc.h"

#define OWNER_BADGE_MANAGER        0x1ul
#define OWNER_BADGE_DRIVER(domain) (0x100ul | (domain))

enum {
    OWNER_CHECK = 1,      /* is everything set as it should be? answers an rdc_difference_t */
    OWNER_ASSIGN = 2,     /* bus master, domain */
    OWNER_OPEN = 3,       /* address, length, domain, rights; answers a handle */
    OWNER_CLOSE = 4,      /* handle */
    OWNER_RETIRE = 5,     /* domain */
    OWNER_VIOLATIONS = 6, /* 1 to clear them, which only the manager may; answers RDC_RECORDS words */
#ifdef RDC_WATCH
    OWNER_WATCH = 7,      /* see watch.h */
#endif
};
