/* SPDX-License-Identifier: BSD-3-Clause */
/* The ARM generic timer's virtual counter, the same on every core. */
#pragma once

#include <stdint.h>

#define COUNTER_HZ 8000000ull /* on this chip: 125 ns a tick */

static inline uint64_t counter(void)
{
    uint64_t now;
    asm volatile("isb; mrs %0, cntvct_el0" : "=r"(now));
    return now;
}
