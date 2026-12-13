/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _QCOM_SMBX_CHARGE_H
#define _QCOM_SMBX_CHARGE_H

#include <linux/types.h>

/* The PM660 gauge reports 1..100. Start 0 selects an automatic gap. */
static inline bool smb_thresholds_valid(int start, int end)
{
	return start >= 0 && start < end && end >= 2 && end <= 100;
}

static inline bool smb_should_hold(int start, int end, int capacity, bool held)
{
	if (end == 100)
		return false;
	if (capacity < 0 || capacity > 100)
		return held;
	if (!start)
		start = end > 5 ? end - 5 : 1;

	return held ? capacity > start : capacity >= end;
}

#endif
