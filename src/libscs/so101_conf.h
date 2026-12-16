/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/*
 * /etc/so101/limits.conf: one line per joint, every key required.
 *
 *   # joint      limits, same words as /dev/so101/<joint>/limits
 *   elbow_flex   min 1024 max 3010 speed 1800/s accel 40 rest 3000 hold on
 *
 * Blank lines and lines starting with # are ignored. Every joint must
 * appear exactly once; anything else is rejected with the line number, so a
 * typo can never leave a joint without limits.
 */
#ifndef SO101_CONF_H
#define SO101_CONF_H

#include "so101_joint.h"

#include <stddef.h>

/* Returns 0 and fills lim[], or -1 with a message in err. */
int so101_conf_parse(const char *text, size_t n,
		     struct so101_limits lim[SO101_NJOINT], char *err,
		     size_t errlen);

#endif /* SO101_CONF_H */
