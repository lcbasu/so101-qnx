/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/*
 * The bus half of one control cycle, shared by the QNX loop thread and the
 * host tests: read what the plan asks for, and write what the control core
 * decided. The decision itself (so101_ctl_step) happens in between, under
 * whatever lock the caller uses.
 */
#ifndef SO101_CYCLE_H
#define SO101_CYCLE_H

#include "scs_bus.h"
#include "so101_ctl.h"

/* Decode one 8-byte feedback block (position .. temperature). */
void so101_decode_feedback(const uint8_t *fb, struct so101_obs *obs, int j);

/* Sync-read the planned joints and probe the faulted one, if any. Joints
 * that gave no usable reply have obs->ok[j] false. Returns the sync-read
 * round trip in microseconds as measured by now_us(). */
uint32_t so101_cycle_read(struct scs_bus *bus, const uint8_t ids[SO101_NJOINT],
			  const struct so101_plan *plan, struct so101_obs *obs,
			  uint64_t (*now_us)(void));

/* Goals first, then torque changes: a joint being energised must already
 * hold its present position in its goal register. */
void so101_cycle_write(struct scs_bus *bus, const uint8_t ids[SO101_NJOINT],
		       const struct so101_cmd *cmd);

/* Read every servo once at start-up: present position and torque state.
 * Returns how many answered. */
int so101_cycle_scan(struct scs_bus *bus, const uint8_t ids[SO101_NJOINT],
		     struct so101_obs *present, bool torque_on[SO101_NJOINT]);

#endif /* SO101_CYCLE_H */
