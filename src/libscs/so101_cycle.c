/* SPDX-License-Identifier: MIT OR Apache-2.0 */
#include "so101_cycle.h"

#include <string.h>

void so101_decode_feedback(const uint8_t *fb, struct so101_obs *obs, int j)
{
	obs->ok[j] = true;
	obs->pos[j] = scs_decode_sm(scs_get_u16(&fb[0]), SCS_POSITION_SIGN_BIT);
	obs->load[j] = scs_decode_sm(scs_get_u16(&fb[4]),
				     SCS_LOAD_DIRECTION_BIT);
	obs->volt[j] = fb[6];
	obs->temp[j] = fb[7];
}

uint32_t so101_cycle_read(struct scs_bus *bus, const uint8_t ids[SO101_NJOINT],
			  const struct so101_plan *plan, struct so101_obs *obs,
			  uint64_t (*now_us)(void))
{
	uint8_t list[SO101_NJOINT], fb[SO101_NJOINT * SCS_FEEDBACK_LEN];
	int res[SO101_NJOINT], map[SO101_NJOINT];
	size_t n = 0;
	uint64_t t0, t1;

	memset(obs, 0, sizeof *obs);
	for (int j = 0; j < SO101_NJOINT; j++) {
		if (!plan->read[j])
			continue;
		list[n] = ids[j];
		map[n] = j;
		n++;
	}
	t0 = now_us();
	if (n > 0)
		(void)scs_bus_sync_read(bus, list, n, SCS_FEEDBACK_ADDR,
					SCS_FEEDBACK_LEN, fb, res);
	t1 = now_us();
	for (size_t i = 0; i < n; i++)
		if (res[i] == SCS_OK)
			so101_decode_feedback(&fb[i * SCS_FEEDBACK_LEN], obs,
					      map[i]);
	if (plan->probe >= 0 && plan->probe < SO101_NJOINT) {
		uint8_t one[SCS_FEEDBACK_LEN];
		if (scs_bus_read(bus, ids[plan->probe], SCS_FEEDBACK_ADDR, one,
				 sizeof one, NULL) == SCS_OK)
			so101_decode_feedback(one, obs, plan->probe);
	}
	return t1 > t0 ? (uint32_t)(t1 - t0) : 0;
}

void so101_cycle_write(struct scs_bus *bus, const uint8_t ids[SO101_NJOINT],
		       const struct so101_cmd *cmd)
{
	uint8_t list[SO101_NJOINT], data[SO101_NJOINT * SCS_COMMAND_LEN];
	size_t n = 0;

	for (int j = 0; cmd->send && j < SO101_NJOINT; j++) {
		uint8_t *p = &data[n * SCS_COMMAND_LEN];
		if (!cmd->write[j])
			continue;
		list[n] = ids[j];
		scs_put_u16(&p[0], scs_encode_sm(cmd->goal[j],
						 SCS_POSITION_SIGN_BIT));
		scs_put_u16(&p[2], 0); /* goal time: unused, speed governs */
		scs_put_u16(&p[4], cmd->speed[j]);
		n++;
	}
	if (n > 0)
		(void)scs_bus_sync_write(bus, list, n, SCS_COMMAND_ADDR, data,
					 SCS_COMMAND_LEN);
	for (int j = 0; j < SO101_NJOINT; j++)
		if (cmd->set_torque[j])
			(void)scs_bus_write_u8(bus, ids[j], SCS_REG_TORQUE_ENABLE,
					       cmd->torque[j] ? 1 : 0);
}

int so101_cycle_scan(struct scs_bus *bus, const uint8_t ids[SO101_NJOINT],
		     struct so101_obs *present, bool torque_on[SO101_NJOINT])
{
	int answered = 0;

	memset(present, 0, sizeof *present);
	for (int j = 0; j < SO101_NJOINT; j++) {
		uint8_t fb[SCS_FEEDBACK_LEN], torque;
		torque_on[j] = false;
		if (scs_bus_read(bus, ids[j], SCS_FEEDBACK_ADDR, fb, sizeof fb,
				 NULL) != SCS_OK ||
		    scs_bus_read(bus, ids[j], SCS_REG_TORQUE_ENABLE, &torque, 1,
				 NULL) != SCS_OK)
			continue;
		so101_decode_feedback(fb, present, j);
		torque_on[j] = torque != 0;
		answered++;
	}
	return answered;
}
