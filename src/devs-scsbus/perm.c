/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/*
 * Custom permissions through QNX security policies (secpol). The policy in
 * etc/secpol/so101.pol declares class so101 and grants each client type a
 * subset; the AI client (so101_ai_t) gets read and write_goal only.
 *
 * With no policy loaded, secpol_check_permission() falls back to the
 * SECPOL_so101_<perm>_GID / SECPOL_so101_GID / SECPOL_GID environment
 * variables of this process, then to "the client is root".
 */
#include "driver.h"

#include <secpol/secpol.h>

static const char *const perm_names[PERM_COUNT] = {
	[PERM_READ] = "read",
	[PERM_WRITE_GOAL] = "write_goal",
	[PERM_WRITE_LIMITS] = "write_limits",
	[PERM_TORQUE] = "torque",
	[PERM_WRITE_ID] = "write_id",
};

static secpol_permission_t *perms[PERM_COUNT];

int drv_perm_init(void)
{
	for (int i = 0; i < PERM_COUNT; i++) {
		perms[i] = secpol_get_permission(NULL, "so101", perm_names[i],
						 0);
		if (!perms[i])
			return -1;
	}
	return 0;
}

bool drv_perm_allows(resmgr_context_t *ctp, enum drv_perm perm)
{
	return secpol_check_permission(&ctp->info, secpol_type_id(),
				       perms[perm]) == 0;
}

const char *drv_perm_name(enum drv_perm perm)
{
	return perm_names[perm];
}
