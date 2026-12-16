/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Host stand-in for QNX <secpol/secpol.h> (see ../README). The shapes
 * follow the driver's calls; VERIFY.md S1-S3 track the real ones. */
#ifndef NTO_STUB_SECPOL_SECPOL_H
#define NTO_STUB_SECPOL_SECPOL_H

#include "../nto_stub.h"

struct secpol_file;
typedef struct secpol_file secpol_file_t;
struct secpol_permission;
typedef struct secpol_permission secpol_permission_t;

secpol_permission_t *secpol_get_permission(secpol_file_t *handle,
					   const char *class_name,
					   const char *perm_name,
					   unsigned flags);
int secpol_type_id(void);
int secpol_check_permission(const struct _msg_info *info, int type_id,
			    const secpol_permission_t *perm);

#endif
