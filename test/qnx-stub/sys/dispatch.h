/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Host stand-in for QNX <sys/dispatch.h> (see ../README). */
#ifndef NTO_STUB_SYS_DISPATCH_H
#define NTO_STUB_SYS_DISPATCH_H

#include "resmgr.h"

#define DISPATCH_FLAG_NOLOCK 0x00000001u

typedef union _dispatch_context {
	resmgr_context_t resmgr_context;
} dispatch_context_t;

dispatch_t *dispatch_create_channel(int chid, unsigned flags);
dispatch_context_t *dispatch_context_alloc(dispatch_t *dpp);
void dispatch_context_free(dispatch_context_t *ctp);
dispatch_context_t *dispatch_block(dispatch_context_t *ctp);
int dispatch_handler(dispatch_context_t *ctp);

#endif
