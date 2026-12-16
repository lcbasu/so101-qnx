/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Host stand-in for QNX <sys/iofunc.h> (see ../README). */
#ifndef NTO_STUB_SYS_IOFUNC_H
#define NTO_STUB_SYS_IOFUNC_H

#ifndef IOFUNC_ATTR_T
#define IOFUNC_ATTR_T struct _iofunc_attr
#endif
#ifndef IOFUNC_OCB_T
#define IOFUNC_OCB_T struct _iofunc_ocb
#endif
#ifndef RESMGR_HANDLE_T
#define RESMGR_HANDLE_T IOFUNC_ATTR_T
#endif
#ifndef RESMGR_OCB_T
#define RESMGR_OCB_T IOFUNC_OCB_T
#endif

#include "resmgr.h"

#define IOFUNC_ATTR_ATIME 0x00000002u
#define IOFUNC_ATTR_CTIME 0x00000004u
#define IOFUNC_ATTR_MTIME 0x00000008u

struct _iofunc_mount;

typedef struct _iofunc_attr {
	struct _iofunc_mount *mount;
	uint32_t flags;
	int32_t lock_tid;
	uint16_t lock_count;
	uint16_t count;
	uint16_t rcount;
	uint16_t wcount;
	off_t nbytes;
	ino_t inode;
	uid_t uid;
	gid_t gid;
	mode_t mode;
} iofunc_attr_t;

typedef struct _iofunc_ocb {
	IOFUNC_ATTR_T *attr;
	int32_t ioflag;
	off_t offset;
	uint16_t sflag;
	uint16_t flags;
} iofunc_ocb_t;

#define _IOFUNC_NFUNCS 2u

typedef struct _iofunc_funcs {
	unsigned nfuncs;
	IOFUNC_OCB_T *(*ocb_calloc)(resmgr_context_t *ctp, IOFUNC_ATTR_T *attr);
	void (*ocb_free)(IOFUNC_OCB_T *ocb);
} iofunc_funcs_t;

typedef struct _iofunc_mount {
	uint32_t flags;
	uint32_t conf;
	dev_t dev;
	int32_t blocksize;
	iofunc_funcs_t *funcs;
} iofunc_mount_t;

void iofunc_func_init(unsigned nconnect, resmgr_connect_funcs_t *connect,
		      unsigned nio, resmgr_io_funcs_t *io);
void iofunc_attr_init(iofunc_attr_t *attr, mode_t mode, iofunc_attr_t *dattr,
		      struct _client_info *info);
int iofunc_open(resmgr_context_t *ctp, io_open_t *msg, iofunc_attr_t *attr,
		iofunc_attr_t *dattr, struct _client_info *info);
int iofunc_ocb_attach(resmgr_context_t *ctp, io_open_t *msg,
		      iofunc_ocb_t *ocb, iofunc_attr_t *attr,
		      const resmgr_io_funcs_t *io_funcs);
int iofunc_read_verify(resmgr_context_t *ctp, io_read_t *msg,
		       iofunc_ocb_t *ocb, int *nonblock);
int iofunc_write_verify(resmgr_context_t *ctp, io_write_t *msg,
			iofunc_ocb_t *ocb, int *nonblock);
int iofunc_close_ocb_default(resmgr_context_t *ctp, void *reserved,
			     iofunc_ocb_t *ocb);

#endif
