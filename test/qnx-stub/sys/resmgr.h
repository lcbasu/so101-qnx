/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Host stand-in for QNX <sys/resmgr.h> (see ../README). */
#ifndef NTO_STUB_SYS_RESMGR_H
#define NTO_STUB_SYS_RESMGR_H

#include "../nto_stub.h"
#include "neutrino.h"

/* As in QNX: without a prior definition the handle and OCB are void,
 * which is how a wrong include order shows up as a compile error. */
#ifndef RESMGR_HANDLE_T
#define RESMGR_HANDLE_T void
#endif
#ifndef RESMGR_OCB_T
#define RESMGR_OCB_T void
#endif

struct _dispatch;
typedef struct _dispatch dispatch_t;

typedef struct _resmgr_context {
	int rcvid;
	struct _msg_info info;
	void *msg;
	dispatch_t *dpp;
	int id;
	unsigned msg_max_size;
	int status;
	int offset;
	int size;
	iov_t iov[1];
} resmgr_context_t;

enum _file_type { _FTYPE_ANY = 0 };

#define _IO_FLAG_RD 0x00000001
#define _IO_FLAG_WR 0x00000002

#define _IO_XTYPE_NONE 0x00u
#define _IO_XTYPE_OFFSET 0x05u
#define _IO_XTYPE_MASK 0xffu

struct _xtype_offset {
	off_t offset;
};

struct _io_connect {
	uint16_t type;
	uint16_t subtype;
	uint32_t file_type;
	uint16_t reply_max;
	uint16_t entry_max;
	uint32_t key;
	uint32_t handle;
	uint32_t ioflag;
	uint32_t mode;
	uint16_t sflag;
	uint16_t access;
	uint16_t zero;
	uint16_t path_len;
};

typedef union {
	struct _io_connect connect;
} io_open_t;

struct _io_read {
	uint16_t type;
	uint16_t combine_len;
	uint32_t nbytes;
	uint32_t xtype;
	uint32_t zero;
};

typedef union {
	struct _io_read i;
} io_read_t;

struct _io_write {
	uint16_t type;
	uint16_t combine_len;
	uint32_t nbytes;
	uint32_t xtype;
	uint32_t zero;
};

typedef union {
	struct _io_write i;
} io_write_t;

#define _IO_WRITE_GET_NBYTES(msg) ((size_t)(msg)->i.nbytes)
#define _IO_SET_READ_NBYTES(ctp, n) ((ctp)->status = (int)(n))
#define _IO_SET_WRITE_NBYTES(ctp, n) ((ctp)->status = (int)(n))

#define _RESMGR_NPARTS(n) (-(int)(n))
#define _RESMGR_CONNECT_NFUNCS 16u
#define _RESMGR_IO_NFUNCS 32u
#define _RESMGR_DETACH_ALL 0x0000u

typedef struct _resmgr_attr {
	unsigned flags;
	unsigned nparts_max;
	unsigned msg_max_size;
	int (*other_func)(resmgr_context_t *ctp, void *msg);
	unsigned reserved[4];
} resmgr_attr_t;

typedef struct _resmgr_connect_funcs {
	unsigned nfuncs;
	int (*open)(resmgr_context_t *ctp, io_open_t *msg,
		    RESMGR_HANDLE_T *handle, void *extra);
} resmgr_connect_funcs_t;

typedef struct _resmgr_io_funcs {
	unsigned nfuncs;
	int (*read)(resmgr_context_t *ctp, io_read_t *msg, RESMGR_OCB_T *ocb);
	int (*write)(resmgr_context_t *ctp, io_write_t *msg,
		     RESMGR_OCB_T *ocb);
	int (*close_ocb)(resmgr_context_t *ctp, void *reserved,
			 RESMGR_OCB_T *ocb);
} resmgr_io_funcs_t;

int resmgr_attach(dispatch_t *dpp, resmgr_attr_t *attr, const char *path,
		  enum _file_type file_type, unsigned flags,
		  const resmgr_connect_funcs_t *connect_funcs,
		  const resmgr_io_funcs_t *io_funcs, RESMGR_HANDLE_T *handle);
int resmgr_detach(dispatch_t *dpp, int id, unsigned flags);
ssize_t resmgr_msgget(resmgr_context_t *ctp, void *msg, size_t size,
		      size_t offset);

#endif
