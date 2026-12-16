/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Host stand-in for QNX <sys/trace.h> (see ../README). */
#ifndef NTO_STUB_SYS_TRACE_H
#define NTO_STUB_SYS_TRACE_H

#define _NTO_TRACE_USERFIRST 0

int trace_logi(int code, unsigned d1, unsigned d2);

#endif
