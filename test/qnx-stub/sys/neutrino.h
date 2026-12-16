/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Host stand-in for QNX <sys/neutrino.h> (see ../README). */
#ifndef NTO_STUB_SYS_NEUTRINO_H
#define NTO_STUB_SYS_NEUTRINO_H

#include "../nto_stub.h"

#define _NTO_CHF_PRIVATE 0x00200000u
#define _NTO_SIDE_CHANNEL 0x40000000u
#define _PULSE_CODE_MINAVAIL 0

struct _pulse {
	uint16_t type;
	uint16_t subtype;
	int8_t code;
	uint8_t zero[3];
	union sigval value;
	int32_t scoid;
};

int ChannelCreate(unsigned flags);
int ConnectAttach(uint32_t nd, pid_t pid, int chid, unsigned index,
		  int flags);
int MsgReceivePulse(int chid, void *pulse, size_t bytes,
		    struct _msg_info *info);
int MsgSendPulse(int coid, int priority, int code, int value);
int MsgRegisterEvent(struct sigevent *event, int coid);

/* QNX's macro fills sigev_coid/priority/code, which host struct sigevent
 * lacks; a function with the same arguments checks the call instead. */
void nto_stub_sigev_pulse_init(struct sigevent *ev, int coid, int priority,
			       int code, int value);
#define SIGEV_PULSE_INIT(ev, coid, prio, code, value) \
	nto_stub_sigev_pulse_init(ev, coid, prio, code, value)

#endif
