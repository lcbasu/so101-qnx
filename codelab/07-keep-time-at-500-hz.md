# 7 · Keep time at 500 Hz

*5 min · step 7 of 10*

The bus loop is one thread at a fixed real-time priority, woken by a
kernel timer that delivers a pulse every 2 ms. No `sleep()`, no drift: the
timer is periodic and the thread blocks in `MsgReceivePulse()` between
cycles.

```c
chid = ChannelCreate(_NTO_CHF_PRIVATE);
coid = ConnectAttach(0, 0, chid, _NTO_SIDE_CHANNEL, 0);
SIGEV_PULSE_INIT(&ev, coid, prio, PULSE_TICK, 0);
MsgRegisterEvent(&ev, coid);
timer_create(CLOCK_MONOTONIC, &ev, &timer);
/* thread created with SCHED_FIFO at prio 50, then: */
timer_settime(timer, 0, &its, NULL);      /* 2 ms, periodic */

for (;;) {
	MsgReceivePulse(chid, &pulse, sizeof pulse, NULL);
	so101_cycle_read(...);   /* one sync-read: all six servos */
	so101_ctl_step(...);     /* limits, slew rate, faults, rest */
	so101_cycle_write(...);  /* one sync-write: all six goals */
}
```

The real code is `src/devs-scsbus/loop.c`. Look at it running:

```text
# pidin -p devs-scsbus
     pid tid name               prio STATE       Blocked
  319510   1 usr/sbin/devs-scsbus  10r RECEIVE     1
  319510   2 usr/sbin/devs-scsbus  50f RECEIVE     2
# tracelogger -n 1 -s 2 -f /tmp/so101.kev    # 2 s kernel trace
# scsbus-stat
cycles 5000 target 2000 us missed 0
...
p50 +0.4 us  p99 +17.8 us  max +41.2 us
(our driver's own loop on this board; not a QNX benchmark)
```

*Sample output.* The driver also emits tracelogger user events at the
start and end of every cycle, so `traceprinter` shows each cycle's
sequence number next to the kernel's own events.

[← Back](06-make-every-joint-a-file.md) · [Next: survive a crash →](08-survive-a-crash.md)
