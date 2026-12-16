# 10 · What you built

*1 min · step 10 of 10*

| QNX feature | What it does here | File |
|---|---|---|
| Resource manager | 46 files under `/dev/so101` | `src/devs-scsbus/resmgr.c` |
| Timer pulse + SCHED_FIFO 50 | 2 ms bus cycle | `src/devs-scsbus/loop.c` |
| close_ocb on client death | ease to rest pose | `src/devs-scsbus/rest.c` |
| SLM | restart with no jump | `etc/slm/so101.xml` |
| secpol | AI may set goals, never ids or limits | `etc/secpol/so101.pol` |
| tracelogger, slog2 | every cycle traceable, every event logged | `src/devs-scsbus/log.c` |

The same shape fits any device on a serial bus: a portable protocol core
you can unit-test on a laptop, a thin resource manager on top, a loop that
owns the hardware, and state that lets a restart pick up where it left off.

[← Back](09-drive-it-from-lerobot.md) · [Start again](README.md)
