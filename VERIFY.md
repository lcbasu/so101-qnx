# VERIFY: what has not been checked on a QNX 8.0 target

The QNX glue (`src/devs-scsbus/`) was written against the QNX 8.0
documentation and has not yet been compiled with `qcc` or run on a Pi 5.
Everything portable (`src/libscs`, `src/simbus`, `src/tools`, `bridge/`) is
covered by CI on Linux and macOS. Work down this list on the first boot;
each line names where the assumption lives.

Confidence: **checked** = confirmed in the QNX 8.0 docs while writing;
**likely** = matches QNX 7.x/8.0 examples from memory; **unknown** = must be
tried.

## Resource manager

| # | Assumption | Where | Confidence |
|---|---|---|---|
| R1 | `dispatch_create_channel(-1, DISPATCH_FLAG_NOLOCK)` exists in 8.0 and is safe with one dispatch thread | resmgr.c | likely |
| R2 | Defining `IOFUNC_ATTR_T` / `IOFUNC_OCB_T` before `<sys/iofunc.h>` makes `RESMGR_HANDLE_T` / `RESMGR_OCB_T` our structs, and `iofunc_ocb_t.attr` is `IOFUNC_ATTR_T *` | driver.h | likely |
| R3 | `iofunc_open()` then `iofunc_ocb_attach()` with a caller-allocated OCB; `iofunc_close_ocb_default()` frees it through `mount->funcs->ocb_free` | resmgr.c | likely |
| R4 | `resmgr_msgget()` is the 8.0 name for reading write data (else `resmgr_msgread()`) | resmgr.c | unknown |
| R5 | `pread()` arrives as `_IO_XTYPE_OFFSET` with `struct _xtype_offset` after `msg->i`; `pwrite()` likewise | resmgr.c | likely |
| R6 | Attaching full paths (`/dev/so101/elbow_flex/goal`) makes `ls /dev/so101` and `ls /dev/so101/elbow_flex` list the intermediate directories | resmgr.c | likely |
| R7 | Shell `echo 2400 > goal` (`O_CREAT|O_TRUNC|O_WRONLY`) is accepted by `iofunc_open()` on an existing node | resmgr.c | likely |
| R8 | `/proc/<pid>/exefile` gives a client's executable path | rest.c | likely |

## Timing and threads

| # | Assumption | Where | Confidence |
|---|---|---|---|
| T1 | `timer_create(CLOCK_MONOTONIC)` with a pulse from `SIGEV_PULSE_INIT` on a `_NTO_CHF_PRIVATE` channel; `MsgRegisterEvent()` is accepted (a failure is logged, not fatal) | loop.c | likely |
| T2 | The default clock period lets a 2 ms periodic timer fire on time (check `ClockPeriod`; QNX 8 aarch64 may be tickless) | loop.c | unknown |
| T3 | `pthread_setname_np(pthread_t, const char *)` | loop.c | likely |
| T4 | `mlockall()` needs the `mem_lock` ability (granted in the policy); failure is logged, not fatal | main.c | likely |
| T5 | `PTHREAD_PRIO_INHERIT` on the shared mutex (QNX mutexes inherit by default anyway) | main.c | likely |
| T6 | `trace_logi(_NTO_TRACE_USERFIRST + n, a, b)` from `<sys/trace.h>` shows up in `traceprinter` | log.c | likely |
| T7 | `slog2_register()` with `slog2_buffer_set_config_t` and `slog2c()`; read with `slog2info -b devs-scsbus` | log.c | likely |

## Security policy (secpol)

| # | Assumption | Where | Confidence |
|---|---|---|---|
| S1 | `secpol_check_permission(&ctp->info, secpol_type_id(), perm)` returns 0 when allowed | perm.c | checked ([docs](https://qnx.com/developers/docs/8.0/com.qnx.doc.security.system/topic/secpol_check_permission.html)) |
| S2 | `secpol_get_permission(NULL, "so101", name, 0)` returns a usable handle with or without a policy loaded; without one, checks fall back to `SECPOL_so101_<perm>_GID` / `SECPOL_so101_GID` / `SECPOL_GID`, then root | perm.c | checked ([docs](https://qnx.com/developers/docs/8.0/com.qnx.doc.security.system/topic/manual/check_custom_permissions.html)) |
| S3 | The handle type is spelled `secpol_permission_t`; header `<secpol/secpol.h>`; link `-lsecpol` | perm.c, src/Makefile | likely |
| S4 | Policy syntax: `class so101 { ... };`, `allow T so101_drv_t:so101 { ... };`, `allow_attach`, and the ability names `pathspace public_channel priority mem_lock` | etc/secpol/so101.pol | unknown |
| S5 | SLM can start a component under a secpol type (`<SLM:secpol_type>`), and `on -T so101_ai_t` does the same from a shell | etc/slm/so101.xml | unknown |
| S6 | With a policy loaded, the operator's shell needs a type with so101 permissions (add an `allow` line for it) or `cat` of `/dev/so101` is refused | etc/secpol/so101.pol | unknown |

## SLM and the image

| # | Assumption | Where | Confidence |
|---|---|---|---|
| L1 | SLM element names: `SLM:component`, `SLM:command`, `SLM:args`, `SLM:depend`, `SLM:waitfor wait="pathname"`, `SLM:envvar`; restart policy spelled `SLM:restart` with a count and period | etc/slm/so101.xml | unknown |
| L2 | `devc-serpl011 -b1000000 -F -u1 0x1f00030000,153` is the Pi 5 UART on GPIO 14/15 (address and IRQ from the BSP) | etc/slm/so101.xml | unknown |
| L3 | PL011 on the Pi 5 runs at 1 Mbaud under QNX; `cfsetispeed()` accepts the rate itself as `speed_t` | src/libscs/scs_port_posix.c | unknown |
| L4 | mkifs can include a directory (`bridge/so101_bridge`) and a Python 3 interpreter is available on the target for the bridge | buildfile/so101.build | unknown |
| L5 | `posix_openpt()`/`grantpt()`/`ptsname()` work on QNX for `sim-bus` (needs `devc-pty`) | src/simbus/simbus_pty.c | likely |

## Servo and bus facts

| # | Assumption | Where | Confidence |
|---|---|---|---|
| B1 | STS3215 registers: 0/1 firmware, 3 model (777), 5 id, 6 baud, 9/11 limits, 31 homing offset (sign bit 11), 33 mode, 40 torque, 41 accel, 42 goal (sign bit 15), 44 goal time, 46 goal speed, 48 torque limit, 55 lock, 56 position, 58 speed (sign bit 15), 60 load (0.1 %, direction bit 10), 62 voltage (0.1 V), 63 temperature, 66 moving, 85 max accel | src/libscs/scs_proto.h, bridge/so101_bridge/registers.py | unknown (from memory, not the datasheet) |
| B2 | The acceleration register unit is 100 ticks/s² | src/libscs/so101_joint.h | unknown |
| B3 | Little-endian 16-bit fields on STS (SCS series is big-endian) | src/libscs/scs_proto.h | likely (matches the codelab's real replies) |
| B4 | In a sync read, servos after a silent one still answer in their turn | src/libscs/scs_bus.c | unknown (the code tolerates either) |
| B5 | After an id write, the status reply may come from the new id | src/devs-scsbus/loop.c | unknown (the code verifies with a ping) |
| B6 | Whether the bus HAT echoes TX into RX; if it does, run the driver with `-e` | src/libscs/scs_bus.c | unknown |
| B7 | A torque-on servo holds its last goal with no further packets (the basis of the no-jump restart) | design | likely |

## Not yet measured

Every number in the mocks and codelab marked *sample*: 287 ms restart,
50 of 50 kills on hardware, p99 loop error, bus round trip, temperatures,
positions, and the rest pose in `etc/so101/limits.conf`.
