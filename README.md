# so101-qnx

**Your SO-101 robot arm, now on QNX.**

Every servo is a file. The driver restarts mid-motion without a jump.
LeRobot drives it unchanged.

[![ci](https://github.com/lcbasu/so101-qnx/actions/workflows/ci.yml/badge.svg)](https://github.com/lcbasu/so101-qnx/actions/workflows/ci.yml)
Codelab: [codelab/](codelab/README.md) · Built for: QNX Global Hackathon 2026, Low-level Software

## Demo

[![so101-qnx demo: kill the driver, the arm holds](docs/demo-thumbnail.jpg)](https://github.com/lcbasu/so101-qnx/releases/latest/download/so101-qnx-demo-1080p.mp4)

*Video link added at release* (GitHub Release asset `so101-qnx-demo-1080p.mp4`, or a YouTube link).
About two minutes. This cut drives the **simulated arm** (`scsbus-bridge --sim` with
`bridge/examples/drive_sim.py`): the console and the Feetech SDK packets are real, the arm, its
faults and every timing number are simulated. Real Raspberry Pi 5 + arm footage goes into the
marked slots HW-1 to HW-4 when the hardware arrives. The film's source is in [film/](film/).

---

Hobby robot arms learn from AI models now. The program that talks to the
motors is usually a Python script on a laptop, and when it crashes nothing
is in charge. Restart it mid-move and it starts from a stale target, so the
arm snaps toward it. The same serial port that moves a joint can rewrite the
servo's id or its safety limits, so any client, an AI policy included,
holds that power.

QNX runs cars, factories and medical devices. Until now it could not talk
to the Feetech serial-bus servos the LeRobot community builds its SO-101
arm from. `so101-qnx` is that driver: a QNX 8.0 resource manager for a
Raspberry Pi 5 that owns the servo bus, keeps time at 500 Hz, clamps every
goal to the joint's limits, and comes back from a crash holding still.

```text
# ls /dev/so101
clients  elbow_flex  events  gripper  shoulder_lift  shoulder_pan  status  timing  wrist_flex  wrist_roll
# cat /dev/so101/elbow_flex/position
2214
# echo 2400 > /dev/so101/elbow_flex/goal          # the elbow moves
# echo 9999 > /dev/so101/elbow_flex/goal; cat /dev/so101/elbow_flex/goal
3010                                               # clamped to the joint's limit
# slay -s KILL devs-scsbus                         # mid-motion: the arm holds
# slog2info -b devs-scsbus | tail -1
devs-scsbus pid 327704 attached /dev/so101 in 287 ms; goal := present, max delta 0 ticks; resumed at seq 18233
```

*Sample output, shaped like the real thing; the numbers are not yet
measured on the final rig.*

## How it works

```text
 laptop                         Raspberry Pi 5, QNX 8.0
 ┌──────────────────────┐       ┌───────────────────────────────────────────┐
 │ LeRobot, unmodified  │  TCP  │ scsbus-bridge   Feetech packets <-> files │
 │ socat pty <-> :6101  │──────▶│   console on :8101                        │
 └──────────────────────┘       │        │ open/read/write /dev/so101       │
                                │ devs-scsbus     resource manager          │
                                │   2 ms timer pulse, SCHED_FIFO 50         │
                                │   limits, slew rate, faults, rest pose    │
                                │        │ sync-read / sync-write           │
                                │ devc-serpl011   Pi 5 BSP UART, 1 Mbaud    │
                                └────────┼──────────────────────────────────┘
                                   bus HAT ── STS3215 x 6 (SO-101 arm)
```

- **Every joint is a file.** `cat` reads it, `echo` moves it, from any
  language or tool. `/dev/so101/<joint>/{goal,position,load,temp,limits,torque,id}`
  plus `status`, `timing`, `events` and `clients`.
- **It keeps time.** 500 times a second one thread at a fixed real-time
  priority reads all six servos in one sync-read and writes their goals in
  one sync-write, through a slew-rate limiter, with limits checked every
  time.
- **It comes back.** Kill the driver and SLM starts a fresh one. It reads
  every servo before it writes anything, so nothing jumps, and resumes the
  motion from shared memory if the old driver died less than a second ago.
- **It stops safely.** When the last client's connection closes (crash,
  Ctrl-C, pulled cable) the kernel tells the driver; it eases the arm to a
  rest pose over 1.5 s and drops torque. A client that goes silent without
  closing gets the same after 1 s.
- **The AI gets the steering wheel, not the toolbox.** A QNX security
  policy lets the AI client set goals only; ids, limits and torque need the
  setup type.
- **One servo fails, the rest hold.** A servo that stops answering pauses
  all goals, is retried every 100 ms, and rejoins holding where it is.

## Where QNX does the work

| QNX feature | What it does here | File |
|---|---|---|
| Resource manager (`resmgr_attach`, iofunc) | 46 files under `/dev/so101` | [src/devs-scsbus/resmgr.c](src/devs-scsbus/resmgr.c) |
| Timer pulse + SCHED_FIFO priority 50 | 2 ms bus cycle | [src/devs-scsbus/loop.c](src/devs-scsbus/loop.c) |
| `close_ocb` on client death | ease to rest pose | [src/devs-scsbus/rest.c](src/devs-scsbus/rest.c) |
| SLM | restart with no jump | [etc/slm/so101.xml](etc/slm/so101.xml) |
| secpol custom permissions | AI may set goals, never ids or limits | [etc/secpol/so101.pol](etc/secpol/so101.pol), [src/devs-scsbus/perm.c](src/devs-scsbus/perm.c) |
| tracelogger user events, slog2 | every cycle traceable, every event logged | [src/devs-scsbus/log.c](src/devs-scsbus/log.c) |
| `/dev/shmem` | restart state that outlives the process | [src/devs-scsbus/shm.c](src/devs-scsbus/shm.c) |

## Try it with no hardware

Everything except the QNX glue is portable C and stdlib Python, tested on
Linux and macOS against a fake servo bus with inertia, timeouts and line
noise.

```sh
make test                       # protocol, control core, 50-kill restart test, pty integration
make sanitize                   # the same under ASan + UBSan
make qnx-check                  # type-check src/devs-scsbus against SDP header stand-ins
python3 -m pip install pytest   # once
python3 -m pytest bridge/tests  # the LeRobot bridge and console

bridge/scsbus-bridge --sim -w 8101   # console with a simulated arm: http://localhost:8101
```

In `--sim` mode `kill -USR1 <pid>` restarts the simulated driver and
`kill -USR2 <pid>` silences servo 4, so every console state can be seen.
`bridge/examples/drive_sim.py` walks all of them with Feetech's own SDK, the
one LeRobot uses (`uv run --no-project --with feetech-servo-sdk --with pyserial
python bridge/examples/drive_sim.py --bridge-pid <pid>`).

To run the real driver with no arm (on a QNX target or in QEMU):
`sim-bus -l /tmp/so101-bus &` then
`devs-scsbus -d /tmp/so101-bus -b 115200 -c etc/so101/limits.conf -v`.

## On the Pi

```sh
# on your host, with QNX SDP 8.0 sourced
make -C src TARGET=aarch64le     # devs-scsbus, scsbus-stat, scs-ping, scs-read, sim-bus
cat $BSP/images/rpi5.build buildfile/so101.build > ifs-rpi5.build
mkifs ifs-rpi5.build ifs-rpi5.bin
# copy ifs-rpi5.bin to the SD card, boot the Pi, then:
ssh root@qnx-pi5.local ls /dev/so101
```

`$BSP` is a checkout of `github.com/qnx/bsp_raspberrypi-bcm2712-rpi5`. The
[codelab](codelab/README.md) walks through it from a blank SD card in 45
minutes. Calibrate `etc/so101/limits.conf` for your arm before driving it.

On the laptop, LeRobot needs nothing but a serial port:

```sh
socat -d pty,link=/tmp/so101,raw,echo=0 tcp:qnx-pi5.local:6101 &
lerobot-teleoperate --robot.type=so101_follower --robot.port=/tmp/so101 --robot.id=qnx_follower \
  --teleop.type=so101_leader --teleop.port=/dev/tty.usbmodemXXXX --teleop.id=leader
```

## Layout

| Path | What |
|---|---|
| `src/libscs/` | portable core: packets, bus, control, limits, restart state, text formats (host-tested) |
| `src/simbus/` | fake servo bus and `sim-bus`, which serves it on a pty |
| `src/devs-scsbus/` | the QNX resource manager (needs the SDP) |
| `src/tools/` | `scs-ping`, `scs-read`, `scsbus-stat` |
| `bridge/` | `scsbus-bridge`: LeRobot over TCP and the web console (Python, stdlib only) |
| `etc/` | limits, SLM and secpol configuration |
| `buildfile/` | additions to the Pi 5 BSP image |
| `codelab/` | the 10-step codelab |
| `test/` | C unit and integration tests |
| `VERIFY.md` | every QNX API and hardware fact not yet checked on a target |

All timings in this repository describe this driver on one board. They are
not a benchmark of QNX.

## Licence

Dual-licensed under [MIT](LICENSE-MIT) or [Apache-2.0](LICENSE-APACHE), at
your option. Not affiliated with QNX or Hugging Face. SO-101 design by
TheRobotStudio and Hugging Face.
