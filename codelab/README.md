# Write a servo-bus driver as a QNX resource manager

45 minutes · 10 steps · QNX 8.0 · Raspberry Pi 5 · Feetech STS3215

You will write a small QNX driver that owns a bus of Feetech serial servos
and shows each joint as a file under `/dev/so101`. Then you will crash it on
purpose and watch the arm hold still.

| Step | | Time |
|---|---|---|
| 1 | [Overview](01-overview.md) | 2 min |
| 2 | [What you need](02-what-you-need.md) | 3 min |
| 3 | [Put QNX 8.0 on the Pi 5](03-qnx-on-the-pi.md) | 8 min |
| 4 | [Wire the bus](04-wire-the-bus.md) | 5 min |
| 5 | [Talk to one servo](05-talk-to-one-servo.md) | 5 min |
| 6 | [Make every joint a file](06-make-every-joint-a-file.md) | 10 min |
| 7 | [Keep time at 500 Hz](07-keep-time-at-500-hz.md) | 5 min |
| 8 | [Survive a crash](08-survive-a-crash.md) | 4 min |
| 9 | [Drive it from LeRobot](09-drive-it-from-lerobot.md) | 3 min |
| 10 | [What you built](10-what-you-built.md) | 1 min |

No arm yet? Steps 1–7 work with a single STS3215 on the bench, and steps
5–8 also run with no hardware at all against `sim-bus`, a fake servo bus on
a pty. Terminal output marked *sample* is shaped like real output but was
not captured on the final rig.
