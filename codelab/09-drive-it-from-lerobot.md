# 9 · Drive it from LeRobot

*3 min · step 9 of 10*

LeRobot runs on your laptop exactly as shipped. `scsbus-bridge` on the Pi
answers Feetech packets on TCP 6101 as if it were six servos, and turns
them into reads and writes on `/dev/so101`. `socat` makes that socket look
like a serial port on the laptop:

```text
~ $ socat -d pty,link=/tmp/so101,raw,echo=0 tcp:qnx-pi5.local:6101 &
~ $ lerobot-teleoperate \
      --robot.type=so101_follower --robot.port=/tmp/so101 --robot.id=qnx_follower \
      --teleop.type=so101_leader --teleop.port=/dev/tty.usbmodem5A7A0185361 --teleop.id=leader
```

Open `http://qnx-pi5.local:8101` for the console: live joints, our loop's
timing, clients and events, all read from `/dev/so101`.

The bridge runs as secpol type `so101_ai_t`. It may set goals, which the
driver clamps to limits. It may not rewrite a servo's id or limits, or cut
torque on a moving joint:

```text
bridge: WRITE id 3 reg 0x05 -> /dev/so101/elbow_flex/id: Permission denied
```

Kill LeRobot (Ctrl-C, or pull the network cable): the driver sees the last
writer's file close, eases the arm to its rest pose over 1.5 s and drops
torque on every joint except the gripper.

[← Back](08-survive-a-crash.md) · [Next: what you built →](10-what-you-built.md)
