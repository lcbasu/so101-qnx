# 4 · Wire the bus

*5 min · step 4 of 10*

1. Seat the bus servo HAT on the Pi's 40-pin header.
2. Plug the 7.4 V supply into the HAT, not into the Pi.
3. Daisy-chain the servos with their 3-pin cables, base to gripper. Each
   STS3215 has two identical ports; order on the chain does not matter, the
   id does.
4. Servo ids must be 1–6 from base to gripper, matching the joint names:

| id | joint |
|---|---|
| 1 | shoulder_pan |
| 2 | shoulder_lift |
| 3 | elbow_flex |
| 4 | wrist_flex |
| 5 | wrist_roll |
| 6 | gripper |

New servos all ship as id 1. Set ids one servo at a time, with only that
servo on the bus (LeRobot's `lerobot-setup-motors` does this from a
laptop, or use `/dev/so101/<joint>/id` from a setup shell once the driver
runs).

[← Back](03-qnx-on-the-pi.md) · [Next: talk to one servo →](05-talk-to-one-servo.md)
