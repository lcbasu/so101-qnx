# so101-qnx

**Your SO-101 robot arm, now on QNX.**

Every servo is a file. The driver restarts mid-motion without a jump.
LeRobot drives it unchanged.

---

Hobby robot arms learn from AI models now. The program that talks to the
motors is usually a Python script on a laptop, and when it crashes nothing is
in charge: restart it mid-move and it starts from a stale target, so the arm
snaps toward it. The same serial port that moves a joint can also rewrite the
servo's ID or its safety limits, so any client, including an AI policy, holds
that power.

QNX runs cars, factories and medical devices. Until now it could not talk to
the Feetech serial-bus servos that the LeRobot community builds its SO-101 arm
from. `so101-qnx` is that driver: a QNX 8.0 resource manager for a Raspberry
Pi 5 that owns the servo bus, keeps time at 500 Hz, enforces joint limits, and
comes back from a crash holding still.

## Licence

Dual-licensed under [MIT](LICENSE-MIT) or [Apache-2.0](LICENSE-APACHE), at
your option.
