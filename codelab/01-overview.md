# 1 · Overview

*2 min · step 1 of 10*

You will write a small QNX driver that owns a bus of Feetech serial servos
and shows each joint as a file under `/dev/so101`. Then you will crash it on
purpose and watch the arm hold still.

What you will build:

- **A resource manager:** one process that answers `open`, `read` and
  `write` for a path.
- **A 2 ms loop** on a timer pulse at a fixed priority.
- **Restart by QNX's launcher (SLM)** with no jump.
- **A security policy** that keeps AI clients away from servo memory.
- **LeRobot driving your arm,** unchanged.

> **No arm yet?** Steps 1–7 work with a single STS3215 on the bench. You
> only need all six for step 9.

[Next: what you need →](02-what-you-need.md)
