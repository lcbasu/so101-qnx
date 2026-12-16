# 2 · What you need

*3 min · step 2 of 10*

| Part | Why |
|---|---|
| Raspberry Pi 5 (4 GB is plenty) | runs QNX 8.0 |
| Bus servo HAT for the Pi (half-duplex UART on GPIO 14/15) | turns the Pi's UART into the servos' one-wire bus |
| Feetech STS3215, one to start, six for the SO-101 | the servos LeRobot's SO-101 is built from |
| 7.4 V, 5 A supply into the HAT | servo power; the Pi keeps its own USB-C supply |
| microSD card | the QNX image |
| A laptop with LeRobot (step 9 only) | the AI side |

Software:

- QNX SDP 8.0 (the free non-commercial licence is enough) for `qcc` and
  `mkifs`.
- This repository: `git clone https://github.com/lcbasu/so101-qnx`.

No hardware? Build the host tools with `make tools` and use
`build/sim-bus`, six simulated servos on a pty, wherever a step says
`/dev/ser1`.

[← Back](01-overview.md) · [Next: put QNX 8.0 on the Pi 5 →](03-qnx-on-the-pi.md)
