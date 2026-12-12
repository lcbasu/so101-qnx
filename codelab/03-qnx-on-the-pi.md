# 3 · Put QNX 8.0 on the Pi 5

*8 min · step 3 of 10*

Build the driver for the Pi, then add it to the BSP's image:

```sh
# on your host, with QNX SDP 8.0 sourced (qnxsdp-env.sh)
make -C src TARGET=aarch64le          # devs-scsbus, sim-bus, scs-ping, scs-read, scsbus-stat
cat $BSP/images/rpi5.build buildfile/so101.build > ifs-rpi5.build
mkifs ifs-rpi5.build ifs-rpi5.bin
```

`$BSP` is a checkout of the Raspberry Pi 5 BSP
(`github.com/qnx/bsp_raspberrypi-bcm2712-rpi5`). Copy `ifs-rpi5.bin` to the
SD card as the BSP's README describes, boot, and log in on the serial
console or over ssh:

```text
QNX qnx-pi5 8.0.0 aarch64le
# uname -a
QNX qnx-pi5 8.0.0 aarch64le
```

The BSP ships `devc-serpl011`, the PL011 UART driver; it gives you
`/dev/ser1`. That is the only driver below ours.

[← Back](02-what-you-need.md) · [Next: wire the bus →](04-wire-the-bus.md)
