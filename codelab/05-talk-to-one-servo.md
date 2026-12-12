# 5 · Talk to one servo

*5 min · step 5 of 10*

Every Feetech packet is the same shape: two `0xFF` bytes, the servo id, a
length, an instruction, parameters, and a checksum that is the inverted sum
of everything after the header.

```c
/* PING servo 1: FF FF 01 02 01 FB */
uint8_t scs_checksum(const uint8_t *p, size_t n)
{
	uint8_t s = 0;
	for (size_t i = 2; i + 1 < n; i++) /* skip FF FF, skip the sum itself */
		s = (uint8_t)(s + p[i]);
	return (uint8_t)~s;
}

uint8_t ping[6] = { 0xFF, 0xFF, 0x01, 0x02, 0x01, 0 };
ping[5] = scs_checksum(ping, sizeof ping); /* 0xFB */
write(fd, ping, sizeof ping);
tcdrain(fd); /* half duplex: finish sending, then listen */
```

The real code is `src/libscs/scs_proto.c` (packets) and
`src/libscs/scs_bus.c` (timeouts, retries, resync after line noise).

Run it against the bus. A healthy servo answers in well under a
millisecond:

```text
# ./scs-ping /dev/ser1 1
tx FF FF 01 02 01 FB
rx FF FF 01 02 00 FC id 1 ok, error 0x00
# ./scs-read /dev/ser1 1 0x38 2
tx FF FF 01 04 02 38 02 BE
rx FF FF 01 04 00 00 08 F2 present position 2048
```

`0x38` is the STS3215's present-position register; `00 08` is
little-endian, so 0x0800 = 2048, the middle of the 0–4095 range.

> **No answer?** Check the baud with `stty < /dev/ser1`. New STS3215s ship
> at 1,000,000 baud. If the UART will not go that fast, set the servo to
> 115,200 from a laptop first, then run `scs-ping -b 115200` and start
> `devc-serpl011` and the driver with `-b 115200`.

No hardware? `build/sim-bus -l /tmp/so101-bus &` then
`build/scs-ping -b 115200 /tmp/so101-bus 1` prints the same bytes.

[← Back](04-wire-the-bus.md) · [Next: make every joint a file →](06-make-every-joint-a-file.md)
