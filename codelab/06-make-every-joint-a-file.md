# 6 · Make every joint a file

*10 min · step 6 of 10*

A resource manager registers a path with the QNX kernel. When any program
opens `/dev/so101/elbow_flex/goal`, the kernel sends that request as a
message to your process. You answer it.

```c
dispatch_t *dpp = dispatch_create_channel(-1, DISPATCH_FLAG_NOLOCK);
iofunc_func_init(_RESMGR_CONNECT_NFUNCS, &connect_funcs,
		 _RESMGR_IO_NFUNCS, &io_funcs);
connect_funcs.open = so101_open;     /* secpol check, then iofunc_open */
io_funcs.read = so101_read;          /* "2214\n" from the last sync-read */
io_funcs.write = so101_write;        /* parse, clamp to limits, next cycle */
io_funcs.close_ocb = so101_close_ocb; /* last writer gone: ease to rest */

for (int j = 0; j < SO101_NJOINT; j++)
	for (int k = 0; k < NODE_JOINT_KINDS; k++) { /* goal position load temp limits torque id */
		iofunc_attr_init(&n->attr, S_IFREG | kind_modes[k], NULL, NULL);
		snprintf(path, sizeof path, "/dev/so101/%s/%s",
			 so101_joints[j].name, kind_names[k]);
		resmgr_attach(dpp, &rattr, path, _FTYPE_ANY, 0,
			      &connect_funcs, &io_funcs, n);
	}
```

The real code is `src/devs-scsbus/resmgr.c`. Two details worth copying:

- **Read a snapshot.** At offset 0 the read handler renders the value into
  the open's own buffer; a `cat` that reads in pieces keeps reading that
  snapshot, so it never sees half of an old value and half of a new one.
  `pread()` arrives as `_IO_XTYPE_OFFSET` and is handled too.
- **One lock, never across I/O.** The handlers only touch shared state for
  microseconds; the bus belongs to the loop thread (step 7).

```text
# ls /dev/so101/elbow_flex
goal id limits load position temp torque
# cat /dev/so101/elbow_flex/position
2214
# echo 2400 > /dev/so101/elbow_flex/goal      # the elbow moves
# cat /dev/so101/elbow_flex/limits
min 1024 max 3010 speed 1800/s accel 40
# echo 9999 > /dev/so101/elbow_flex/goal
# cat /dev/so101/elbow_flex/goal
3010
# cat /dev/so101/status
joints 6/6 cycle 2000us missed 0 crc_err 0 timeouts 0 clients 1 seq 18190 mode live pid 319510 up_ms 872000 fault none
```

*Sample output.* `9999` is clamped to the joint's limit, and the clamp is
logged with the writer's pid: `slog2info -b devs-scsbus | tail -1`.

[← Back](05-talk-to-one-servo.md) · [Next: keep time at 500 Hz →](07-keep-time-at-500-hz.md)
