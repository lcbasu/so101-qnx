# 8 · Survive a crash

*4 min · step 8 of 10*

Two facts make a jump-free restart possible. The servos hold their last
target by themselves while torque is on. And the new driver reads every
servo before it writes anything.

```c
/* start-up, before /dev/so101 exists and before the loop runs */
so101_cycle_scan(&bus, ids, &present, torque);     /* read every servo */
so101_state_load(shm, &saved);                     /* /dev/shmem/so101.state */
so101_ctl_start(&ctl, &present, torque, &saved, now_us, now_ns, &rep);
/* inside: commanded := present for every joint (hold, don't chase);
 * saved targets younger than 1 s are kept, so the motion resumes,
 * ramped from where the arm actually is */
```

The state is written every cycle into one of two slots, each with its own
CRC-32, alternately. A driver killed halfway through a write can only tear
the slot it was writing; the other one is one cycle older and intact.

Let QNX's launcher, SLM, restart it. Then try to break it:

```text
# slay -s KILL devs-scsbus
# slog2info -b devs-scsbus | tail -3
devs-scsbus pid 319510 stopped without a clean shutdown (state age 4 ms)
state: seq 18232 age 4 ms, targets resumed
devs-scsbus pid 327704 attached /dev/so101 in 287 ms; goal := present, max delta 0 ticks; resumed at seq 18233
```

*Sample output.* Now break it on purpose: comment out the hold in
`so101_ctl_start()` so the first command is the saved target, rebuild, and
kill the driver mid-move. The arm lurches. That lurch is what every
restartable motor driver has to design out.

The host test `test/test_restart.c` does this 50 times, at every phase of a
swing, against the fake bus: `make test`.

[← Back](07-keep-time-at-500-hz.md) · [Next: drive it from LeRobot →](09-drive-it-from-lerobot.md)
