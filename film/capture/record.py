"""Record the real console during a real drive_sim.py run, for the film.

    python3 film/capture/record.py [pause_s]      (from the repo root; the film uses 11)

Starts `bridge/scsbus-bridge --sim -l 6101 -w 8101`, records every /api/stream snapshot
(the exact JSON the console draws) and every line drive_sim.py prints, with times relative
to the start. Writes film/capture/session.json. Everything in it is the simulated arm.
"""
import json, os, signal, subprocess, sys, threading, time, urllib.request

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
OUT = os.path.join(ROOT, "film", "capture", "session.json")
PAUSE = sys.argv[1] if len(sys.argv) > 1 else "11"  # 11 s: each state outlasts the 10 s "recovered" banner
t0 = time.monotonic()
now = lambda: round(time.monotonic() - t0, 3)
frames, lines, stop = [], [], threading.Event()

bridge = subprocess.Popen([os.path.join(ROOT, "bridge", "scsbus-bridge"), "--sim", "-l", "6101", "-w", "8101"],
                          stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True)

def bridge_log():
    for line in bridge.stderr:
        lines.append({"t": now(), "src": "bridge", "text": line.rstrip("\n")})
threading.Thread(target=bridge_log, daemon=True).start()

def sse():
    for _ in range(100):
        try:
            r = urllib.request.urlopen("http://127.0.0.1:8101/api/stream", timeout=5); break
        except OSError:
            time.sleep(0.1)
    buf = b""
    while not stop.is_set():
        chunk = r.readline()
        if not chunk: break
        if chunk.startswith(b"data:"):
            frames.append({"t": now(), "state": json.loads(chunk[5:])})
th = threading.Thread(target=sse, daemon=True); th.start()
time.sleep(3.0)  # console settles on the live screen

drive = subprocess.Popen(["uv", "run", "--no-project", "--with", "feetech-servo-sdk", "--with", "pyserial", "python", "-u",
                          os.path.join(ROOT, "bridge", "examples", "drive_sim.py"), "--bridge-pid", str(bridge.pid), "--pause", PAUSE],
                         stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, cwd=ROOT)
lines.append({"t": now(), "src": "cmd", "text": "drive_sim.py --bridge-pid %d --pause %s" % (bridge.pid, PAUSE)})
for line in drive.stdout:
    if line.strip(): lines.append({"t": now(), "src": "drive", "text": line.rstrip("\n")})
drive.wait()
time.sleep(5.0)  # the rest ramp after the client leaves
stop.set(); bridge.send_signal(signal.SIGINT)
try: bridge.wait(5)
except subprocess.TimeoutExpired: bridge.kill()
import socket
text = json.dumps({"note": "Recorded from scsbus-bridge --sim (simulated arm, no hardware) driven by bridge/examples/drive_sim.py."
                   " The laptop hostname is replaced with laptop.local; nothing else is edited.",
                   "recorded": time.strftime("%Y-%m-%d %H:%M"), "pause_s": float(PAUSE), "frames": frames, "lines": lines}, separators=(",", ":"))
open(OUT, "w").write(text.replace(socket.gethostname(), "laptop.local"))
print("frames", len(frames), "lines", len(lines), "span", frames[-1]["t"] if frames else 0)
