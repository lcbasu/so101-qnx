"""Captions: out/so101-qnx.srt from script.json (the written lines), timed by the voice's word times.
Each line is split into chunks of at most 42 characters; a chunk starts on its first word as spoken."""
import json, re
s = json.load(open("script.json")); W = json.load(open("vo/words.json")); tl = json.load(open("out/timeline.json"))
def ts(x):
    ms = int(round(x * 1000)); return f"{ms // 3600000:02}:{ms // 60000 % 60:02}:{ms // 1000 % 60:02},{ms % 1000:03}"
cues = []
for sc in s["scenes"]:
    words, spoken, v0 = sc["line"].split(), W[sc["id"]], tl["T"][sc["id"]]["voice"]
    chunks, cur = [], []
    for w in words:
        if cur and (len(" ".join(cur + [w])) > 42 or re.search(r"[.!?:]$", cur[-1])): chunks.append(cur); cur = []
        cur.append(w)
    chunks.append(cur)
    i = 0
    for c in chunks:
        a = spoken[min(len(spoken) - 1, round(i / len(words) * len(spoken)))][1]
        j = i + len(c); b = spoken[min(len(spoken) - 1, round(j / len(words) * len(spoken)) - 1)][2]
        cues.append([v0 + a, v0 + b + 0.25, " ".join(c)]); i = j
for k in range(len(cues) - 1): cues[k][1] = min(cues[k][1], cues[k + 1][0] - 0.02)
open("out/so101-qnx.srt", "w").write("\n".join(f"{n + 1}\n{ts(a)} --> {ts(b)}\n{t}\n" for n, (a, b, t) in enumerate(cues)))
print("srt cues", len(cues))
