"""capture/session.json -> capture/session.js (window.SESSION) for film.html, which loads from file://."""
import json, os
HERE = os.path.dirname(os.path.abspath(__file__))
s = json.load(open(os.path.join(HERE, "session.json")))
open(os.path.join(HERE, "session.js"), "w").write("window.SESSION = " + json.dumps(s, separators=(",", ":")) + ";\n")
print("session.js", len(s["frames"]), "frames")
