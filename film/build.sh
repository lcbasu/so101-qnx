#!/bin/bash
# Full build: voice (cached) -> word times -> timeline -> picture -> score + effects -> mix -> captions -> thumbnail.
#   ./build.sh            1080p preview (30 fps)  -> out/so101-qnx-demo-1080p.mp4
#   ./build.sh 4k [n]     4K master (60 fps)      -> out/so101-qnx-demo-4k.mp4 (only when the machine is idle)
set -e
cd "$(dirname "$0")"
PY=~/.demo-video-tts/.venv/bin/python
python3 console/sync.py
python3 capture/session_js.py
$PY tts11.py
$PY whisper_check.py
node export.mjs
$PY audio.py
$PY srt.py
if [ "$1" = "4k" ]; then
  SCALE=2 FPS=60 node render4k.mjs ${2:-5}
  python3 mix.py out/video-4k.mp4 out/so101-qnx-demo-4k.mp4
else
  SCALE=1 FPS=30 node render4k.mjs ${1:-4}
  python3 mix.py out/video-1080.mp4 out/so101-qnx-demo-1080p.mp4
fi
node thumbnail.mjs
echo BUILD-DONE
