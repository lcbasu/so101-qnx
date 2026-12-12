// Thumbnail from the recovered console frame, with the headline: node thumbnail.mjs -> out/thumbnail-1920.png, out/thumbnail-youtube.jpg
import { chromium } from "playwright";
import { execFileSync } from "node:child_process";
import path from "node:path";
const dir = path.dirname(new URL(import.meta.url).pathname);
const b = await chromium.launch({ channel: "chrome", headless: true });
const p = await b.newPage({ viewport: { width: 1920, height: 1080 } });
await p.goto("file://" + path.join(dir, "film.html")); await p.evaluate(() => document.fonts.ready); await p.waitForTimeout(200);
await p.evaluate(() => {
  const T = window.TIMELINE.T; window.seek(T.rest.start - 0.6);
  const s = document.getElementById("s-con");
  for (const id of ["c-term", "c-slot", "c-note", "c-slow"]) document.getElementById(id).style.display = "none";
  const h = document.createElement("div");
  h.style.cssText = "position:absolute;left:1370px;top:150px;width:470px;font:600 84px/1.0 'IBM Plex Sans';letter-spacing:-0.04em;color:#16191C";
  h.innerHTML = 'Kill the driver.<br><span style="color:#E4572E">The arm holds.</span><div style="margin-top:40px;font:500 34px/1.3 \'IBM Plex Sans\';letter-spacing:0;color:#454B52">so101-qnx · a QNX 8.0 driver for the SO-101 arm</div><div style="margin-top:36px;display:inline-block;font:500 26px \'IBM Plex Sans\';letter-spacing:0;padding:10px 20px;border-radius:999px;background:#FAEED7;color:#A8650E">simulated arm · real console</div>';
  s.appendChild(h);
});
await p.waitForTimeout(150); await p.screenshot({ path: path.join(dir, "out/thumbnail-1920.png") }); await b.close();
execFileSync("ffmpeg", ["-y", "-loglevel", "error", "-i", path.join(dir, "out/thumbnail-1920.png"), "-vf", "scale=1280:720:flags=lanczos", "-q:v", "2", path.join(dir, "out/thumbnail-youtube.jpg")]);
console.log("thumbnail done");
