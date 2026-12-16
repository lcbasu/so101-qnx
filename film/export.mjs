// Write the film's timeline and sound cues for audio.py / mix.py / srt.py: node export.mjs
import { chromium } from "playwright";
import { writeFileSync, mkdirSync } from "node:fs";
import path from "node:path";
const dir = path.dirname(new URL(import.meta.url).pathname);
mkdirSync(path.join(dir, "out"), { recursive: true });
const b = await chromium.launch({ channel: "chrome", headless: true });
const p = await b.newPage({ viewport: { width: 1920, height: 1080 } });
await p.goto("file://" + path.join(dir, "film.html")); await p.evaluate(() => document.fonts.ready);
for (const [k, f] of [["TIMELINE", "timeline"], ["EVENTS", "events"], ["DIEGETIC", "diegetic"]])
  writeFileSync(path.join(dir, "out", f + ".json"), JSON.stringify(await p.evaluate((k) => window[k], k), null, 1));
await b.close(); console.log("exported");
