// so101-qnx film. Every frame is a pure function of t (seconds): window.seek(t) sets the whole stage.
// Beats are timed from the measured voice (vo/durations.js) and its word times (vo/words.js).
// The console scenes draw the real console (console/, synced from bridge/so101_bridge/static)
// with the exact snapshots recorded from scsbus-bridge --sim (capture/session.json).
(function () {
  const $ = (id) => document.getElementById(id);
  const clamp = (x, a = 0, b = 1) => Math.max(a, Math.min(b, x));
  const ease = (x) => { x = clamp(x); return x < 0.5 ? 4 * x * x * x : 1 - Math.pow(-2 * x + 2, 3) / 2; };
  const out = (x) => 1 - Math.pow(1 - clamp(x), 3);
  const seg = (u, a, b) => ease((u - a) / (b - a));
  const segO = (u, a, b) => out((u - a) / (b - a));
  const lerp = (a, b, p) => a + (b - a) * p;
  const css = (el, o) => { for (const k in o) el.style[k] = o[k]; };
  const show = (el, p, dy = 18) => css(el, { opacity: p, transform: `translateY(${(1 - p) * dy}px)` });

  // ---------- timeline ----------
  const W = window.WORDS, D = window.DUR, S = window.SESSION;
  const ORDER = ["hook", "problem", "qnx", "sim", "live", "clamp", "refuse", "fault", "kill", "rest", "trust", "close"];
  const GAP = 0.7, LEAD = 0.35;
  const TAIL = { hook: 0.6, problem: 0.6, qnx: 0.9, sim: 1.2, live: 0.6, clamp: 0.8, refuse: 0.6, fault: 0.8, kill: 1.6, rest: 1.4, trust: 1.0, close: 3.2 };
  const T = {}; let acc = 0.3;
  for (const id of ORDER) { const len = D[id] + GAP + (TAIL[id] || 0); T[id] = { start: acc, voice: acc + LEAD, len }; acc += len; }
  const TOTAL = +acc.toFixed(3);
  const EVENTS = [];
  const ev = (t, type, o = {}) => EVENTS.push({ t: +t.toFixed(3), type, ...o });
  const norm = (s) => s.toLowerCase().replace(/[^a-z0-9']/g, "");
  function at(id, w, n = 0, end = false) {
    let k = 0;
    for (const x of W[id] || []) if (norm(x[0]).startsWith(norm(w))) { if (k === n) return T[id].voice + (end ? x[2] : x[1]); k++; }
    console.warn("word not found", id, w); return T[id].voice + D[id] / 2;
  }
  window.TIMELINE = { order: ORDER, beats: ORDER, T, total: TOTAL, duck: [] };
  window.EVENTS = EVENTS; window.DIEGETIC = [];

  const FADE = 0.55;
  const WIN = {
    "s-hook": [-1, T.problem.start + FADE + 0.05], "s-problem": [T.problem.start, T.qnx.start + FADE + 0.05],
    "s-qnx": [T.qnx.start, T.sim.start + FADE + 0.05], "s-sim": [T.sim.start, T.live.start + FADE + 0.05],
    "s-con": [T.live.start, T.trust.start + FADE + 0.05], "s-trust": [T.trust.start, T.close.start + FADE + 0.05], "s-close": [T.close.start, TOTAL + 2],
  };
  for (const id in WIN) if (id !== "s-hook") ev(WIN[id][0] - 0.05, "whoosh", { v: 0.45 });

  // ---------- the recording ----------
  const FR = S.frames;
  function frameAt(r) { // last snapshot at or before recording time r
    let lo = 0, hi = FR.length - 1;
    if (r <= FR[0].t) return FR[0];
    while (lo < hi) { const m = (lo + hi + 1) >> 1; if (FR[m].t <= r) lo = m; else hi = m - 1; }
    return FR[lo];
  }
  const pw = (x, pts) => { // piecewise-linear map through [[x, y], ...], held at both ends
    if (x <= pts[0][0]) return pts[0][1];
    for (let i = 0; i < pts.length - 1; i++) { const [a, ya] = pts[i], [b, yb] = pts[i + 1]; if (x <= b) return lerp(ya, yb, (x - a) / (b - a)); }
    const [a, ya] = pts[pts.length - 1]; return ya + (x - a);
  };
  const lineT = (re) => S.lines.find((l) => re.test(l.text)).t;
  const R = {
    move: lineT(/^== live/), clamp: lineT(/^== limit/), refused: lineT(/^status error byte/),
    fault: lineT(/stopped answering/), kill: lineT(/killing devs-scsbus/), leave: lineT(/^== client leaves/),
  };
  const FIRST_REC = (re) => FR.find((f) => re(f.state)).t;
  R.restarting = FIRST_REC((s) => s.screen === "restarting");
  R.refusedEv = FIRST_REC((s) => s.events.some((e) => e.kind === "refused"));
  R.restartEnd = FR.filter((f) => f.state.screen === "restarting").pop().t;
  R.zero = FIRST_REC((s) => s.screen === "recovered" && s.elbow.jump);
  R.resting = FIRST_REC((s) => s.screen === "resting" && /rest pose\./.test(s.banner.title));

  // film time -> recording time, per console beat
  const KILLW = at("kill", "kill"), READS = at("kill", "reads");
  const REC = [
    [T.live.start, R.move - 0.3], [T.clamp.start, R.move - 0.3 + T.clamp.start - T.live.start],
    [T.clamp.start + 0.001, R.clamp - 0.6], [T.refuse.start, R.clamp - 0.6 + T.refuse.start - T.clamp.start],
    [T.refuse.start + 0.001, R.refusedEv], [T.fault.start, R.refusedEv],
    [T.fault.start + 0.001, R.fault + 0.05], [T.kill.start, R.fault + 0.05 + T.kill.start - T.fault.start],
    [T.kill.start + 0.001, R.kill - 0.75], [KILLW, R.kill - 0.05], [READS - 0.001, R.restartEnd], [READS, R.zero + 0.04], [T.rest.start, R.zero + 0.04 + T.rest.start - READS],
    [T.rest.start + 0.001, R.leave - 0.4], [T.trust.start + 2, R.leave - 0.4 + T.trust.start + 2 - T.rest.start],
  ];
  const SLOW = [KILLW, READS], SLOW_X = (READS - KILLW) / (R.restartEnd - (R.kill - 0.05));
  $("c-slow").firstElementChild.textContent = `slowed down ${Math.round(SLOW_X)}×`;
  const recAt = (t) => { // piecewise, with the step pairs above as cuts
    for (let i = REC.length - 1; i >= 0; i--) if (t >= REC[i][0]) {
      const nx = REC[i + 1]; if (!nx) return REC[i][1] + (t - REC[i][0]);
      return lerp(REC[i][1], nx[1], (t - REC[i][0]) / (nx[0] - REC[i][0]));
    }
    return REC[0][1];
  };

  // ---------- console ----------
  $("con").innerHTML = window.CONSOLE_HTML;
  const con = $("con"), view = $("c-view");
  const VW = 1240, VH = 888 - 46, CW = 1400, BASE = VW / CW;
  const covers = [0, 1].map(() => { const d = document.createElement("div"); d.className = "cover"; con.appendChild(d); return d; });
  covers[0].innerHTML = "<b>Loop timing: simulated</b>Real QNX timing on the Pi 5 replaces this panel";
  covers[1].innerHTML = "<b>Period error: simulated</b>Measured on the Pi 5, not here";
  let lastFrame = null;
  function drawConsole(r) {
    const f = frameAt(r);
    if (f !== lastFrame) { window.SO101.render(f.state); lastFrame = f; }
    // cover the two timing cards: their numbers are the simulator's, not QNX measurements
    const cards = [$("h-timing").closest("section"), $("h-period").closest("section")];
    cards.forEach((c, i) => css(covers[i], { left: c.offsetLeft + "px", top: c.offsetTop + c.offsetParent.offsetTop + "px", width: c.offsetWidth + "px", height: c.offsetHeight + "px" }));
    return f;
  }
  // rect of a console element in console pixels
  function rectOf(el) {
    const cr = con.getBoundingClientRect(), r = el.getBoundingClientRect(), k = cr.width / CW;
    return { x: (r.left - cr.left) / k, y: (r.top - cr.top) / k, w: r.width / k, h: r.height / k };
  }
  const FOCUS = {
    all: () => ({ x: 0, y: 0, w: CW, h: VH / BASE }),
    top: () => { const a = rectOf($("banner").hidden ? $("live") : $("banner")), b = rectOf($("joints").closest("section")); return { x: 0, y: Math.max(0, a.y - 70), w: CW, h: b.y + b.h - a.y + 90 }; },
    joints: () => { const b = rectOf($("joints").closest("section")); return { x: b.x - 16, y: b.y - 16, w: b.w + 32, h: b.h + 32 }; },
    elbowrow: () => { const b = rectOf($("joints").children[2]); const s = rectOf($("joints").closest("section")); return { x: s.x - 10, y: b.y - 120, w: s.w + 20, h: 330 }; },
    events: () => { const b = rectOf($("events").closest("section")); return { x: b.x - 30, y: b.y - 20, w: b.w + 60, h: b.h + 40 }; },
    bannerjoints: () => { const a = rectOf($("banner")), b = rectOf($("joints").closest("section")); return { x: 0, y: a.y - 14, w: CW, h: b.y + b.h - a.y + 28 }; },
  };
  function camFor(rect) { // fit rect in the view, never past the console's edges
    const z = Math.min(VW / rect.w, VH / rect.h);
    const hTot = con.offsetHeight;
    let x = rect.x + rect.w / 2 - VW / z / 2, y = rect.y + rect.h / 2 - VH / z / 2;
    x = clamp(x, 0, Math.max(0, CW - VW / z)); y = clamp(y, 0, Math.max(0, hTot - VH / z));
    return { z, x, y };
  }
  // camera keys: [time, focus]
  const CAM = [
    [T.live.start, "all"], [T.live.start + 1.6, "all"], [at("live", "every") - 0.2, "top"],
    [T.clamp.start + 0.2, "elbowrow"], [at("clamp", "clamps") - 0.1, "elbowrow"], [at("clamp", "limit") + 0.1, "events"],
    [T.refuse.start + 0.2, "events"],
    [T.fault.start + 0.15, "top"],
    [T.kill.start + 0.15, "top"], [READS + 1.0, "top"],
    [T.rest.start + 0.2, "top"], [T.rest.start + 3, "top"], [at("rest", "nobody"), "all"],
  ];
  const DUR = 0.9;
  function camera(t) {
    let k = 0; for (let i = 0; i < CAM.length; i++) if (t >= CAM[i][0]) k = i;
    const cur = camFor(FOCUS[CAM[k][1]]());
    const prev = k > 0 ? camFor(FOCUS[CAM[k - 1][1]]()) : cur;
    const p = seg(t, CAM[k][0], CAM[k][0] + DUR);
    const z = lerp(prev.z, cur.z, p), x = lerp(prev.x, cur.x, p), y = lerp(prev.y, cur.y, p);
    css(con, { transform: `scale(${z}) translate(${-x}px, ${-y}px)` });
  }

  // terminal: what drive_sim.py printed, and the bridge's own log lines, as they happened
  const TERM = S.lines.filter((l) => l.src !== "bridge" || /sim: (servo|killing)|Permission denied|gone|back,|closed/.test(l.text)).map((l) => {
    const d = document.createElement("div"); d.className = "ln" + (l.src === "cmd" ? " p" : l.src === "bridge" ? " b" : /^==/.test(l.text) ? " h" : "");
    d.textContent = l.src === "cmd" ? "$ python " + l.text.replace("drive_sim.py", "drive_sim.py") : l.src === "bridge" ? l.text.replace(/^\d\d:\d\d:\d\d\.\d+ /, "") : l.text;
    $("c-lines").appendChild(d); return { t: l.t, el: d };
  });
  const SLOTS = [[T.live.start, "HW-2", "The real arm, following LeRobot"], [T.kill.start, "HW-3", "The real arm while devs-scsbus is killed"], [T.rest.start, "HW-4", "The real arm easing to rest"]];

  // sound cues
  ev(R.move - 0.3 > 0 ? T.live.start + 0.6 : T.live.start, "click");
  ev(at("clamp", "clamps"), "pop", { k: 1 }); ev(at("clamp", "limit") + 0.2, "check", { k: 0 });
  ev(at("refuse", "refused"), "verdict");
  ev(T.fault.start + 0.2, "amber");
  ev(KILLW, "thud"); ev(READS + 0.05, "chime"); ev(at("kill", "zero"), "check", { k: 2 });
  ev(T.rest.start + 0.5, "amber"); ev(at("rest", "nobody"), "check", { k: 1 });

  // the console's own words, enlarged: the latest matching event, or the banner
  const CALLS = [[T.live.start, null], [at("clamp", "clamps") - 0.2, "limit"], [T.refuse.start + 0.3, "refused"], [T.fault.start + 0.3, "banner"], [T.trust.start, null]];
  const TAGS = { bad: "Servo fault", warn: "Holding", ok: "Recovered" };
  function callout(t, st) {
    let k = 0; for (let i = 0; i < CALLS.length; i++) if (t >= CALLS[i][0]) k = i;
    const what = CALLS[k][1], box = $("c-call");
    let tone = null, tag = "", title = "", body = "";
    if (what === "banner" && st.banner) { tone = st.banner.tone; tag = st.tag.text; title = st.banner.title; body = st.banner.body; }
    else if (what && what !== "banner") { const e = st.events.find((x) => x.kind === what); if (e) { tone = e.tone; tag = e.kind + " · " + e.time; title = e.text; body = "/dev/so101/events, as the console shows it"; } }
    if (!tone) { box.style.opacity = 0; return; }
    box.className = "call " + tone; $("c-ctag").textContent = tag; $("c-ct").textContent = title; $("c-cb").textContent = body;
    const p = seg(t, CALLS[k][0], CALLS[k][0] + 0.45); show(box, p, 24);
  }
  function consoleScene(t) {
    const r = recAt(t);
    const fr = drawConsole(r);
    callout(t, fr.state);
    camera(t);
    for (const x of TERM) x.el.style.display = x.t <= r ? "" : "none";
    let s = SLOTS[0]; for (const x of SLOTS) if (t >= x[0]) s = x;
    $("c-sid").textContent = s[1]; $("c-sd").textContent = s[2];
    const u = t - T.live.start;
    show($("c-win"), segO(u, 0, 0.7), 30); show($("c-term"), segO(u, 0.25, 0.95), 30); show($("c-slot"), segO(u, 0.45, 1.15), 30);
    show($("c-note"), segO(u, 0.6, 1.2), 10);
    $("c-slow").style.opacity = t > SLOW[0] - 0.1 && t < SLOW[1] + 0.3 ? clamp(Math.min((t - SLOW[0] + 0.1) / 0.25, (SLOW[1] + 0.3 - t) / 0.25)) : 0;
  }

  // ======================= other scenes =======================
  function hook(t) {
    const f = frameAt(pw(t, [[0, R.move], [T.problem.start, R.move + 3.2]]));
    window.SO101.drawArm($("hk-arm"), f.state.pose.degrees, "#E4572E");
    show($("hk-k"), seg(t, 0.15, 0.8)); show($("hk-t"), seg(t, 0.35, 1.0), 30); show($("hk-s"), seg(t, at("hook", "community") - 0.2, at("hook", "community") + 0.4));
    show($("hk-src"), seg(t, 1.2, 1.8), 8); css($("hk-arm"), { opacity: seg(t, 0, 0.6) });
  }
  ev(at("problem", "python"), "pop", { k: 0 }); ev(at("problem", "crashes"), "thud"); ev(at("problem", "nothing"), "pop", { k: 2 });
  function problem(t) {
    const u = t - T.problem.start;
    show($("pr-t"), seg(u, 0.1, 0.7));
    show($("pr-a"), seg(t, at("problem", "python") - 0.2, at("problem", "python") + 0.3), 30);
    show($("pr-b"), seg(t, at("problem", "crashes") - 0.15, at("problem", "crashes") + 0.3), 30);
    show($("pr-c"), seg(t, at("problem", "nothing") - 0.15, at("problem", "nothing") + 0.3), 30);
  }
  ev(at("qnx", "275") - 0.1, "pop", { k: 1 }); ev(at("qnx", "driver"), "pop", { k: 2 }); ev(at("qnx", "file"), "chime");
  function qnx(t) {
    const u = t - T.qnx.start;
    show($("qx-n"), seg(u, 0.1, 0.7), 30); show($("qx-l"), seg(t, at("qnx", "275") - 0.3, at("qnx", "275") + 0.3)); show($("qx-src"), seg(t, at("qnx", "cars"), at("qnx", "cars") + 0.5), 8);
    show($("qx-chip"), seg(t, at("qnx", "driver") - 0.2, at("qnx", "driver") + 0.3));
    show($("qx-tree"), seg(t, at("qnx", "turns") - 0.3, at("qnx", "turns") + 0.3), 30); show($("qx-slot"), seg(t, at("qnx", "file"), at("qnx", "file") + 0.5), 20);
  }
  ev(at("sim", "simulated"), "amber"); ev(at("sim", "real"), "check", { k: 0 });
  function sim(t) {
    const u = t - T.sim.start;
    show($("sm-chip"), seg(u, 0.1, 0.6)); show($("sm-slots"), seg(t, at("sim", "way") - 0.2, at("sim", "way") + 0.4), 24);
    show($("sm-sim"), seg(t, at("sim", "simulated") - 0.3, at("sim", "simulated") + 0.3), 30); show($("sm-real"), seg(t, at("sim", "real") - 0.3, at("sim", "real") + 0.3), 30);
  }
  ev(at("trust", "50"), "pop", { k: 0 }); ev(at("trust", "sanitizers"), "pop", { k: 1 }); ev(at("trust", "listed"), "pop", { k: 2 });
  function trust(t) {
    const u = t - T.trust.start;
    show($("tr-t"), seg(u, 0.1, 0.6)); show($("tr-a"), seg(t, at("trust", "50") - 0.3, at("trust", "50") + 0.2), 30);
    show($("tr-b"), seg(t, at("trust", "sanitizers") - 0.3, at("trust", "sanitizers") + 0.2), 30); show($("tr-c"), seg(t, at("trust", "listed") - 0.4, at("trust", "listed") + 0.2), 30);
    show($("tr-n"), seg(t, at("trust", "listed") + 0.4, at("trust", "listed") + 1.0), 8);
  }
  ev(T.close.start + 0.15, "final");
  function close(t) {
    const u = t - T.close.start;
    show($("cl-mark"), segO(u, 0.1, 0.8), 24); show($("cl-line"), seg(u, 0.6, 1.2)); show($("cl-cta"), seg(t, at("close", "open") - 0.1, at("close", "open") + 0.4));
    show($("cl-small"), seg(t, at("close", "real") - 0.2, at("close", "real") + 0.3));
  }

  const RUN = { "s-hook": hook, "s-problem": problem, "s-qnx": qnx, "s-sim": sim, "s-con": consoleScene, "s-trust": trust, "s-close": close };
  window.seek = function (t) {
    for (const id in WIN) {
      const [a, b] = WIN[id], el = $(id);
      const on = t > a - 0.01 && t < b + 0.01;
      el.style.visibility = on ? "visible" : "hidden";
      if (!on) { el.style.opacity = 0; continue; }
      const o = id === "s-hook" ? 1 : seg(t, a, a + FADE); // the new scene fades in over the old one
      el.style.opacity = o; el.style.zIndex = Object.keys(WIN).indexOf(id);
      RUN[id](t);
    }
  };
  EVENTS.sort((a, b) => a.t - b.t);
  document.fonts.ready.then(() => window.seek(0));
})();
