// so101 console: lays out the JSON the bridge sends. Every word and number comes from the
// server (so101_bridge/view.py); this file only draws. No network beyond this origin.
"use strict";

(function () {
  const SVG_NS = "http://www.w3.org/2000/svg";
  const DASH = "—";
  const TICKS_PER_TURN = 4096;
  const INK = "#16191C";
  const ORANGE = "#E4572E";
  const GRID = "#E3DFD6";
  const AMBER = "#A8650E";
  const AMBER_BG = "#FAEED7";
  const DARK = "#23272B";
  const PAPER = "#F6F4EF";
  const GHOST = "#DAD5CA";
  const HIST_ALERT_FROM_US = 20; // bins from +20 µs up are drawn in orange, as in the mock
  const POLL_MS = 500;

  // Side-view schematic: link lengths and angle offsets chosen so the mock's sample pose
  // draws like the mock. They are not calibrated to a real SO-101.
  const SHOULDER = { x: 200, y: 290 };
  const LINKS = [
    { length: 145, width: 34 },
    { length: 100, width: 27 },
    { length: 53, width: 21 },
  ];
  const LIFT_OFFSET = -33.7;
  const ELBOW_OFFSET = 82.6;
  const WRIST_OFFSET = -8.2;
  const SAMPLE_POSE = { shoulder_lift: -41.1, elbow_flex: 14.6, wrist_flex: 51.2, gripper: -11.2 };

  const ICONS = {
    x: ["M7 7l10 10 M17 7L7 17"],
    check: ["M5 12.5l4.5 4.5L19 7.5"],
    restart: ["M19 12a7 7 0 1 1-2.05-4.95 M19 4.5v4h-4"],
    laptop: ["M5 5h14v10H5z", "M3 18.5h18"],
  };

  const byId = (id) => document.getElementById(id);

  function html(tag, className, text) {
    const node = document.createElement(tag);
    if (className) node.className = className;
    if (text !== undefined && text !== null) node.textContent = text;
    return node;
  }

  function svg(tag, attrs, text) {
    const node = document.createElementNS(SVG_NS, tag);
    for (const [name, value] of Object.entries(attrs || {})) node.setAttribute(name, value);
    if (text !== undefined) node.textContent = text;
    return node;
  }

  function clear(node) {
    while (node.firstChild) node.removeChild(node.firstChild);
  }

  function show(value) {
    return value === null || value === undefined ? DASH : String(value);
  }

  function icon(name, size) {
    const node = svg("svg", { width: size, height: size, viewBox: "0 0 24 24", "aria-hidden": "true", class: "ic" });
    drawIcon(node, name);
    return node;
  }

  function drawIcon(node, name) {
    clear(node);
    for (const d of ICONS[name] || []) {
      node.appendChild(svg("path", {
        d: d, fill: "none", stroke: "currentColor", "stroke-width": "1.7",
        "stroke-linecap": "round", "stroke-linejoin": "round",
      }));
    }
  }

  // Header, banner and the screen-reader announcement.
  let lastAnnounced = "";

  function renderTop(state) {
    document.title = state.title;
    const tag = byId("tag");
    tag.className = "tag " + state.tag.tone;
    tag.textContent = state.tag.text;
    byId("m-host").textContent = state.meta.host;
    byId("m-platform").textContent = state.meta.platform;
    byId("m-pid").textContent = show(state.meta.pid);
    byId("m-up").textContent = "up " + show(state.meta.up);
    byId("m-sim").hidden = !state.meta.simulated;
    const message = state.banner ? state.banner.title : state.tag.text;
    if (message !== lastAnnounced) {
      byId("announce").textContent = message;
      lastAnnounced = message;
    }
  }

  function renderBanner(banner) {
    const box = byId("banner");
    box.hidden = !banner;
    if (!banner) return;
    box.className = "banner " + banner.tone;
    drawIcon(byId("banner-icon"), banner.icon);
    byId("banner-title").textContent = banner.title;
    byId("banner-body").textContent = banner.body;
  }

  // Screen 16: the start-up steps.
  function renderSteps(steps) {
    const list = byId("steps");
    clear(list);
    for (const step of steps || []) {
      const item = html("li");
      const mark = html("span", "st" + (step.state === "done" ? " d" : step.state === "active" ? " a" : ""));
      if (step.state === "done") mark.appendChild(icon("check", 14));
      item.appendChild(mark);
      const text = html("span");
      for (const part of step.parts) {
        if (part.host) text.appendChild(document.createTextNode(location.host));
        else text.appendChild(part.mono ? html("span", "mono", part.text) : document.createTextNode(part.text));
      }
      item.appendChild(text);
      list.appendChild(item);
    }
    drawArm(byId("ghost"), SAMPLE_POSE, GHOST);
  }

  // Pose: a side view drawn from the joint angles.
  function point(from, degrees, length) {
    const radians = (degrees * Math.PI) / 180;
    return { x: from.x + length * Math.cos(radians), y: from.y + length * Math.sin(radians) };
  }

  function drawArm(node, degrees, colour) {
    clear(node);
    const lift = degrees.shoulder_lift || 0;
    const elbow = degrees.elbow_flex || 0;
    const wrist = degrees.wrist_flex || 0;
    const gripper = degrees.gripper || 0;
    const headings = [lift + LIFT_OFFSET];
    headings.push(headings[0] + elbow + ELBOW_OFFSET);
    headings.push(headings[1] + wrist + WRIST_OFFSET);
    node.appendChild(svg("ellipse", { cx: 200, cy: 372, rx: 130, ry: 6, fill: INK, opacity: ".07" }));
    node.appendChild(svg("rect", { x: 136, y: 318, width: 128, height: 50, rx: 8, fill: colour, stroke: INK, "stroke-width": 2 }));
    node.appendChild(svg("rect", { x: 166, y: 296, width: 68, height: 30, rx: 4, fill: DARK }));
    const joints = [SHOULDER];
    LINKS.forEach((link, index) => {
      const start = joints[index];
      const end = point(start, headings[index], link.length);
      joints.push(end);
      const line = { x1: start.x, y1: start.y, x2: end.x, y2: end.y, "stroke-linecap": "round" };
      node.appendChild(svg("line", Object.assign({ stroke: INK, "stroke-width": link.width + 4 }, line)));
      node.appendChild(svg("line", Object.assign({ stroke: colour, "stroke-width": link.width }, line)));
    });
    joints.slice(0, 3).forEach((joint, index) => {
      const half = 19 - index * 2;
      node.appendChild(svg("rect", { x: joint.x - half, y: joint.y - 15, width: half * 2, height: 30, rx: 4, fill: DARK }));
      node.appendChild(svg("circle", { cx: joint.x, cy: joint.y, r: 7 - index * 0.5, fill: PAPER, stroke: INK, "stroke-width": 2 }));
    });
    const wristEnd = joints[3];
    const spread = Math.min(30, Math.max(4, 10 + (gripper - SAMPLE_POSE.gripper) * 0.6));
    for (const side of [-1, 1]) {
      const tip = point(wristEnd, headings[2] + side * spread, 44);
      const jaw = { x1: wristEnd.x, y1: wristEnd.y, x2: tip.x, y2: tip.y, "stroke-linecap": "round" };
      node.appendChild(svg("line", Object.assign({ stroke: INK, "stroke-width": 11 }, jaw)));
      node.appendChild(svg("line", Object.assign({ stroke: colour, "stroke-width": 7 }, jaw)));
    }
    node.appendChild(svg("rect", { x: wristEnd.x - 15, y: wristEnd.y - 12, width: 30, height: 24, rx: 4, fill: DARK }));
    node.appendChild(svg("circle", { cx: wristEnd.x, cy: wristEnd.y, r: 5, fill: PAPER, stroke: INK, "stroke-width": 2 }));
  }

  function renderPose(pose) {
    drawArm(byId("pose"), pose.known ? pose.degrees : SAMPLE_POSE, pose.known ? ORANGE : GHOST);
  }

  function renderClients(clients) {
    const box = byId("clients");
    clear(box);
    if (!clients.length) {
      box.appendChild(html("p", "mut small", "No client has /dev/so101 open."));
      return;
    }
    for (const client of clients) {
      const row = html("div", "cli");
      row.appendChild(html("span", "mono", client.name));
      row.appendChild(html("span", "mut", client.detail));
      row.appendChild(html("span", "tag neutral", client.rights));
      box.appendChild(row);
    }
  }

  // Joints table with the range track.
  function percent(ticks) {
    return (100 * ticks) / TICKS_PER_TURN + "%";
  }

  function track(joint) {
    const bar = html("div", "track");
    if (joint.min !== null && joint.max !== null) {
      const lim = html("span", "lim");
      lim.style.left = percent(joint.min);
      lim.style.width = percent(joint.max - joint.min);
      bar.appendChild(lim);
    }
    if (joint.goal !== null) {
      const goal = html("span", "gl");
      goal.style.left = percent(joint.goal);
      bar.appendChild(goal);
    }
    if (joint.present !== null) {
      const dot = html("span", "pp");
      dot.style.left = percent(joint.present);
      bar.appendChild(dot);
    }
    return bar;
  }

  function renderJoints(joints) {
    const body = byId("joints");
    clear(body);
    for (const joint of joints) {
      const row = html("tr", joint.stale ? "jr stale" : "jr");
      const name = html("td");
      name.appendChild(html("b", null, joint.name));
      name.appendChild(html("span", "mut", " · id " + joint.id));
      if (joint.stale) name.appendChild(html("span", "tag bad", "no reply"));
      row.appendChild(name);
      row.appendChild(html("td", "num", show(joint.present)));
      row.appendChild(html("td", "num mut", show(joint.goal)));
      const cell = html("td", "trk");
      cell.appendChild(track(joint));
      row.appendChild(cell);
      row.appendChild(html("td", "num", show(joint.angle)));
      row.appendChild(html("td", "num", show(joint.load)));
      row.appendChild(html("td", "num", show(joint.temp)));
      row.appendChild(html("td", "num mut", show(joint.torque)));
      body.appendChild(row);
    }
  }

  // elbow_flex, last 3 s.
  function niceStep(range) {
    for (const step of [20, 50, 100, 200, 250, 500, 1000]) {
      if (range / step <= 5) return step;
    }
    return 1000;
  }

  function renderElbow(elbow) {
    const node = byId("elbow");
    clear(node);
    const left = 56;
    const right = 740;
    const top = 22;
    const bottom = 114;
    const values = elbow.points.map((p) => p[1]);
    const low = values.length ? Math.min(...values) : 2048;
    const high = values.length ? Math.max(...values) : 2048;
    const step = niceStep(Math.max(high - low, 1));
    const floor = Math.floor(low / step) * step;
    const ceil = floor + 5 * step >= high ? floor + 5 * step : Math.ceil(high / step) * step;
    const yOf = (v) => bottom - ((v - floor) / (ceil - floor)) * (bottom - top);
    const xOf = (s) => left + (s / elbow.window_s) * (right - left);
    for (let v = floor; v <= ceil; v += step) {
      node.appendChild(svg("line", { x1: left, x2: right, y1: yOf(v), y2: yOf(v), stroke: GRID }));
      node.appendChild(svg("text", { x: 48, y: yOf(v) + 4, "text-anchor": "end", class: "ax" }, String(v)));
    }
    for (let s = 0; s <= elbow.window_s; s += 0.5) {
      node.appendChild(svg("text", { x: xOf(s), y: 138, "text-anchor": "middle", class: "ax" }, s.toFixed(1) + " s"));
    }
    for (const gap of elbow.gaps) {
      node.appendChild(svg("rect", { x: xOf(gap.from), y: top, width: Math.max(1, xOf(gap.to) - xOf(gap.from)), height: bottom - top, fill: AMBER_BG }));
      node.appendChild(svg("line", { x1: xOf(gap.from), x2: xOf(gap.from), y1: top, y2: bottom, stroke: AMBER, "stroke-dasharray": "3 3" }));
      node.appendChild(svg("text", { x: xOf(gap.from) - 6, y: 36, "text-anchor": "end", class: "lab", fill: AMBER }, "driver gone"));
      if (gap.down_ms !== null) {
        node.appendChild(svg("text", { x: xOf(gap.from) - 6, y: 52, "text-anchor": "end", class: "lab", fill: AMBER }, "down " + gap.down_ms + " ms"));
      }
    }
    if (elbow.points.length > 1) {
      const points = elbow.points.map((p) => xOf(p[0]).toFixed(1) + "," + yOf(p[1]).toFixed(1)).join(" ");
      node.appendChild(svg("polyline", { points: points, fill: "none", stroke: INK, "stroke-width": 2.2 }));
    }
    if (elbow.jump && elbow.gaps.length) {
      const last = elbow.gaps[elbow.gaps.length - 1];
      node.appendChild(svg("text", { x: xOf(last.to) + 8, y: 58, class: "lab" }, elbow.jump));
    }
  }

  // Loop timing histogram from the driver's own /dev/so101/timing.
  function usLabel(value) {
    return (value < 0 ? String(value) : "+" + value) + " µs";
  }

  function renderKv(box, pairs) {
    clear(box);
    for (const [label, value] of pairs) {
      const item = html("span", null, label + " ");
      item.appendChild(html("b", null, value));
      box.appendChild(item);
    }
  }

  function renderTiming(timing) {
    const node = byId("hist");
    clear(node);
    if (!timing) {
      byId("timing-sub").textContent = "waiting for /dev/so101/timing";
      renderKv(byId("timing-kv"), []);
      return;
    }
    byId("timing-sub").textContent = timing.subtitle;
    const left = 34;
    const width = 476;
    const base = 140;
    const tall = 126;
    for (const y of [140, 77, 14]) node.appendChild(svg("line", { x1: left, x2: left + width, y1: y, y2: y, stroke: GRID }));
    const bins = timing.hist.length;
    const slot = width / bins;
    const peak = Math.sqrt(Math.max(1, ...timing.hist));
    timing.hist.forEach((count, index) => {
      const height = (Math.sqrt(count) / peak) * tall;
      const edge = timing.lo_us + index * timing.bin_us;
      const alert = edge >= HIST_ALERT_FROM_US;
      node.appendChild(svg("rect", {
        x: (left + 1 + index * slot).toFixed(1), y: (base - height).toFixed(1),
        width: (slot - 2).toFixed(1), height: height.toFixed(1),
        fill: alert ? ORANGE : INK, opacity: alert ? "0.9" : "0.82",
      }));
    });
    const span = bins * timing.bin_us;
    for (let edge = Math.ceil(timing.lo_us / 20) * 20; edge <= timing.lo_us + span; edge += 20) {
      const x = left + ((edge - timing.lo_us) / span) * width;
      node.appendChild(svg("text", { x: x.toFixed(1), y: 158, "text-anchor": "middle", class: "ax" }, usLabel(edge)));
    }
    node.appendChild(svg("text", { x: 28, y: 22, "text-anchor": "end", class: "ax" }, "√n"));
    renderKv(byId("timing-kv"), timing.kv);
  }

  // Worst period error per second over 60 s, with the 40 µs line.
  function renderPeriod(period) {
    const node = byId("period");
    clear(node);
    const left = 6;
    const right = 514;
    const base = 80;
    const tall = 72;
    const values = period.points.map((p) => p[1]);
    const scale = Math.max(period.line_us * 1.25, ...values, 1);
    const yOf = (v) => base - (Math.max(0, v) / scale) * tall;
    node.appendChild(svg("line", { x1: 0, x2: 520, y1: base, y2: base, stroke: GRID }));
    node.appendChild(svg("line", { x1: 0, x2: 520, y1: yOf(period.line_us), y2: yOf(period.line_us), stroke: ORANGE, "stroke-dasharray": "2 4", opacity: ".6" }));
    if (period.points.length > 1) {
      const points = period.points.map((p) => (left + (p[0] / period.window_s) * (right - left)).toFixed(1) + "," + yOf(p[1]).toFixed(1)).join(" ");
      node.appendChild(svg("polyline", { points: points, fill: "none", stroke: INK, "stroke-width": 1.1 }));
    }
    renderKv(byId("period-kv"), period.kv);
  }

  function renderEvents(events) {
    const box = byId("events");
    clear(box);
    if (!events.length) {
      box.appendChild(html("p", "mut small", "No events yet."));
      return;
    }
    for (const event of events) {
      const row = html("div", "evr");
      row.appendChild(html("span", "mono mut", event.time));
      row.appendChild(html("span", "tag " + event.tone, event.kind));
      row.appendChild(html("span", null, event.text));
      box.appendChild(row);
    }
  }

  function render(state) {
    renderTop(state);
    renderBanner(state.banner);
    const connecting = state.screen === "connecting";
    byId("connecting").hidden = !connecting;
    byId("live").hidden = connecting;
    if (connecting) {
      renderSteps(state.steps);
      return;
    }
    renderPose(state.pose);
    renderClients(state.clients);
    renderJoints(state.joints);
    renderElbow(state.elbow);
    renderTiming(state.timing);
    renderPeriod(state.period);
    renderEvents(state.events);
  }

  function unreachable() {
    const tag = byId("tag");
    tag.className = "tag neutral";
    tag.textContent = "Reconnecting to the bridge";
  }

  function poll() {
    fetch("/api/state", { cache: "no-store" })
      .then((reply) => (reply.ok ? reply.json() : Promise.reject(reply.status)))
      .then(render, unreachable)
      .finally(() => setTimeout(poll, POLL_MS));
  }

  function start() {
    if (!("EventSource" in window)) {
      poll();
      return;
    }
    const stream = new EventSource("/api/stream");
    stream.onmessage = (message) => render(JSON.parse(message.data));
    stream.onerror = unreachable;
  }

  start();
})();
