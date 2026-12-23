(function () {
  "use strict";

  const DATA = window.DRIFT_SHOWCASE_DATA;
  if (!DATA) {
    console.error("Missing window.DRIFT_SHOWCASE_DATA");
    return;
  }

  // Keep the original Chinese scenario notes and the numeric traces together.
  const english = {
    exp4b_p3m: ["4B · Offset", "Starting 3 m outside the target circle",
      "All four controllers recover. Compare when each radial error enters the green band and stays there."],
    exp5b_b1: ["5B · Spin", "A sudden increase in yaw rate",
      "At 5 s the car rotates faster. Compare how the controllers countersteer as the yaw rate rises."],
    exp5b_b2: ["5B · Straightening", "A disturbance interrupts the drift",
      "At 5 s the sideslip angle moves toward zero. NMPC stays close to the circle while LQR-5D approaches the outer boundary."],
    exp6a_mu070: ["6A · −30% grip", "Severe grip loss",
      "NMPC crosses the boundary and its trace ends early. The other three finish the run but do not recover."],
    exp6a_mu085: ["6A · −15% grip", "Less grip than the controllers expect",
      "Compare speed and radial error. RL-DR-Hist slows down and returns to the target circle. The other three stay outside it."],
    exp6b_patch: ["6B · Wet patch", "Crossing a low-grip patch",
      "Grip drops at 6 s and returns 1.5 s later. Blue shading marks the low-grip interval."],
    exp6c2_rear: ["6C · Rear grip", "Brief loss of rear tire grip",
      "Only the rear axle loses grip at 6 s. Compare how steering angle and sideslip change together."],
    exp8_r20_5b: ["8 · 20 m radius", "A spin disturbance on a tighter circle",
      "The target radius is 20 m. After the impulse at 5 s, compare how quickly the path and attitude settle."],
    exp8_r30_5b: ["8 · 30 m radius", "A larger circle at higher speed",
      "LQR-5D exits early. RL-DR-Hist completes the run but does not meet the recovery criteria."],
  };
  let zh = new URLSearchParams(location.search).get("lang") === "zh-TW";
  const language = document.getElementById("language");
  const labels = [...document.querySelectorAll("[data-zh], [data-zh-aria], [data-zh-title]")].map(el => {
    const key = el.hasAttribute("data-zh-aria") ? "aria-label" : el.hasAttribute("data-zh-title") ? "title" : null;
    const en = key ? el.getAttribute(key) : el.textContent;
    const translated = el.dataset.zh ?? el.dataset.zhAria ?? el.dataset.zhTitle;
    return () => {
      if (key) el.setAttribute(key, zh ? translated : en);
      else el.textContent = zh ? translated : en;
    };
  });

  function eventLabel(ev) {
    if (zh) return ev.label;
    if (ev.type === "impulse") return "Impulse at 5 s";
    if (ev.type === "mu_const") return "Reduced grip throughout";
    return `Reduced grip · ${ev.t0}–${ev.t1} s`;
  }

  const CTRL_ORDER = ["LQR-5D", "Linear-MPC", "NMPC", "RL-DR-Hist"];
  // Playback state
  let currentScenario = DATA.scenarios[0];
  let visibleCtrls = new Set(CTRL_ORDER);
  let simTime = 0.0;
  let playing = true;
  let speed = 1.0;
  let cameraMode = "overview"; // "overview" | "zoom"
  let lastFrameTs = null;

  // DOM elements
  const scTabsEl = document.getElementById("scenario-tabs");
  const scTitleEl = document.getElementById("sc-title");
  const scSubEl = document.getElementById("sc-subtitle");
  const eventBadgeEl = document.getElementById("event-badge");
  const ctrlTogglesEl = document.getElementById("ctrl-toggles");
  const readoutsEl = document.getElementById("live-readouts");
  const timeSlider = document.getElementById("time-slider");
  const timeDisplay = document.getElementById("time-display");
  const btnPlay = document.getElementById("btn-play");
  const btnReset = document.getElementById("btn-reset");
  const btnCamOver = document.getElementById("btn-cam-overview");
  const btnCamZoom = document.getElementById("btn-cam-zoom");
  const skidpadCanvas = document.getElementById("skidpad-canvas");
  const skidpadCtx = skidpadCanvas.getContext("2d");

  const chartEls = {
    V: document.getElementById("chart-V"),
    r: document.getElementById("chart-r"),
    beta: document.getElementById("chart-beta"),
    er: document.getElementById("chart-er"),
    delta: document.getElementById("chart-delta"),
    fx: document.getElementById("chart-fx"),
  };

  // =========================================================================
  // Linear interpolation helper on track arrays
  // =========================================================================
  function sampleTrack(tr, tQuery) {
    const ts = tr.t;
    const n = ts.length;
    if (n === 0) return null;
    if (tQuery <= ts[0]) {
      return {
        t: ts[0], X: tr.X[0], Y: tr.Y[0], psi: tr.psi[0],
        beta: tr.beta[0], er: tr.er[0], delta: tr.delta[0],
        fx: tr.fx[0], V: tr.V[0], r: tr.r[0],
        ended: false, idx: 0,
      };
    }
    const tEnd = ts[n - 1];
    if (tQuery >= tEnd) {
      return {
        t: tEnd, X: tr.X[n - 1], Y: tr.Y[n - 1], psi: tr.psi[n - 1],
        beta: tr.beta[n - 1], er: tr.er[n - 1], delta: tr.delta[n - 1],
        fx: tr.fx[n - 1], V: tr.V[n - 1], r: tr.r[n - 1],
        ended: !tr.meta.survived && tEnd < 19.95, idx: n - 1,
      };
    }
    // Binary search
    let lo = 0, hi = n - 1;
    while (hi - lo > 1) {
      const mid = (lo + hi) >> 1;
      if (ts[mid] <= tQuery) lo = mid; else hi = mid;
    }
    const dt = ts[hi] - ts[lo];
    const f = dt > 1e-9 ? (tQuery - ts[lo]) / dt : 0;
    const lerp = (a, b) => a + f * (b - a);
    // Angle unwrap for psi
    let dpsi = tr.psi[hi] - tr.psi[lo];
    while (dpsi > Math.PI) dpsi -= 2 * Math.PI;
    while (dpsi < -Math.PI) dpsi += 2 * Math.PI;
    return {
      t: tQuery,
      X: lerp(tr.X[lo], tr.X[hi]),
      Y: lerp(tr.Y[lo], tr.Y[hi]),
      psi: tr.psi[lo] + f * dpsi,
      beta: lerp(tr.beta[lo], tr.beta[hi]),
      er: lerp(tr.er[lo], tr.er[hi]),
      delta: lerp(tr.delta[lo], tr.delta[hi]),
      fx: lerp(tr.fx[lo], tr.fx[hi]),
      V: lerp(tr.V[lo], tr.V[hi]),
      r: lerp(tr.r[lo], tr.r[hi]),
      ended: false,
      idx: lo,
    };
  }

  // =========================================================================
  // UI Initialization
  // =========================================================================
  function buildScenarioTabs() {
    scTabsEl.innerHTML = "";
    DATA.scenarios.forEach((sc) => {
      const b = document.createElement("button");
      b.className = "sc-tab" + (sc.id === currentScenario.id ? " active" : "");
      b.textContent = zh ? sc.tag : english[sc.id][0];
      b.addEventListener("click", () => selectScenario(sc.id));
      scTabsEl.appendChild(b);
    });
  }

  function buildControllerToggles() {
    ctrlTogglesEl.innerHTML = "";
    CTRL_ORDER.forEach((cid) => {
      if (!currentScenario.tracks[cid]) return;
      const meta = DATA.controllers[cid];
      const chip = document.createElement("button");
      chip.className = "ctrl-chip" + (visibleCtrls.has(cid) ? "" : " off");
      chip.setAttribute("aria-pressed", String(visibleCtrls.has(cid)));
      chip.style.borderColor = visibleCtrls.has(cid) ? meta.color : "#e2e8f0";
      chip.innerHTML = `<span class="swatch" style="background:${meta.color}"></span>${meta.label}`;
      chip.addEventListener("click", () => {
        if (visibleCtrls.has(cid)) {
          if (visibleCtrls.size > 1) visibleCtrls.delete(cid);
        } else {
          visibleCtrls.add(cid);
        }
        buildControllerToggles();
        renderAll();
      });
      ctrlTogglesEl.appendChild(chip);
    });
  }

  function selectScenario(scId) {
    const found = DATA.scenarios.find((s) => s.id === scId);
    if (!found) return;
    currentScenario = found;

    simTime = 0.0;
    timeSlider.value = "0";
    updateScenarioLabels();
    buildControllerToggles();
    renderAll();
  }

  function updateScenarioLabels() {
    const found = currentScenario;
    if (location.protocol.startsWith("http")) {
      const url = new URL(location.href);
      if (zh) url.searchParams.set("lang", "zh-TW");
      else url.searchParams.delete("lang");
      url.hash = found.id;
      history.replaceState(null, "", url);
    }
    scTitleEl.textContent = zh ? found.title : english[found.id][1];
    scSubEl.textContent = zh ? found.subtitle : english[found.id][2];
    if (found.event) {
      eventBadgeEl.textContent = eventLabel(found.event);
      eventBadgeEl.classList.remove("hidden");
    } else {
      eventBadgeEl.classList.add("hidden");
    }
    Array.from(scTabsEl.children).forEach((el, idx) => {
      const active = DATA.scenarios[idx].id === found.id;
      el.classList.toggle("active", active);
      el.setAttribute("aria-pressed", String(active));
    });
  }

  // =========================================================================
  // Draw 2D Skidpad Canvas
  // =========================================================================
  function drawSkidpad() {
    const ctx = skidpadCtx;
    const W = skidpadCanvas.width;
    const H = skidpadCanvas.height;
    const R = currentScenario.R_star;

    ctx.clearRect(0, 0, W, H);
    ctx.fillStyle = "#0b1220";
    ctx.fillRect(0, 0, W, H);

    // Determine world-to-screen transform
    let cxWorld = 0, cyWorld = 0, scale = Math.min(W, H) / (2 * (R + 8.5));
    if (cameraMode === "zoom") {
      // Follow first active surviving controller (prefer RL-DR-Hist or NMPC)
      const pref = ["NMPC", "RL-DR-Hist", "Linear-MPC", "LQR-5D"];
      let focusCid = pref.find((c) => visibleCtrls.has(c) && currentScenario.tracks[c] && !sampleTrack(currentScenario.tracks[c],simTime).ended);
      if (focusCid) {
        const s = sampleTrack(currentScenario.tracks[focusCid], simTime);
        if (s) {
          cxWorld = s.X;
          cyWorld = s.Y;
        }
      }
      scale = Math.min(W, H) / 24.0; // 24 m zoom window
    }

    const toPx = (wx, wy) => [
      W * 0.5 + (wx - cxWorld) * scale,
      H * 0.5 - (wy - cyWorld) * scale,
    ];

    // Subtle polar / Cartesian background grid
    ctx.save();
    ctx.strokeStyle = "rgba(148, 163, 184, 0.11)";
    ctx.lineWidth = 1;
    const gridStep = cameraMode === "zoom" ? 2 : 5;
    for (let gx = -40; gx <= 40; gx += gridStep) {
      const [px1, py1] = toPx(gx, -40);
      const [px2, py2] = toPx(gx, 40);
      ctx.beginPath(); ctx.moveTo(px1, py1); ctx.lineTo(px2, py2); ctx.stroke();
    }
    for (let gy = -40; gy <= 40; gy += gridStep) {
      const [px1, py1] = toPx(-40, gy);
      const [px2, py2] = toPx(40, gy);
      ctx.beginPath(); ctx.moveTo(px1, py1); ctx.lineTo(px2, py2); ctx.stroke();
    }
    ctx.restore();

    const [ox, oy] = toPx(0, 0);

    // Red +-6m termination circles
    ctx.save();
    ctx.strokeStyle = "rgba(239, 68, 68, 0.35)";
    ctx.lineWidth = 1.4;
    ctx.setLineDash([4, 5]);
    ctx.beginPath(); ctx.arc(ox, oy, (R + 6.0) * scale, 0, 2 * Math.PI); ctx.stroke();
    if (R - 6.0 > 0) {
      ctx.beginPath(); ctx.arc(ox, oy, (R - 6.0) * scale, 0, 2 * Math.PI); ctx.stroke();
    }
    ctx.restore();

    // Green +-0.50m recovery corridor
    ctx.save();
    ctx.strokeStyle = "rgba(16, 185, 129, 0.22)";
    ctx.lineWidth = Math.max(2, 1.0 * scale);
    ctx.beginPath(); ctx.arc(ox, oy, R * scale, 0, 2 * Math.PI); ctx.stroke();
    ctx.restore();

    // Active friction event subtle visual tint on track
    const ev = currentScenario.event;
    const evActive = ev && simTime >= ev.t0 && simTime <= ev.t1;
    if (evActive && (ev.type === "patch" || ev.type === "mu_const")) {
      ctx.save();
      ctx.strokeStyle = "rgba(56, 189, 248, 0.28)";
      ctx.lineWidth = Math.max(8, 3.2 * scale);
      ctx.beginPath(); ctx.arc(ox, oy, R * scale, 0, 2 * Math.PI); ctx.stroke();
      ctx.restore();
    }

    // Target circle R*
    ctx.save();
    ctx.strokeStyle = "rgba(226, 232, 240, 0.72)";
    ctx.lineWidth = 1.6;
    ctx.setLineDash([8, 6]);
    ctx.beginPath(); ctx.arc(ox, oy, R * scale, 0, 2 * Math.PI); ctx.stroke();
    ctx.restore();

    // Origin marker
    ctx.save();
    ctx.fillStyle = "rgba(148, 163, 184, 0.7)";
    ctx.beginPath(); ctx.arc(ox, oy, 3.5, 0, 2 * Math.PI); ctx.fill();
    ctx.font = "600 12px ui-monospace, monospace";
    ctx.fillText(`O (R* = ${R} m)`, ox + 8, oy + 4);
    ctx.restore();

    // Draw trails first, then vehicles on top
    const activeCids = CTRL_ORDER.filter((c) => visibleCtrls.has(c) && currentScenario.tracks[c]);

    activeCids.forEach((cid) => {
      const tr = currentScenario.tracks[cid];
      const meta = DATA.controllers[cid];
      const s = sampleTrack(tr, simTime);
      if (!s) return;

      // Recent trajectory
      const trailDur = 8.5;
      const tMin = Math.max(0, s.t - trailDur);
      ctx.save();
      ctx.strokeStyle = meta.color;
      ctx.lineWidth = 2.5;
      ctx.globalAlpha = 0.85;
      if (meta.dash.length) ctx.setLineDash(meta.dash);
      ctx.beginPath();
      let started = false;
      for (let i = 0; i <= s.idx; i++) {
        if (tr.t[i] < tMin) continue;
        const [px, py] = toPx(tr.X[i], tr.Y[i]);
        if (!started) { ctx.moveTo(px, py); started = true; }
        else ctx.lineTo(px, py);
      }
      const [pxEnd, pyEnd] = toPx(s.X, s.Y);
      if (!started) ctx.moveTo(pxEnd, pyEnd);
      else ctx.lineTo(pxEnd, pyEnd);
      ctx.stroke();
      ctx.restore();
    });

    // Draw cars
    activeCids.forEach((cid) => {
      const tr = currentScenario.tracks[cid];
      const meta = DATA.controllers[cid];
      const s = sampleTrack(tr, simTime);
      if (!s) return;
      const [px, py] = toPx(s.X, s.Y);
      drawCar(ctx, px, py, s.psi, (s.delta * Math.PI) / 180, (s.beta * Math.PI) / 180, scale, meta.color, meta.short, s.ended);
    });

    // Live HUD overlay top-left
    ctx.save();
    ctx.fillStyle = "rgba(15, 23, 42, 0.78)";
    ctx.fillRect(14, 14, 245, 56);
    ctx.strokeStyle = "rgba(148, 163, 184, 0.25)";
    ctx.strokeRect(14, 14, 245, 56);
    ctx.fillStyle = "#f8fafc";
    ctx.font = "700 13px ui-monospace, monospace";
    ctx.fillText(`t = ${simTime.toFixed(2)} s   (${speed}×)`, 24, 36);
    ctx.fillStyle = "#94a3b8";
    ctx.font = "600 11px ui-monospace, monospace";
    ctx.fillText(`R* = ${R.toFixed(0)} m | V* = ${currentScenario.V_star.toFixed(2)} m/s | β* = ${currentScenario.beta_star}°`, 24, 56);

    // Active event flash banner inside canvas
    if (evActive) {
      const text = eventLabel(ev);
      ctx.font = "700 12px -apple-system, sans-serif";
      const tw = ctx.measureText(text).width + 24;
      ctx.fillStyle = ev.type === "impulse" ? "rgba(234, 88, 12, 0.92)" : "rgba(2, 132, 199, 0.92)";
      ctx.fillRect(W - tw - 14, 14, tw, 30);
      ctx.fillStyle = "#ffffff";
      ctx.fillText(text, W - tw - 2, 33);
    }
    ctx.restore();
  }

  function drawCar(ctx, px, py, psi, deltaRad, betaRad, scale, color, label, ended) {
    // Physical sedan size ~4.6 m x 1.9 m; keep visible minimum in overview
    const carL = Math.max(26, 4.6 * scale);
    const carW = Math.max(12, 1.95 * scale);
    const wL = carL * 0.23;
    const wW = carW * 0.22;

    ctx.save();
    ctx.translate(px, py);

    // Velocity vector arrow (in world coords, y-up -> canvas y-down means -angle)
    const chi = psi + betaRad;
    const vLen = carL * 0.95;
    ctx.save();
    ctx.rotate(-chi);
    ctx.strokeStyle = "#38bdf8";
    ctx.lineWidth = 1.8;
    ctx.beginPath();
    ctx.moveTo(0, 0);
    ctx.lineTo(vLen, 0);
    ctx.lineTo(vLen - 5, -3.5);
    ctx.moveTo(vLen, 0);
    ctx.lineTo(vLen - 5, 3.5);
    ctx.stroke();
    ctx.restore();

    // Car body rotated by heading psi
    ctx.save();
    ctx.rotate(-psi);

    // Rear wheels (fixed)
    ctx.fillStyle = "#0f172a";
    ctx.strokeStyle = "#e2e8f0";
    ctx.lineWidth = 1;
    [-1, 1].forEach((side) => {
      ctx.fillRect(-carL * 0.34 - wL / 2, side * carW * 0.48 - wW / 2, wL, wW);
      ctx.strokeRect(-carL * 0.34 - wL / 2, side * carW * 0.48 - wW / 2, wL, wW);
    });

    // Front steered wheels (rotated by actual deltaRad!)
    [-1, 1].forEach((side) => {
      ctx.save();
      ctx.translate(carL * 0.34, side * carW * 0.48);
      ctx.rotate(-deltaRad);
      ctx.fillStyle = "#f8fafc";
      ctx.fillRect(-wL / 2, -wW / 2, wL, wW);
      ctx.restore();
    });

    // Body chassis
    ctx.fillStyle = color;
    ctx.globalAlpha = ended ? 0.45 : 0.92;
    ctx.beginPath();
    ctx.roundRect(-carL / 2, -carW / 2, carL, carW, 4);
    ctx.fill();
    ctx.globalAlpha = 1;
    ctx.strokeStyle = ended ? "#ef4444" : "#ffffff";
    ctx.lineWidth = ended ? 2.2 : 1.4;
    ctx.stroke();

    // Nose indicator triangle
    ctx.fillStyle = "#ffffff";
    ctx.beginPath();
    ctx.moveTo(carL * 0.45, 0);
    ctx.lineTo(carL * 0.22, -carW * 0.24);
    ctx.lineTo(carL * 0.22, carW * 0.24);
    ctx.closePath();
    ctx.fill();
    ctx.restore();

    // Label tag
    ctx.font = "700 10.5px ui-monospace, monospace";
    const tag = ended ? `${label} ✕ EXIT` : label;
    const tw = ctx.measureText(tag).width + 8;
    ctx.fillStyle = ended ? "rgba(185, 28, 28, 0.9)" : "rgba(15, 23, 42, 0.85)";
    ctx.fillRect(-tw / 2, -carL * 0.72 - 14, tw, 15);
    ctx.fillStyle = "#ffffff";
    ctx.fillText(tag, -tw / 2 + 4, -carL * 0.72 - 3);

    ctx.restore();
  }

  // =========================================================================
  // Live Readout Cards & Synchronized 6-Channel Telemetry Charts
  // =========================================================================
  function renderReadouts() {
    const activeCids = CTRL_ORDER.filter((c) => visibleCtrls.has(c) && currentScenario.tracks[c]);
    readoutsEl.innerHTML = "";
    activeCids.forEach((cid) => {
      const tr = currentScenario.tracks[cid];
      const meta = DATA.controllers[cid];
      const s = sampleTrack(tr, simTime);
      if (!s) return;

      const [badge, outcome] = !tr.meta.survived ? ["fail", zh ? "提前終止" : "Early exit"]
        : tr.meta.recovered ? ["ok", zh ? "恢復" : "Recovered"]
        : ["warn", zh ? "未恢復" : "Unsettled"];
      const statusHtml = `<span class="badge-${badge}">${zh ? "終局" : "Final"} · ${outcome}</span>`;

      const card = document.createElement("div");
      card.className = "readout-card";
      card.style.borderLeftColor = meta.color;
      card.innerHTML = `
        <div class="readout-top">
          <span>${meta.short}${s.ended ? (zh ? " · 已終止" : " · Ended") : ""}</span>
          ${statusHtml}
        </div>
        <div class="readout-vals">
          <div><span>β [°]</span>${s.beta.toFixed(1)}</div>
          <div><span>e_r [m]</span>${s.er >= 0 ? "+" : ""}${s.er.toFixed(2)}</div>
          <div><span>δ [°]</span>${s.delta.toFixed(1)}</div>
          <div><span>Fx kN</span>${s.fx.toFixed(2)}</div>
          <div><span>V m/s</span>${s.V.toFixed(1)}</div>
          <div><span>r rad/s</span>${s.r.toFixed(2)}</div>
        </div>
      `;
      readoutsEl.appendChild(card);
    });
  }

  function drawMiniChart(canvas, key, yMin, yMax, refVal, extraOpts) {
    const ctx = canvas.getContext("2d");
    const W = canvas.width;
    const H = canvas.height;
    const padL = 38, padR = 16, padT = 8, padB = 18;
    const pw = W - padL - padR;
    const ph = H - padT - padB;

    ctx.clearRect(0, 0, W, H);
    ctx.fillStyle = "#ffffff";
    ctx.fillRect(0, 0, W, H);

    const xOf = (t) => padL + (t / 20.0) * pw;
    const yOf = (v) => padT + (1 - (v - yMin) / (yMax - yMin)) * ph;

    // Shaded event window
    const ev = currentScenario.event;
    if (ev && ev.type !== "mu_const") {
      ctx.fillStyle = ev.type === "impulse" ? "rgba(234, 88, 12, 0.14)" : "rgba(14, 165, 233, 0.14)";
      const x0 = xOf(ev.t0);
      const x1 = Math.max(x0 + 3, xOf(ev.t1));
      ctx.fillRect(x0, padT, x1 - x0, ph);
    }

    // Green +-0.5m band for e_r
    if (extraOpts && extraOpts.band) {
      const [bLo, bHi] = extraOpts.band;
      ctx.fillStyle = "rgba(16, 185, 129, 0.14)";
      ctx.fillRect(padL, yOf(bHi), pw, yOf(bLo) - yOf(bHi));
    }

    // Horizontal grid + y labels
    ctx.strokeStyle = "#e2e8f0";
    ctx.lineWidth = 1;
    ctx.fillStyle = "#64748b";
    ctx.font = "10px ui-monospace, monospace";
    const ticks = extraOpts.ticks;
    ticks.forEach((tv) => {
      const y = yOf(tv);
      ctx.beginPath(); ctx.moveTo(padL, y); ctx.lineTo(W - padR, y); ctx.stroke();
      ctx.fillText(String(tv), 4, y + 3);
    });

    // Actuator limits
    if (extraOpts && extraOpts.limits) {
      ctx.save();
      ctx.strokeStyle = "#ea580c";
      ctx.setLineDash([3, 3]);
      extraOpts.limits.forEach((lv) => {
        const y = yOf(lv);
        ctx.beginPath(); ctx.moveTo(padL, y); ctx.lineTo(W - padR, y); ctx.stroke();
      });
      ctx.restore();
    }

    // Reference dashed line
    if (refVal !== null && refVal !== undefined) {
      ctx.save();
      ctx.strokeStyle = "#475569";
      ctx.setLineDash([4, 4]);
      const y = yOf(refVal);
      ctx.beginPath(); ctx.moveTo(padL, y); ctx.lineTo(W - padR, y); ctx.stroke();
      ctx.restore();
    }

    // Plot active controller series
    const activeCids = CTRL_ORDER.filter((c) => visibleCtrls.has(c) && currentScenario.tracks[c]);
    activeCids.forEach((cid) => {
      const tr = currentScenario.tracks[cid];
      const meta = DATA.controllers[cid];
      const arr = tr[key];
      ctx.save();
      ctx.strokeStyle = meta.color;
      ctx.lineWidth = 1.8;
      if (meta.dash.length) ctx.setLineDash(meta.dash);
      ctx.beginPath();
      for (let i = 0; i < tr.t.length; i++) {
        const x = xOf(tr.t[i]);
        const vClamped = Math.max(yMin, Math.min(yMax, arr[i]));
        const y = yOf(vClamped);
        if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
      }
      ctx.stroke();
      ctx.restore();
    });

    // Time cursor
    const cx = xOf(simTime);
    ctx.save();
    ctx.strokeStyle = "#ef4444";
    ctx.lineWidth = 1.6;
    ctx.beginPath(); ctx.moveTo(cx, padT); ctx.lineTo(cx, H - padB); ctx.stroke();
    ctx.restore();

    // X axis labels
    ctx.fillStyle = "#64748b";
    ctx.font = "10px ui-monospace, monospace";
    [0, 5, 10, 15, 20].forEach((tTick) => {
      ctx.fillText(`${tTick}s`, xOf(tTick) - 7, H - 4);
    });
  }

  function renderTelemetryCharts() {
    drawMiniChart(chartEls.V, "V", 9, 19, currentScenario.V_star, {ticks:[10,12,14,16,18]});
    drawMiniChart(chartEls.r, "r", -0.4, 1.4, currentScenario.V_star / currentScenario.R_star, {ticks:[-0.3,0,0.3,0.6,0.9,1.2]});
    drawMiniChart(chartEls.beta, "beta", -42, 6, currentScenario.beta_star, {
      ticks: [-40, -25, -12, 0],
    });
    drawMiniChart(chartEls.er, "er", -4.5, 6.2, 0.0, {
      ticks: [-4, -2, 0, 2, 4, 6],
      band: [-0.5, 0.5],
    });
    drawMiniChart(chartEls.delta, "delta", -38, 38, currentScenario.delta_star, {
      ticks: [-35, -15, 0, 15, 35],
      limits: [-35, 35],
    });
    drawMiniChart(chartEls.fx, "fx", -0.3, 9.0, currentScenario.fx_star, {
      ticks: [0, 2.5, 5, 8.5],
      limits: [0, 8.5],
    });
  }

  function renderAll() {
    timeDisplay.textContent = `t = ${simTime.toFixed(2)} s`;
    timeSlider.value = simTime.toFixed(2);
    drawSkidpad();
    renderReadouts();
    renderTelemetryCharts();
  }

  // Click-to-scrub on telemetry charts
  Object.values(chartEls).forEach((cv) => {
    cv.addEventListener("click", (e) => {
      const rect = cv.getBoundingClientRect();
      const padL = 38 * (rect.width / cv.width);
      const padR = 16 * (rect.width / cv.width);
      const frac = Math.max(0, Math.min(1, (e.clientX - rect.left - padL) / (rect.width - padL - padR)));
      if (playing) btnPlay.click();
      simTime = frac * 20.0;
      renderAll();
    });
  });

  // =========================================================================
  // Playback Loop & Event Listeners
  // =========================================================================
  function tick(ts) {
    if (lastFrameTs !== null && playing) {
      const dtReal = Math.min(0.1, (ts - lastFrameTs) / 1000.0);
      simTime += dtReal * speed;
      if (simTime >= 20.0) simTime = 0.0;
      renderAll();
    }
    lastFrameTs = ts;
    requestAnimationFrame(tick);
  }

  btnPlay.addEventListener("click", () => {
    playing = !playing;
    updatePlayLabel();
  });

  btnReset.addEventListener("click", () => {
    simTime = 0.0;
    renderAll();
  });

  timeSlider.addEventListener("input", () => {
    if (playing) btnPlay.click();
    simTime = parseFloat(timeSlider.value);
    renderAll();
  });

  document.querySelectorAll(".speed-btn").forEach((b) => {
    b.addEventListener("click", () => {
      speed = parseFloat(b.dataset.speed);
      document.querySelectorAll(".speed-btn").forEach((x) => x.classList.remove("active"));
      b.classList.add("active");
    });
  });

  btnCamOver.addEventListener("click", () => {
    cameraMode = "overview";
    btnCamOver.classList.add("active");
    btnCamZoom.classList.remove("active");
    renderAll();
  });
  btnCamZoom.addEventListener("click", () => {
    cameraMode = "zoom";
    btnCamZoom.classList.add("active");
    btnCamOver.classList.remove("active");
    renderAll();
  });

  window.addEventListener("keydown", (e) => {
    if (e.target.tagName === "INPUT" || e.target.tagName === "BUTTON") return;
    if (e.code === "Space") {
      e.preventDefault();
      btnPlay.click();
    }
  });

  function updatePlayLabel() {
    btnPlay.textContent = playing ? (zh ? "⏸ 暫停" : "⏸ Pause") : (zh ? "▶ 播放" : "▶ Play");
  }

  function applyLanguage() {
    document.documentElement.lang = zh ? "zh-Hant" : "en";
    document.title = zh ? "定圓甩尾控制比較｜互動回放" : "Drift Control Benchmark | Interactive Replay";
    language.lang = zh ? "en" : "zh-Hant";
    language.textContent = zh ? "English" : "繁體中文";
    labels.forEach(update => update());
    updatePlayLabel();
    buildScenarioTabs();
  }

  language.addEventListener("click", () => {
    zh = !zh;
    applyLanguage();
    updateScenarioLabels();
    renderAll();
  });
  applyLanguage();
  window.addEventListener("hashchange", () => selectScenario(location.hash.slice(1)));
  selectScenario(DATA.scenarios.find(s => s.id === location.hash.slice(1))?.id || "exp5b_b2");
  requestAnimationFrame(tick);
})();
