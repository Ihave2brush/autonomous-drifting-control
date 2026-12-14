(function () {
  "use strict";

  const DATA = window.DRIFT_SHOWCASE_DATA;
  if (!DATA) {
    console.error("Missing window.DRIFT_SHOWCASE_DATA");
    return;
  }

  const CTRL_ORDER = ["LQR-3D", "LQR-5D", "Linear-MPC", "NMPC", "RL-DR-Hist"];
  const ROA_CTRLS = ["LQR-5D", "Linear-MPC", "NMPC", "RL-DR-Hist"];
  const DB_GRID = [-30, -25, -20, -15, -10, -5, 0, 5, 10, 15, 20, 25, 30];
  const DR_GRID = [-1.2, -1.0, -0.8, -0.6, -0.4, -0.2, 0.0, 0.2, 0.4, 0.6, 0.8, 1.0, 1.2];

  // Playback state
  let currentScenario = DATA.scenarios[0];
  let visibleCtrls = new Set(CTRL_ORDER);
  let simTime = 0.0;
  let playing = true;
  let speed = 1.0;
  let cameraMode = "overview"; // "overview" | "zoom"
  let lastFrameTs = null;

  // RoA explorer state
  let roaSelected = { db: 0, dr: 0 };
  let roaLocked = false;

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
        fx: tr.fx[0], V: tr.V[0], r: tr.r[0], mu: tr.mu[0],
        ended: false, idx: 0,
      };
    }
    const tEnd = ts[n - 1];
    if (tQuery >= tEnd) {
      return {
        t: tEnd, X: tr.X[n - 1], Y: tr.Y[n - 1], psi: tr.psi[n - 1],
        beta: tr.beta[n - 1], er: tr.er[n - 1], delta: tr.delta[n - 1],
        fx: tr.fx[n - 1], V: tr.V[n - 1], r: tr.r[n - 1], mu: tr.mu[n - 1],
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
      mu: tr.mu[lo],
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
      b.textContent = sc.tag;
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
    scTitleEl.textContent = found.title;
    scSubEl.textContent = found.subtitle;
    if (found.event) {
      eventBadgeEl.textContent = found.event.label;
      eventBadgeEl.classList.remove("hidden");
    } else {
      eventBadgeEl.classList.add("hidden");
    }
    Array.from(scTabsEl.children).forEach((el, idx) => {
      el.classList.toggle("active", DATA.scenarios[idx].id === scId);
    });
    buildControllerToggles();
    renderAll();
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
      const pref = ["NMPC", "RL-DR-Hist", "Linear-MPC", "LQR-5D", "LQR-3D"];
      let focusCid = pref.find((c) => visibleCtrls.has(c) && currentScenario.tracks[c]);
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

      // Trail over last 8 seconds (or full run for LQR-3D to show drifted circle clearly)
      const trailDur = cid === "LQR-3D" ? 20.0 : 8.5;
      const tMin = Math.max(0, s.t - trailDur);
      ctx.save();
      ctx.strokeStyle = meta.color;
      ctx.lineWidth = cid === "LQR-3D" ? 2.0 : 2.5;
      ctx.globalAlpha = cid === "LQR-3D" ? 0.65 : 0.85;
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
      const text = ev.label;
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
  // Live Readout Cards & Synchronized 4-Channel Telemetry Charts
  // =========================================================================
  function renderReadouts() {
    const activeCids = CTRL_ORDER.filter((c) => visibleCtrls.has(c) && currentScenario.tracks[c]);
    readoutsEl.innerHTML = "";
    activeCids.forEach((cid) => {
      const tr = currentScenario.tracks[cid];
      const meta = DATA.controllers[cid];
      const s = sampleTrack(tr, simTime);
      if (!s) return;

      let statusHtml = "";
      if (s.ended) {
        statusHtml = `<span class="badge-fail">EXIT t=${tr.meta.termination_time_s}s</span>`;
      } else if (tr.meta.recovered && tr.meta.T_rec_s !== null) {
        statusHtml = `<span class="badge-ok">T_rec ${tr.meta.T_rec_s.toFixed(2)}s</span>`;
      } else if (tr.meta.recovered) {
        statusHtml = `<span class="badge-ok">Recovered</span>`;
      } else if (tr.meta.survived) {
        statusHtml = `<span class="badge-warn">Unsettled</span>`;
      } else {
        statusHtml = `<span class="badge-fail">${tr.meta.termination_reason}</span>`;
      }

      const card = document.createElement("div");
      card.className = "readout-card";
      card.style.borderLeftColor = meta.color;
      card.innerHTML = `
        <div class="readout-top">
          <span>${meta.short}</span>
          ${statusHtml}
        </div>
        <div class="readout-vals">
          <div><span>β [°]</span>${s.beta.toFixed(1)}</div>
          <div><span>e_r [m]</span>${s.er >= 0 ? "+" : ""}${s.er.toFixed(2)}</div>
          <div><span>δ [°]</span>${s.delta.toFixed(1)}</div>
          <div><span>F_x [kN]</span>${s.fx.toFixed(2)}</div>
        </div>
      `;
      readoutsEl.appendChild(card);
    });
  }

  function drawMiniChart(canvas, key, yMin, yMax, refVal, extraOpts) {
    const ctx = canvas.getContext("2d");
    const W = canvas.width;
    const H = canvas.height;
    const padL = 38, padR = 10, padT = 8, padB = 18;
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
      const padR = 10 * (rect.width / cv.width);
      const frac = Math.max(0, Math.min(1, (e.clientX - rect.left - padL) / (rect.width - padL - padR)));
      simTime = frac * 20.0;
      renderAll();
    });
  });

  // =========================================================================
  // Interactive 2D RoA Explorer
  // =========================================================================
  function trecColor(trec) {
    // Parula-like ramp 0s -> 12s
    const u = Math.max(0, Math.min(1, trec / 12.0));
    const stops = [
      [59, 42, 157],
      [43, 108, 176],
      [22, 163, 154],
      [116, 196, 118],
      [246, 224, 94],
    ];
    const scaled = u * (stops.length - 1);
    const i = Math.min(stops.length - 2, Math.floor(scaled));
    const f = scaled - i;
    const r = Math.round(stops[i][0] + f * (stops[i + 1][0] - stops[i][0]));
    const g = Math.round(stops[i][1] + f * (stops[i + 1][1] - stops[i][1]));
    const b = Math.round(stops[i][2] + f * (stops[i + 1][2] - stops[i][2]));
    return `rgb(${r},${g},${b})`;
  }

  const roaCanvases = Array.from(document.querySelectorAll(".roa-canvas"));

  function drawAllRoA() {
    const padL = 42, padR = 10, padT = 8, padB = 30;
    roaCanvases.forEach((cv) => {
      const cid = cv.dataset.ctrl;
      const cells = DATA.roa[cid];
      const ctx = cv.getContext("2d");
      const W = cv.width, H = cv.height;
      const pw = W - padL - padR;
      const ph = H - padT - padB;
      const cw = pw / 13;
      const ch = ph / 13;

      ctx.clearRect(0, 0, W, H);
      ctx.fillStyle = "#ffffff";
      ctx.fillRect(0, 0, W, H);

      cells.forEach((c) => {
        const ix = DB_GRID.indexOf(c.db);
        const iy = DR_GRID.findIndex((v) => Math.abs(v - c.dr) < 1e-6);
        if (ix < 0 || iy < 0) return;
        const x = padL + ix * cw;
        const y = padT + (12 - iy) * ch;
        ctx.fillStyle = c.rec && c.trec !== null ? trecColor(c.trec) : "#e2e8f0";
        ctx.fillRect(x, y, cw + 0.5, ch + 0.5);
      });

      // Subtle grid lines
      ctx.strokeStyle = "rgba(15, 23, 42, 0.08)";
      ctx.lineWidth = 0.7;
      for (let i = 0; i <= 13; i++) {
        ctx.beginPath(); ctx.moveTo(padL + i * cw, padT); ctx.lineTo(padL + i * cw, padT + ph); ctx.stroke();
        ctx.beginPath(); ctx.moveTo(padL, padT + i * ch); ctx.lineTo(padL + pw, padT + i * ch); ctx.stroke();
      }

      // Origin crosshair (0, 0)
      const ox = padL + 6.5 * cw;
      const oy = padT + 6.5 * ch;
      ctx.strokeStyle = "#0f172a";
      ctx.lineWidth = 1.6;
      ctx.beginPath(); ctx.moveTo(ox - 5, oy); ctx.lineTo(ox + 5, oy); ctx.moveTo(ox, oy - 5); ctx.lineTo(ox, oy + 5); ctx.stroke();

      // Highlight selected cell
      const sx = DB_GRID.indexOf(roaSelected.db);
      const sy = DR_GRID.findIndex((v) => Math.abs(v - roaSelected.dr) < 1e-6);
      if (sx >= 0 && sy >= 0) {
        ctx.strokeStyle = "#ef4444";
        ctx.lineWidth = 2.4;
        ctx.strokeRect(padL + sx * cw + 1, padT + (12 - sy) * ch + 1, cw - 2, ch - 2);
      }

      // Axes labels
      ctx.fillStyle = "#475569";
      ctx.font = "10px ui-monospace, monospace";
      [-30, -15, 0, 15, 30].forEach((v) => {
        const ix = DB_GRID.indexOf(v);
        ctx.fillText(String(v), padL + (ix + 0.5) * cw - 8, H - 14);
      });
      ctx.fillText("Δβ₀ [deg]", padL + pw / 2 - 26, H - 2);
      [-1.2, -0.6, 0, 0.6, 1.2].forEach((v) => {
        const iy = DR_GRID.findIndex((g) => Math.abs(g - v) < 1e-6);
        ctx.fillText(v.toFixed(1), 6, padT + (12 - iy + 0.65) * ch);
      });
    });

    renderRoAInspector();
  }

  function renderRoAInspector() {
    const banner = document.getElementById("roa-coord-banner");
    const cards = document.getElementById("roa-detail-cards");
    const lockTag = roaLocked ? " 🔒" : "";
    banner.textContent = `Δβ₀ = ${roaSelected.db >= 0 ? "+" : ""}${roaSelected.db}° , Δr₀ = ${roaSelected.dr >= 0 ? "+" : ""}${roaSelected.dr.toFixed(1)} rad/s${lockTag}`;
    cards.innerHTML = "";

    const reasonLabel = {
      none: "未整定 (20 s 存活)",
      beta_exceeded: "打轉失控 (|β| > 70°)",
      e_r_exceeded: "偏離出界 (|e_r| > 6 m)",
      vx_too_low: "失速停滯 (v_x < 2 m/s)",
    };

    ROA_CTRLS.forEach((cid) => {
      const meta = DATA.controllers[cid];
      const cell = DATA.roa[cid].find(
        (c) => c.db === roaSelected.db && Math.abs(c.dr - roaSelected.dr) < 1e-6
      );
      if (!cell) return;
      const badge = cell.rec
        ? `<span class="badge-ok">恢復 T_rec = ${cell.trec.toFixed(2)} s</span>`
        : cell.comp
        ? `<span class="badge-warn">${reasonLabel[cell.reason] || cell.reason}</span>`
        : `<span class="badge-fail">${reasonLabel[cell.reason] || cell.reason}</span>`;

      const el = document.createElement("div");
      el.className = "roa-detail-item";
      el.style.borderLeftColor = meta.color;
      el.innerHTML = `
        <div class="roa-detail-head"><span>${meta.label}</span>${badge}</div>
        <div class="roa-detail-metrics">Max |e_β| = ${cell.max_eb.toFixed(1)}° · Max |e_r| = ${cell.max_er.toFixed(2)} m</div>
      `;
      cards.appendChild(el);
    });
  }

  function cellFromPointer(cv, e) {
    const rect = cv.getBoundingClientRect();
    const sx = cv.width / rect.width;
    const sy = cv.height / rect.height;
    const mx = (e.clientX - rect.left) * sx;
    const my = (e.clientY - rect.top) * sy;
    const padL = 42, padR = 10, padT = 8, padB = 30;
    const pw = cv.width - padL - padR;
    const ph = cv.height - padT - padB;
    const ix = Math.floor(((mx - padL) / pw) * 13);
    const iyTop = Math.floor(((my - padT) / ph) * 13);
    if (ix < 0 || ix > 12 || iyTop < 0 || iyTop > 12) return null;
    return { db: DB_GRID[ix], dr: DR_GRID[12 - iyTop] };
  }

  roaCanvases.forEach((cv) => {
    cv.addEventListener("mousemove", (e) => {
      if (roaLocked) return;
      const pt = cellFromPointer(cv, e);
      if (pt && (pt.db !== roaSelected.db || pt.dr !== roaSelected.dr)) {
        roaSelected = pt;
        drawAllRoA();
      }
    });
    cv.addEventListener("click", (e) => {
      const pt = cellFromPointer(cv, e);
      if (!pt) return;
      if (roaLocked && pt.db === roaSelected.db && pt.dr === roaSelected.dr) {
        roaLocked = false;
      } else {
        roaSelected = pt;
        roaLocked = true;
      }
      drawAllRoA();
    });
  });

  // =========================================================================
  // Interactive Exp 10 Explorer (320 Conditions across 2,480 Runs)
  // =========================================================================
  const exp10Canvases = Array.from(document.querySelectorAll(".exp10-canvas"));
  const exp10CaseTabsEl = document.getElementById("exp10-case-tabs");
  const exp10CaseDescEl = document.getElementById("exp10-case-desc");
  const exp10BannerEl = document.getElementById("exp10-coord-banner");
  const exp10CardsEl = document.getElementById("exp10-detail-cards");
  const exp10PairEl = document.getElementById("exp10-pair-box");

  let exp10State = DATA.exp10
    ? {
        caseId: DATA.exp10.cases[0].id,
        noiseIdx: 1, // default 1x
        modeIdx: 4, // default 40 ms compensated
        locked: false,
      }
    : null;

  function findExp10Cell(ctrl, caseId, n, d, c) {
    if (!DATA.exp10) return null;
    return DATA.exp10.cells.find(
      (x) => x.ctrl === ctrl && x.case === caseId && x.n === n && x.d === d && x.c === c
    );
  }

  function buildExp10Tabs() {
    if (!DATA.exp10 || !exp10CaseTabsEl) return;
    exp10CaseTabsEl.innerHTML = "";
    DATA.exp10.cases.forEach((cs) => {
      const b = document.createElement("button");
      b.className = "sc-tab" + (cs.id === exp10State.caseId ? " active" : "");
      b.textContent = cs.tag;
      b.addEventListener("click", () => {
        exp10State.caseId = cs.id;
        Array.from(exp10CaseTabsEl.children).forEach((el, idx) => {
          el.classList.toggle("active", DATA.exp10.cases[idx].id === cs.id);
        });
        renderExp10All();
      });
      exp10CaseTabsEl.appendChild(b);
    });
  }

  function renderExp10All() {
    if (!DATA.exp10 || !exp10State) return;
    const cs = DATA.exp10.cases.find((x) => x.id === exp10State.caseId);
    if (exp10CaseDescEl && cs) exp10CaseDescEl.textContent = cs.desc;

    const padL = 72, padR = 10, padT = 8, padB = 28;
    const noises = DATA.exp10.noise_mults;
    const modes = DATA.exp10.delay_modes;

    exp10Canvases.forEach((cv) => {
      const cid = cv.dataset.ctrl;
      const ctx = cv.getContext("2d");
      const W = cv.width, H = cv.height;
      const pw = W - padL - padR;
      const ph = H - padT - padB;
      const cw = pw / noises.length;
      const ch = ph / modes.length;

      ctx.clearRect(0, 0, W, H);
      ctx.fillStyle = "#ffffff";
      ctx.fillRect(0, 0, W, H);

      let caseRecSum = 0;
      let caseRunsSum = 0;

      modes.forEach((md, iy) => {
        noises.forEach((nm, ix) => {
          const cell = findExp10Cell(cid, exp10State.caseId, nm, md.d, md.c);
          if (!cell) return;
          caseRecSum += cell.rec;
          caseRunsSum += cell.runs;
          const frac = cell.runs > 0 ? cell.rec / cell.runs : 0;
          const x = padL + ix * cw;
          const y = padT + iy * ch;

          ctx.fillStyle = trecColor(frac * 12.0);
          ctx.fillRect(x, y, cw + 0.4, ch + 0.4);

          ctx.fillStyle = frac >= 0.6 ? "#0f172a" : "#f8fafc";
          ctx.font = "700 13px ui-monospace, monospace";
          ctx.textAlign = "center";
          ctx.textBaseline = "middle";
          ctx.fillText(`${cell.rec}/${cell.runs}`, x + cw / 2, y + ch / 2);
        });
      });

      const sumEl = document.getElementById(`exp10-sum-${cid}`);
      if (sumEl) sumEl.textContent = `${caseRecSum} / ${caseRunsSum} 恢復`;

      // Subtle grid lines
      ctx.strokeStyle = "rgba(15, 23, 42, 0.14)";
      ctx.lineWidth = 0.8;
      for (let i = 0; i <= noises.length; i++) {
        ctx.beginPath(); ctx.moveTo(padL + i * cw, padT); ctx.lineTo(padL + i * cw, padT + ph); ctx.stroke();
      }
      for (let j = 0; j <= modes.length; j++) {
        ctx.beginPath(); ctx.moveTo(padL, padT + j * ch); ctx.lineTo(padL + pw, padT + j * ch); ctx.stroke();
      }

      // Highlight selected cell
      ctx.strokeStyle = "#ef4444";
      ctx.lineWidth = 2.6;
      ctx.strokeRect(
        padL + exp10State.noiseIdx * cw + 1.2,
        padT + exp10State.modeIdx * ch + 1.2,
        cw - 2.4,
        ch - 2.4
      );

      // Axis labels
      ctx.fillStyle = "#334155";
      ctx.font = "600 11px -apple-system, BlinkMacSystemFont, sans-serif";
      ctx.textAlign = "right";
      ctx.textBaseline = "middle";
      modes.forEach((md, iy) => {
        ctx.fillText(md.label, padL - 7, padT + (iy + 0.5) * ch);
      });
      ctx.textAlign = "center";
      noises.forEach((nm, ix) => {
        ctx.fillText(`${nm}×`, padL + (ix + 0.5) * cw, H - 12);
      });
    });

    renderExp10Inspector();
  }

  function renderExp10Inspector() {
    if (!DATA.exp10 || !exp10State) return;
    const cs = DATA.exp10.cases.find((x) => x.id === exp10State.caseId);
    const nm = DATA.exp10.noise_mults[exp10State.noiseIdx];
    const md = DATA.exp10.delay_modes[exp10State.modeIdx];
    const lockTag = exp10State.locked ? " 🔒" : "";
    exp10BannerEl.textContent = `${cs.tag} · ${md.label} · ${nm}× 雜訊${lockTag}`;
    exp10CardsEl.innerHTML = "";

    ROA_CTRLS.forEach((cid) => {
      const meta = DATA.controllers[cid];
      const cell = findExp10Cell(cid, exp10State.caseId, nm, md.d, md.c);
      if (!cell) return;
      let badge;
      if (cell.rec === cell.runs) {
        badge = `<span class="badge-ok">${cell.rec}/${cell.runs} 恢復</span>`;
      } else if (cell.rec > 0) {
        badge = `<span class="badge-warn">${cell.rec}/${cell.runs} 恢復 (${cell.surv} 存活)</span>`;
      } else if (cell.surv > 0) {
        badge = `<span class="badge-warn">0/${cell.runs} 恢復 (${cell.surv} 存活)</span>`;
      } else {
        badge = `<span class="badge-fail">0/${cell.runs} 存活</span>`;
      }

      const trecStr = cell.trec_med !== null ? `${cell.trec_med.toFixed(2)} s` : "—";
      const erStr = cell.er_mean !== null ? `${cell.er_mean.toFixed(3)} m` : "—";
      const drStr = cell.dr_rms !== null ? `${cell.dr_rms.toFixed(1)} °/s` : "—";

      const el = document.createElement("div");
      el.className = "roa-detail-item";
      el.style.borderLeftColor = meta.color;
      el.innerHTML = `
        <div class="roa-detail-head"><span>${meta.label}</span>${badge}</div>
        <div class="roa-detail-metrics">中位 T_rec=${trecStr} · 穩態 e_r=${erStr} · δ̇=${drStr}</div>
      `;
      exp10CardsEl.appendChild(el);
    });

    if (md.d === 0) {
      exp10PairEl.innerHTML = `<h4>0 ms 無延遲基準</h4><div class="muted small">切換至 20 ms 或 40 ms 格點，即可直接對照開啟名義模型補償前後的恢復數差異。</div>`;
    } else {
      const rowsHtml = ROA_CTRLS.map((cid) => {
        const cOff = findExp10Cell(cid, exp10State.caseId, nm, md.d, 0);
        const cOn = findExp10Cell(cid, exp10State.caseId, nm, md.d, 1);
        if (!cOff || !cOn) return "";
        const diff = cOn.rec - cOff.rec;
        const diffStr = diff > 0 ? `+${diff}` : String(diff);
        return `<div class="exp10-pair-row"><span>${DATA.controllers[cid].short}</span><span>關 ${cOff.rec}/${cOff.runs} → 開 ${cOn.rec}/${cOn.runs} (${diffStr})</span></div>`;
      }).join("");
      exp10PairEl.innerHTML = `<h4>${md.ms} ms 名義模型補償配對（${cs.tag} · ${nm}×）</h4>${rowsHtml}`;
    }
  }

  function exp10CellFromPointer(cv, e) {
    if (!DATA.exp10) return null;
    const rect = cv.getBoundingClientRect();
    const sx = cv.width / rect.width;
    const sy = cv.height / rect.height;
    const mx = (e.clientX - rect.left) * sx;
    const my = (e.clientY - rect.top) * sy;
    const padL = 72, padR = 10, padT = 8, padB = 28;
    const pw = cv.width - padL - padR;
    const ph = cv.height - padT - padB;
    const ix = Math.floor(((mx - padL) / pw) * DATA.exp10.noise_mults.length);
    const iy = Math.floor(((my - padT) / ph) * DATA.exp10.delay_modes.length);
    if (ix < 0 || ix >= DATA.exp10.noise_mults.length || iy < 0 || iy >= DATA.exp10.delay_modes.length) {
      return null;
    }
    return { noiseIdx: ix, modeIdx: iy };
  }

  exp10Canvases.forEach((cv) => {
    cv.addEventListener("mousemove", (e) => {
      if (!exp10State || exp10State.locked) return;
      const pt = exp10CellFromPointer(cv, e);
      if (pt && (pt.noiseIdx !== exp10State.noiseIdx || pt.modeIdx !== exp10State.modeIdx)) {
        exp10State.noiseIdx = pt.noiseIdx;
        exp10State.modeIdx = pt.modeIdx;
        renderExp10All();
      }
    });
    cv.addEventListener("click", (e) => {
      if (!exp10State) return;
      const pt = exp10CellFromPointer(cv, e);
      if (!pt) return;
      if (exp10State.locked && pt.noiseIdx === exp10State.noiseIdx && pt.modeIdx === exp10State.modeIdx) {
        exp10State.locked = false;
      } else {
        exp10State.noiseIdx = pt.noiseIdx;
        exp10State.modeIdx = pt.modeIdx;
        exp10State.locked = true;
      }
      renderExp10All();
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
    btnPlay.textContent = playing ? "⏸ 暫停" : "▶ 播放";
  });

  btnReset.addEventListener("click", () => {
    simTime = 0.0;
    renderAll();
  });

  timeSlider.addEventListener("input", () => {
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
    if (e.target.tagName === "INPUT" || e.target.tagName === "TEXTAREA") return;
    if (e.code === "Space") {
      e.preventDefault();
      btnPlay.click();
    }
  });

  // Table tabs
  document.querySelectorAll(".tab-btn").forEach((b) => {
    b.addEventListener("click", () => {
      document.querySelectorAll(".tab-btn").forEach((x) => x.classList.remove("active"));
      document.querySelectorAll(".table-pane").forEach((p) => p.classList.remove("active"));
      b.classList.add("active");
      document.getElementById(b.dataset.tab).classList.add("active");
    });
  });

  // Lightbox for IEEE figures
  const lightbox = document.getElementById("lightbox");
  const lbImg = document.getElementById("lightbox-img");
  const lbCap = document.getElementById("lightbox-cap");
  function openLightbox(src, cap) {
    lbImg.src = src;
    lbCap.textContent = cap || "";
    lightbox.classList.remove("hidden");
  }
  function closeLightbox() {
    lightbox.classList.add("hidden");
  }
  document.querySelectorAll(".zoom-btn").forEach((b) => {
    b.addEventListener("click", () => openLightbox(b.dataset.src, b.dataset.cap));
  });
  document.querySelectorAll(".fig-card img").forEach((img) => {
    img.addEventListener("click", () => openLightbox(img.src, img.dataset.caption));
  });
  document.getElementById("lightbox-close").addEventListener("click", closeLightbox);
  lightbox.querySelector(".lightbox-backdrop").addEventListener("click", closeLightbox);

  // Boot
  buildScenarioTabs();
  selectScenario(DATA.scenarios[0].id);
  drawAllRoA();
  buildExp10Tabs();
  renderExp10All();
  requestAnimationFrame(tick);
})();
