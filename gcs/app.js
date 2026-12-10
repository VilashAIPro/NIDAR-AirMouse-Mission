/**
 * NIDAR 2026-27 — MISSION 2 : AIRMOUSE
 * Interactive Ground Control Station (GCS) Controller
 * Keeps all telemetry, map, sensors, and camera feeds strictly gated on a live
 * drone connection (either Built-in Live Simulator or WebSocket telemetry stream).
 */

(() => {
  // =========================================================================
  // MISSION & TELEMETRY STATE
  // =========================================================================
  const state = {
    connected: false,
    linkMode: 'sim', // 'sim' | 'ws'
    wsUrl: 'ws://localhost:8765',
    wsSocket: null,
    phase: 'disconnected', // 'disconnected' | 'connecting' | 'preflight' | 'checking' | 'ready' | 'takeoff' | 'explore' | 'paused' | 'return' | 'landing' | 'landed' | 'emergency'
    phaseBeforeEmergency: 'preflight',
    preflightPassed: false,
    armed: false,
    flightProgress: 0,
    elapsedSeconds: 0,
    estTimeLeftSeconds: 15 * 60,
    clockSeconds: 10 * 3600 + 30 * 60,
    liveSimEnabled: true,
    autoLogsEnabled: true,
    selectedSurvivorId: null,
    batteryPct: 98,
    voltage: 25.1,
    altitude: 0,
    speed: 0,
    headingDeg: 90,
    rssi: -62,
    linkQuality: 96,
    exploredArea: 0,
    frontierCount: 0,
    exitFound: false,
    cpuUsage: 24,
    ramUsage: 41,
    storageUsage: 52,
    temperature: 36,
    powerDraw: 8.2,
    linkLatency: 22,
    liveDronePose: null,
  };

  const survivorTemplates = [
    { id: 1, name: 'Survivor 1', confidence: 93, grid: '(12, 8)', method: 'Thermal + RGB-D Fusion', foundAt: 0.18 },
    { id: 2, name: 'Survivor 2', confidence: 91, grid: '(18, 3)', method: 'Thermal IR Hotspot', foundAt: 0.34 },
    { id: 3, name: 'Survivor 3', confidence: 88, grid: '(24, 10)', method: 'Thermal + Pose Detection', foundAt: 0.50 },
    { id: 4, name: 'Survivor 4', confidence: 85, grid: '(31, 6)', method: 'Thermal IR Hotspot', foundAt: 0.73 },
    { id: 5, name: 'Survivor 5', confidence: 89, grid: '(11, 21)', method: 'Thermal + RGB-D Fusion', foundAt: 0.93 },
    { id: 6, name: 'Survivor 6', confidence: 86, grid: '(25, 19)', method: 'Thermal IR Hotspot', foundAt: 0.96 },
  ];

  let survivors = [];
  let roadmapSteps = [];
  let systemModules = [];
  let missionLogs = [];

  function initCollections() {
    const waitingLabel = state.connected ? 'SEARCHING' : 'WAITING';
    const modLabel = state.connected ? 'STANDBY' : 'OFFLINE';

    survivors = survivorTemplates.map((s) => ({
      ...s,
      found: false,
      displayConfidence: null,
      displayGrid: '--',
      status: waitingLabel,
    }));

    roadmapSteps = [
      { num: 1, label: 'Pre-Flight Check', status: 'PENDING', cls: 'pending' },
      { num: 2, label: 'Takeoff & Entry', status: 'PENDING', cls: 'pending' },
      { num: 3, label: 'Exploration & Mapping', status: 'PENDING', cls: 'pending' },
      { num: 4, label: 'Survivor Detection', status: 'PENDING', cls: 'pending' },
      { num: 5, label: 'Exit Search', status: 'PENDING', cls: 'pending' },
      { num: 6, label: 'Exit & Return', status: 'PENDING', cls: 'pending' },
      { num: 7, label: 'Landing', status: 'PENDING', cls: 'pending' },
    ];

    systemModules = [
      {
        name: 'FLIGHT CONTROLLER',
        status: modLabel,
        icon: `<svg width="14" height="14" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><rect x="6" y="6" width="12" height="12" rx="2"/><path d="M9 1v3M15 1v3M9 20v3M15 20v3M1 9h3M1 15h3M20 9h3M20 15h3"/></svg>`,
      },
      {
        name: 'MOTORS (4)',
        status: modLabel,
        icon: `<svg width="14" height="14" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><circle cx="12" cy="12" r="3"/><path d="M12 2v4M12 18v4M2 12h4M18 12h4M4.9 4.9l2.8 2.8M16.3 16.3l2.8 2.8"/></svg>`,
      },
      {
        name: 'SENSORS',
        status: modLabel,
        icon: `<svg width="14" height="14" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><path d="M2 12a10 10 0 0 1 20 0"/><path d="M6 12a6 6 0 0 1 12 0"/><circle cx="12" cy="12" r="1.5"/></svg>`,
      },
      {
        name: 'CAMERAS',
        status: modLabel,
        icon: `<svg width="14" height="14" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><rect x="2" y="6" width="14" height="12" rx="2"/><polygon points="22 8 16 12 22 16 22 8"/></svg>`,
      },
      {
        name: 'LIDAR',
        status: modLabel,
        icon: `<svg width="14" height="14" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><circle cx="12" cy="12" r="9"/><line x1="12" y1="3" x2="12" y2="7"/><line x1="12" y1="17" x2="12" y2="21"/><line x1="3" y1="12" x2="7" y2="12"/><line x1="17" y1="12" x2="21" y2="12"/></svg>`,
      },
      {
        name: 'COMPANION COMPUTER',
        status: modLabel,
        icon: `<svg width="14" height="14" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><rect x="3" y="4" width="18" height="12" rx="2"/><line x1="2" y1="20" x2="22" y2="20"/></svg>`,
      },
      {
        name: 'BATTERY',
        status: modLabel,
        icon: `<svg width="14" height="14" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><rect x="2" y="7" width="18" height="10" rx="2"/><line x1="22" y1="11" x2="22" y2="13"/><line x1="6" y1="12" x2="10" y2="12"/></svg>`,
      },
      {
        name: 'STORAGE',
        status: modLabel,
        icon: `<svg width="14" height="14" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><ellipse cx="12" cy="5" rx="9" ry="3"/><path d="M3 5v14c0 1.66 4 3 9 3s9-1.34 9-3V5"/><path d="M3 12c0 1.66 4 3 9 3s9-1.34 9-3"/></svg>`,
      },
    ];

    missionLogs = [
      { time: '10:30:00', msg: 'GCS Ready — Waiting for drone telemetry connection', cls: 'warn' },
    ];
  }

  initCollections();

  // =========================================================================
  // FORMAT HELPERS
  // =========================================================================
  const pad2 = (n) => String(Math.floor(n)).padStart(2, '0');

  function formatHMS(totalSec) {
    const s = Math.max(0, Math.floor(totalSec));
    const h = Math.floor(s / 3600);
    const m = Math.floor((s % 3600) / 60);
    const sec = s % 60;
    return `${pad2(h)}:${pad2(m)}:${pad2(sec)}`;
  }

  function formatClock12h(totalSec) {
    const s = ((totalSec % 86400) + 86400) % 86400;
    const h24 = Math.floor(s / 3600);
    const m = Math.floor((s % 3600) / 60);
    const sec = s % 60;
    const ampm = h24 >= 12 ? 'PM' : 'AM';
    const h12 = h24 % 12 || 12;
    return `${pad2(h12)}:${pad2(m)}:${pad2(sec)} ${ampm}`;
  }

  function cardinalDirection(deg) {
    const dirs = ['N', 'NE', 'E', 'SE', 'S', 'SW', 'W', 'NW'];
    return dirs[Math.round(((deg % 360) / 45)) % 8];
  }

  function updateSignalBars(containerId, activeCount) {
    const el = document.getElementById(containerId);
    if (!el) return;
    const spans = el.querySelectorAll('span');
    spans.forEach((span, idx) => {
      span.classList.toggle('dim', idx >= activeCount);
    });
  }

  // =========================================================================
  // RENDERERS FOR PANELS & GUIDED CONTROLS
  // =========================================================================
  function renderSurvivors() {
    const tbody = document.getElementById('survivorTableBody');
    tbody.innerHTML = '';

    survivors.forEach((s) => {
      const tr = document.createElement('tr');
      if (state.selectedSurvivorId === s.id) tr.classList.add('selected');

      const isFound = s.found;
      const statusLabel = !state.connected ? 'WAITING' : isFound ? 'CONFIRMED' : 'SEARCHING';
      tr.innerHTML = `
        <td>
          <div class="surv-id-cell">
            <span class="surv-num ${isFound ? 'found' : 'missing'}">${s.id}</span>
            <span>${s.name}</span>
          </div>
        </td>
        <td>${isFound ? `<span class="conf-pill">${s.displayConfidence}%</span>` : '<span style="color:var(--text-muted)">--</span>'}</td>
        <td class="mono" style="color:${isFound ? 'var(--text-primary)' : 'var(--text-muted)'}">${s.displayGrid}</td>
        <td><span class="status-pill ${isFound ? 'confirmed' : 'not-found'}">${statusLabel}</span></td>
      `;

      tr.addEventListener('click', () => {
        if (!s.found || !state.connected) return;
        state.selectedSurvivorId = state.selectedSurvivorId === s.id ? null : s.id;
        renderSurvivors();
        if (window.mainMap) window.mainMap.selectSurvivor(state.selectedSurvivorId);
        if (window.fullMap) window.fullMap.selectSurvivor(state.selectedSurvivorId);
      });

      tbody.appendChild(tr);
    });

    const foundCount = survivors.filter((s) => s.found).length;
    const statSurv = document.getElementById('statSurvivorsFound');
    statSurv.textContent = state.connected ? `${foundCount}/${survivors.length}` : `--/${survivors.length}`;
    statSurv.className = `map-stat-value mono ${foundCount > 0 ? 'amber' : ''}`;

    const fullContainer = document.getElementById('fullSurvivorsContent');
    if (fullContainer) {
      fullContainer.innerHTML = `
        <table class="survivor-table" style="font-size: 13px;">
          <thead>
            <tr>
              <th>SURVIVOR ID</th>
              <th>CONFIDENCE</th>
              <th>GRID COORDINATES</th>
              <th>DETECTION METHOD</th>
              <th>STATUS</th>
            </tr>
          </thead>
          <tbody>
            ${survivors
              .map((s) => {
                const isFound = s.found;
                const statusLabel = !state.connected ? 'WAITING' : isFound ? 'CONFIRMED' : 'SEARCHING';
                return `
                  <tr>
                    <td>
                      <div class="surv-id-cell">
                        <span class="surv-num ${isFound ? 'found' : 'missing'}">${s.id}</span>
                        <span>${s.name}</span>
                      </div>
                    </td>
                    <td>${isFound ? `<span class="conf-pill">${s.displayConfidence}%</span>` : '--'}</td>
                    <td class="mono">${s.displayGrid}</td>
                    <td style="color: var(--text-secondary)">${!state.connected ? 'Waiting for drone connection' : isFound ? s.method : 'Awaiting area scan'}</td>
                    <td><span class="status-pill ${isFound ? 'confirmed' : 'not-found'}">${statusLabel}</span></td>
                  </tr>`;
              })
              .join('')}
          </tbody>
        </table>
      `;
    }
  }

  function renderRoadmap() {
    const container = document.getElementById('roadmapList');
    container.innerHTML = roadmapSteps
      .map(
        (step) => `
        <div class="roadmap-item">
          <div class="roadmap-step ${step.cls}">
            <span class="step-num ${step.cls}">${step.num}</span>
            <span>${step.label}</span>
          </div>
          <span class="step-status ${step.cls}">${step.status}</span>
        </div>`
      )
      .join('');
  }

  function setStepState(num, status, cls) {
    const step = roadmapSteps.find((s) => s.num === num);
    if (step) {
      step.status = status;
      step.cls = cls;
    }
  }

  function renderSystemStatus() {
    const grid = document.getElementById('sysStatusGrid');
    const fullGrid = document.getElementById('fullSystemContent');

    const html = systemModules
      .map((m) => {
        const displayStatus = !state.connected
          ? 'OFFLINE'
          : state.phase === 'emergency' && m.name === 'MOTORS (4)'
          ? 'HALTED'
          : m.status;
        let statusCls = 'standby';
        if (displayStatus === 'OK') statusCls = '';
        else if (displayStatus === 'CHECKING...') statusCls = 'checking';
        else if (displayStatus === 'HALTED' || displayStatus === 'OFFLINE') statusCls = 'err';

        return `
          <div class="sys-tile">
            <div class="sys-icon">${m.icon}</div>
            <div class="sys-info">
              <span class="sys-name">${m.name}</span>
              <span class="sys-state ${statusCls}">${displayStatus}</span>
            </div>
          </div>`;
      })
      .join('');

    grid.innerHTML = html;
    if (fullGrid) {
      fullGrid.innerHTML = `<div class="sys-status-grid" style="grid-template-columns: repeat(4, 1fr); gap: 12px;">${html}</div>`;
    }
  }

  function renderTelemetry() {
    const live = state.connected;
    const metrics = [
      {
        label: 'CPU USAGE',
        pct: live ? state.cpuUsage : 0,
        val: live ? `${Math.round(state.cpuUsage)}%` : '--',
        icon: `<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><rect x="4" y="4" width="16" height="16" rx="2"/><rect x="9" y="9" width="6" height="6"/><path d="M9 1v3M15 1v3M9 20v3M15 20v3M1 9h3M1 15h3M20 9h3M20 15h3"/></svg>`,
      },
      {
        label: 'RAM USAGE',
        pct: live ? state.ramUsage : 0,
        val: live ? `${Math.round(state.ramUsage)}%` : '--',
        icon: `<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><rect x="2" y="6" width="20" height="12" rx="2"/><line x1="6" y1="10" x2="6" y2="14"/><line x1="10" y1="10" x2="10" y2="14"/><line x1="14" y1="10" x2="14" y2="14"/><line x1="18" y1="10" x2="18" y2="14"/></svg>`,
      },
      {
        label: 'STORAGE',
        pct: live ? state.storageUsage : 0,
        val: live ? `${Math.round(state.storageUsage)}%` : '--',
        icon: `<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><rect x="3" y="4" width="18" height="16" rx="2"/><line x1="7" y1="9" x2="17" y2="9"/><line x1="7" y1="13" x2="13" y2="13"/></svg>`,
      },
      {
        label: 'TEMPERATURE',
        pct: live ? Math.min(100, (state.temperature / 85) * 100) : 0,
        val: live ? `${Math.round(state.temperature)}°C` : '--',
        icon: `<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><path d="M14 14.76V3.5a2.5 2.5 0 0 0-5 0v11.26a4.5 4.5 0 1 0 5 0z"/></svg>`,
      },
      {
        label: 'POWER DRAW',
        pct: live ? Math.min(100, (state.powerDraw / 60) * 100) : 0,
        val: live ? `${state.powerDraw.toFixed(1)} W` : '--',
        icon: `<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><polygon points="13 2 3 14 12 14 11 22 21 10 12 10 13 2"/></svg>`,
      },
      {
        label: 'LINK LATENCY',
        pct: live ? Math.min(100, (state.linkLatency / 100) * 100) : 0,
        val: live ? `${Math.round(state.linkLatency)} ms` : '--',
        icon: `<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><path d="M5 12.55a11 11 0 0 1 14.08 0"/><path d="M8.53 16.11a6 6 0 0 1 6.95 0"/><circle cx="12" cy="20" r="1"/></svg>`,
      },
    ];

    const list = document.getElementById('telemetryList');
    list.innerHTML = metrics
      .map(
        (m) => `
        <div class="telem-row">
          <div class="telem-label">${m.icon}<span>${m.label}</span></div>
          <div class="telem-bar-track"><div class="telem-bar-fill" style="width:${m.pct.toFixed(1)}%"></div></div>
          <div class="telem-val">${m.val}</div>
        </div>`
      )
      .join('');

    const fullTel = document.getElementById('fullTelemetryContent');
    if (fullTel) {
      fullTel.innerHTML = `
        <div class="kv-grid" style="margin-bottom: 18px;">
          ${metrics
            .map(
              (m) => `
              <div class="kv-box">
                <div class="kv-k">${m.label}</div>
                <div class="kv-v">${m.val}</div>
                <div class="telem-bar-track" style="margin-top:8px;"><div class="telem-bar-fill" style="width:${m.pct.toFixed(1)}%"></div></div>
              </div>`
            )
            .join('')}
        </div>
      `;
    }
  }

  function renderLogs() {
    const formatEntries = (list) =>
      list
        .map(
          (entry) => `
        <div class="log-entry">
          <span class="log-time">${entry.time}</span>
          <span class="log-msg ${entry.cls}">${entry.msg}</span>
        </div>`
        )
        .join('');

    document.getElementById('logsBody').innerHTML = formatEntries(missionLogs.slice(-10));
    const fullLogs = document.getElementById('fullLogsBody');
    if (fullLogs) {
      fullLogs.innerHTML = formatEntries(missionLogs.slice(-30));
    }
  }

  function appendLog(msg, cls = '') {
    const t = formatClock12h(state.clockSeconds).replace(/\s(AM|PM)$/, '');
    missionLogs.push({ time: t, msg, cls });
    if (missionLogs.length > 100) missionLogs.shift();
    renderLogs();
  }

  // =========================================================================
  // MISSION CONTROL BAR, CONNECTION STATUS & UI SYNC
  // =========================================================================
  function updateMissionUI() {
    const badge = document.getElementById('missionBadge');
    const topSys = document.getElementById('topSystemState');
    const topRssi = document.getElementById('topRssi');
    const topLink = document.getElementById('topLinkQuality');
    const gcsDot = document.getElementById('gcsDot');
    const gcsText = document.getElementById('gcsStatusText');
    const armedBadge = document.getElementById('armedBadge');
    const armedText = document.getElementById('armedBadgeText');
    const droneVisual = document.getElementById('droneVisual');
    const modeSelect = document.getElementById('droneModeSelect');
    const btnPrimary = document.getElementById('btnMissionPrimary');
    const btnPrimaryText = document.getElementById('btnMissionPrimaryText');
    const btnReturnExit = document.getElementById('btnReturnExit');
    const btnDisconnect = document.getElementById('btnDisconnectLink');
    const btnLand = document.getElementById('btnLandDrone');
    const guideMsg = document.getElementById('missionGuideMsg');
    const mapBanner = document.getElementById('mapStandbyBanner');
    const mapBannerText = document.getElementById('mapStandbyText');
    const mapStatusEl = document.getElementById('statMapStatus');
    const exitEl = document.getElementById('statExitFound');
    const camBody = document.getElementById('cameraBody');
    const camView = document.getElementById('view-cameras');

    // Footer & Camera offline states
    gcsDot.classList.toggle('offline', !state.connected);
    gcsText.classList.toggle('offline', !state.connected);
    gcsText.textContent = state.connected
      ? state.linkMode === 'ws'
        ? 'CONNECTED (LIVE WS)'
        : 'CONNECTED (LIVE)'
      : 'DISCONNECTED';

    if (camBody) camBody.classList.toggle('cameras-offline', !state.connected);
    if (camView) camView.classList.toggle('cameras-offline', !state.connected);

    // Armed & Visual Rotor State
    droneVisual.classList.toggle('offline', !state.connected);
    droneVisual.classList.toggle('flying', state.connected && state.armed && state.phase !== 'emergency');
    armedBadge.classList.toggle('disarmed', !state.connected || !state.armed);
    armedText.textContent = !state.connected ? 'NO LINK' : state.armed ? 'ARMED' : 'DISARMED';

    btnDisconnect.disabled = !state.connected;

    // Stepper highlights: ['connect', 'preflight', 'takeoff', 'explore', 'return', 'landed']
    const phaseOrder = ['connect', 'preflight', 'takeoff', 'explore', 'return', 'landed'];
    let activeIdx = 0;
    if (!state.connected || state.phase === 'disconnected' || state.phase === 'connecting') activeIdx = 0;
    else if (state.phase === 'preflight' || state.phase === 'checking' || state.phase === 'ready') activeIdx = 1;
    else if (state.phase === 'takeoff') activeIdx = 2;
    else if (state.phase === 'explore' || state.phase === 'paused') activeIdx = 3;
    else if (state.phase === 'return') activeIdx = 4;
    else if (state.phase === 'landing' || state.phase === 'landed') activeIdx = 5;

    document.querySelectorAll('#mcStepper .mc-step').forEach((el) => {
      const idx = phaseOrder.indexOf(el.dataset.phase);
      const isDone =
        idx < activeIdx ||
        (state.phase === 'ready' && idx === 1) ||
        (state.phase === 'landed' && idx === 5);
      const isActive =
        (state.phase === 'ready' && idx === 2) ||
        (state.phase !== 'ready' && state.phase !== 'landed' && idx === activeIdx);
      el.classList.toggle('done', isDone);
      el.classList.toggle('active', isActive);
    });

    btnPrimary.className = 'btn-mc-primary';
    btnPrimary.disabled = false;

    const btnEmergency = document.getElementById('btnEmergency');

    switch (state.phase) {
      case 'disconnected':
        badge.textContent = 'DRONE OFFLINE';
        badge.className = 'mission-badge offline-state';
        topSys.textContent = 'OFFLINE';
        topSys.className = 'top-metric-value display-font offline';
        modeSelect.value = 'STANDBY - READY';
        btnPrimaryText.textContent = 'CONNECT DRONE';
        guideMsg.innerHTML = 'Click <strong>CONNECT DRONE</strong> to establish a live link and stream telemetry, cameras, and map data.';
        btnReturnExit.disabled = true;
        btnLand.disabled = true;
        mapBanner.classList.remove('hidden');
        mapBannerText.textContent = 'NO TELEMETRY LINK • CLICK CONNECT DRONE TO STREAM LIVE DATA';
        mapStatusEl.textContent = 'OFFLINE';
        mapStatusEl.className = 'map-stat-value';
        break;

      case 'connecting':
        badge.textContent = 'CONNECTING LINK...';
        badge.className = 'mission-badge checking-state';
        topSys.textContent = 'LINKING';
        topSys.className = 'top-metric-value display-font';
        topSys.style.color = 'var(--accent-cyan)';
        btnPrimary.disabled = true;
        btnPrimaryText.textContent = 'CONNECTING...';
        guideMsg.innerHTML = 'Establishing telemetry handshake with AIRMOUSE flight controller...';
        btnReturnExit.disabled = true;
        btnLand.disabled = true;
        mapBanner.classList.remove('hidden');
        mapBannerText.textContent = 'ESTABLISHING DRONE TELEMETRY LINK...';
        break;

      case 'preflight':
        badge.textContent = 'CONNECTED • PRE-FLIGHT';
        badge.className = 'mission-badge standby-state';
        topSys.textContent = 'STANDBY';
        topSys.className = 'top-metric-value display-font';
        topSys.style.color = '#94a3b8';
        modeSelect.value = 'STANDBY - READY';
        btnPrimaryText.textContent = 'RUN PRE-FLIGHT CHECK';
        guideMsg.innerHTML = 'Live telemetry active! Run the <strong>Pre-Flight Check</strong> to verify motors, LiDAR, and cameras.';
        btnReturnExit.disabled = true;
        btnLand.disabled = true;
        mapBanner.classList.remove('hidden');
        mapBannerText.textContent = 'DRONE CONNECTED AT ENTRY • STEP 1: RUN PRE-FLIGHT CHECK';
        mapStatusEl.textContent = 'STANDBY';
        mapStatusEl.className = 'map-stat-value';
        break;

      case 'checking':
        badge.textContent = 'CHECKING SYSTEMS...';
        badge.className = 'mission-badge checking-state';
        topSys.textContent = 'TESTING';
        topSys.style.color = 'var(--accent-cyan)';
        btnPrimaryText.textContent = 'CHECKING HARDWARE...';
        btnPrimary.disabled = true;
        guideMsg.innerHTML = 'Running automated hardware diagnostics on all 8 drone subsystems...';
        btnReturnExit.disabled = true;
        btnLand.disabled = true;
        mapBanner.classList.remove('hidden');
        mapBannerText.textContent = 'RUNNING PRE-FLIGHT DIAGNOSTICS...';
        break;

      case 'ready':
        badge.textContent = 'PRE-FLIGHT OK • READY';
        badge.className = 'mission-badge checking-state';
        topSys.textContent = 'READY';
        topSys.style.color = 'var(--accent-green-bright)';
        modeSelect.value = 'STANDBY - READY';
        btnPrimary.classList.add('launch-ready');
        btnPrimaryText.textContent = 'START MISSION';
        guideMsg.innerHTML = 'All checks passed! Click <strong>START MISSION</strong> to arm rotors, take off, and explore automatically.';
        btnReturnExit.disabled = true;
        btnLand.disabled = true;
        mapBanner.classList.remove('hidden');
        mapBannerText.textContent = 'ALL SYSTEMS GO • CLICK START MISSION TO LAUNCH';
        mapStatusEl.textContent = 'READY';
        mapStatusEl.className = 'map-stat-value green';
        break;

      case 'takeoff':
        badge.textContent = 'TAKING OFF • ENTERING';
        badge.className = 'mission-badge';
        topSys.textContent = 'NOMINAL';
        topSys.style.color = 'var(--accent-green-bright)';
        modeSelect.value = 'AUTO - EXPLORE';
        btnPrimary.classList.add('pause-state');
        btnPrimaryText.textContent = 'PAUSE / HOVER';
        guideMsg.innerHTML = 'Drone armed and climbing to <strong>2.45 m</strong>, entering building via ENTRY corridor...';
        btnReturnExit.disabled = true;
        btnLand.disabled = false;
        mapBanner.classList.add('hidden');
        mapStatusEl.textContent = 'BUILDING';
        mapStatusEl.className = 'map-stat-value green';
        break;

      case 'explore':
        badge.textContent = 'MISSION IN PROGRESS';
        badge.className = 'mission-badge';
        topSys.textContent = 'NOMINAL';
        topSys.style.color = 'var(--accent-green-bright)';
        modeSelect.value = 'AUTO - EXPLORE';
        btnPrimary.classList.add('pause-state');
        btnPrimaryText.textContent = 'PAUSE / HOVER';
        guideMsg.innerHTML = 'Live mapping & survivor scan active. Click any confirmed survivor row to locate on the map.';
        btnReturnExit.disabled = false;
        btnLand.disabled = false;
        mapBanner.classList.add('hidden');
        mapStatusEl.textContent = 'BUILDING';
        mapStatusEl.className = 'map-stat-value green';
        break;

      case 'paused':
        badge.textContent = 'HOVERING • PAUSED';
        badge.className = 'mission-badge paused-state';
        topSys.textContent = 'HOVER';
        topSys.style.color = '#fbbf24';
        modeSelect.value = 'LOITER - HOLD';
        btnPrimary.classList.add('launch-ready');
        btnPrimaryText.textContent = 'RESUME MISSION';
        guideMsg.innerHTML = 'Drone is holding steady in mid-air. Click <strong>RESUME MISSION</strong>, <strong>RETURN TO EXIT</strong>, or <strong>LAND DRONE</strong>.';
        btnReturnExit.disabled = false;
        btnLand.disabled = false;
        mapBanner.classList.remove('hidden');
        mapBannerText.textContent = 'HOVER HOLD • CLICK RESUME MISSION TO CONTINUE';
        break;

      case 'return':
        badge.textContent = 'RETURNING TO EXIT';
        badge.className = 'mission-badge landing-state';
        topSys.textContent = 'RETURNING';
        topSys.style.color = '#fbbf24';
        modeSelect.value = 'RETURN TO EXIT';
        btnPrimary.classList.add('pause-state');
        btnPrimaryText.textContent = 'PAUSE / HOVER';
        guideMsg.innerHTML = 'Navigating safely back to the building <strong>EXIT</strong> for automated landing...';
        btnReturnExit.disabled = true;
        btnLand.disabled = false;
        mapBanner.classList.add('hidden');
        break;

      case 'landing':
        badge.textContent = 'LANDING INITIATED';
        badge.className = 'mission-badge landing-state';
        topSys.textContent = 'LANDING';
        topSys.style.color = '#fbbf24';
        modeSelect.value = 'LOITER - HOLD';
        btnPrimary.disabled = true;
        btnPrimaryText.textContent = 'DESCENDING...';
        guideMsg.innerHTML = 'Performing controlled vertical descent to landing pad...';
        btnReturnExit.disabled = true;
        btnLand.disabled = true;
        mapBanner.classList.add('hidden');
        break;

      case 'landed':
        badge.textContent = 'MISSION COMPLETE';
        badge.className = 'mission-badge completed-state';
        topSys.textContent = 'LANDED';
        topSys.style.color = 'var(--accent-green-bright)';
        modeSelect.value = 'STANDBY - READY';
        btnPrimary.classList.add('launch-ready');
        btnPrimaryText.textContent = 'NEW MISSION (RESET)';
        guideMsg.innerHTML = `Touchdown confirmed! Mapped <strong>${state.exploredArea.toFixed(1)}%</strong> and found <strong>${survivors.filter((s) => s.found).length}/6</strong> survivors.`;
        btnReturnExit.disabled = true;
        btnLand.disabled = true;
        mapBanner.classList.remove('hidden');
        mapBannerText.textContent = 'MISSION COMPLETE • DRONE SAFELY LANDED & DISARMED';
        mapStatusEl.textContent = 'COMPLETE';
        mapStatusEl.className = 'map-stat-value green';
        break;

      case 'emergency':
        badge.textContent = 'EMERGENCY HALT';
        badge.className = 'mission-badge emergency-state';
        topSys.textContent = 'OVERRIDE';
        topSys.style.color = '#f87171';
        btnPrimary.disabled = true;
        btnPrimaryText.textContent = 'EMERGENCY LOCKED';
        guideMsg.innerHTML = 'Emergency failsafe active. Click <strong>RESET EMG</strong> in the top-right to clear override.';
        btnReturnExit.disabled = true;
        btnLand.disabled = true;
        btnEmergency.classList.add('active');
        btnEmergency.textContent = 'RESET EMG';
        break;
    }

    if (state.phase !== 'emergency') {
      btnEmergency.classList.remove('active');
      btnEmergency.textContent = 'EMERGENCY STOP';
    }

    // Live vs Offline Metric Displays
    const dmVals = document.querySelectorAll('.dm-value');
    dmVals.forEach((el) => el.classList.toggle('offline', !state.connected));

    if (state.connected) {
      topRssi.className = 'top-metric-value mono';
      topLink.className = 'top-metric-value mono';
      topRssi.textContent = `RSSI ${state.rssi} dBm`;
      topLink.textContent = `${Math.round(state.linkQuality)}%`;

      const rssiBars = state.rssi > -60 ? 4 : state.rssi > -72 ? 3 : state.rssi > -82 ? 2 : 1;
      const linkBars = state.linkQuality >= 90 ? 4 : state.linkQuality >= 70 ? 3 : state.linkQuality >= 45 ? 2 : 1;
      updateSignalBars('topRssiBars', rssiBars);
      updateSignalBars('topLinkBars', linkBars);

      document.getElementById('droneBatteryPct').textContent = `${Math.round(state.batteryPct)}%`;
      document.getElementById('droneBatteryDetail').innerHTML = `${state.voltage.toFixed(1)}V &nbsp;15.6Ah`;
      document.getElementById('droneAltitude').textContent = `${state.altitude.toFixed(2)} m`;
      document.getElementById('droneSpeed').textContent = `${state.speed.toFixed(2)} m/s`;
      document.getElementById('droneHeading').textContent = `${state.headingDeg}° ${cardinalDirection(state.headingDeg)}`;
      document.getElementById('statExploredArea').textContent = `${state.exploredArea.toFixed(1)}%`;
      document.getElementById('statFrontiers').textContent = String(state.frontierCount);
      exitEl.textContent = state.exitFound ? 'YES' : 'NO';
      exitEl.className = `map-stat-value ${state.exitFound ? 'green' : ''}`;
      document.getElementById('statTimeLeft').textContent = formatHMS(state.estTimeLeftSeconds);
    } else {
      topRssi.className = 'top-metric-value mono offline';
      topLink.className = 'top-metric-value mono offline';
      topRssi.textContent = 'NO LINK';
      topLink.textContent = '--%';
      updateSignalBars('topRssiBars', 0);
      updateSignalBars('topLinkBars', 0);

      document.getElementById('droneBatteryPct').textContent = '--%';
      document.getElementById('droneBatteryDetail').innerHTML = '-- V &nbsp;-- Ah';
      document.getElementById('droneAltitude').textContent = '-- m';
      document.getElementById('droneSpeed').textContent = '-- m/s';
      document.getElementById('droneHeading').textContent = '--';
      document.getElementById('statExploredArea').textContent = '--%';
      document.getElementById('statFrontiers').textContent = '--';
      exitEl.textContent = '--';
      exitEl.className = 'map-stat-value';
      document.getElementById('statTimeLeft').textContent = '--:--:--';
    }

    document.getElementById('elapsedTimer').textContent = formatHMS(state.elapsedSeconds);
    document.getElementById('footerClock').textContent = formatClock12h(state.clockSeconds);
  }

  function syncMapsAndCameras() {
    const discoveredIds = survivors.filter((s) => s.found).map((s) => s.id);
    const payload = {
      connected: state.connected,
      phase: state.phase,
      armed: state.armed,
      progress: state.flightProgress,
      altitude: state.altitude,
      discoveredIds,
      exitFound: state.exitFound,
      dronePose: state.liveDronePose,
    };
    if (window.mainMap) window.mainMap.setMissionState(payload);
    if (window.fullMap) window.fullMap.setMissionState(payload);

    if (state.connected && window.mainMap) {
      const mapStats = window.mainMap.getStats();
      state.exploredArea = mapStats.exploredPct;
      state.frontierCount = mapStats.frontierCount;
      if (state.armed && !state.liveDronePose) state.headingDeg = mapStats.headingDeg;
    }

    if (window.camSim) {
      const near = state.connected
        ? survivors.find((s) => s.found && Math.abs(state.flightProgress - s.foundAt) < 0.055)
        : null;
      window.camSim.updateState({
        connected: state.connected,
        phase: state.phase,
        speed: state.speed,
        altitude: state.altitude,
        headingDeg: state.headingDeg,
        nearSurvivor: near || null,
      });
    }
  }

  // =========================================================================
  // CONNECTION MANAGEMENT (LIVE SIMULATOR + WEBSOCKET BRIDGE)
  // =========================================================================
  function openConnectModal() {
    let selectedMode = state.linkMode;
    openModal({
      title: 'CONNECT TO AIRMOUSE DRONE',
      bodyHtml: `
        <p style="color: var(--text-secondary); margin-bottom: 12px; font-size: 12.5px;">
          Choose how to stream live telemetry, camera feeds, and SLAM mapping data to the dashboard:
        </p>
        <div style="display:flex; flex-direction:column; gap:10px;">
          <label class="link-option-card ${selectedMode === 'sim' ? 'selected' : ''}" id="optSim">
            <input type="radio" name="linkSource" value="sim" ${selectedMode === 'sim' ? 'checked' : ''} style="margin-top:3px;" />
            <div>
              <div style="font-weight:700; color:var(--text-primary); font-size:13px;">Live Simulated Drone Link (Built-in)</div>
              <div style="font-size:11.5px; color:var(--text-secondary); margin-top:2px;">
                Streams real-time simulated battery, RSSI, compute load, 3 camera feeds, and autonomous SLAM exploration.
              </div>
            </div>
          </label>
          <label class="link-option-card ${selectedMode === 'ws' ? 'selected' : ''}" id="optWs">
            <input type="radio" name="linkSource" value="ws" ${selectedMode === 'ws' ? 'checked' : ''} style="margin-top:3px;" />
            <div style="flex:1;">
              <div style="font-weight:700; color:var(--text-primary); font-size:13px;">Real Hardware WebSocket Bridge</div>
              <div style="font-size:11.5px; color:var(--text-secondary); margin-top:2px; margin-bottom:6px;">
                Connect to a companion computer / MAVLink / ROS2 JSON stream:
              </div>
              <input type="text" id="modalWsUrl" class="ws-input" style="width:100%;" value="${state.wsUrl}" />
            </div>
          </label>
        </div>`,
      footerHtml: `
        <button class="btn-secondary" id="cancelConnect">CANCEL</button>
        <button class="btn-primary" id="confirmConnect" style="background:#0284c7; border-color:#38bdf8;">CONNECT NOW</button>`,
    });

    const optSim = document.getElementById('optSim');
    const optWs = document.getElementById('optWs');
    const radios = modalBody.querySelectorAll('input[name="linkSource"]');
    radios.forEach((r) => {
      r.addEventListener('change', () => {
        selectedMode = r.value;
        optSim.classList.toggle('selected', selectedMode === 'sim');
        optWs.classList.toggle('selected', selectedMode === 'ws');
      });
    });

    document.getElementById('cancelConnect').addEventListener('click', closeModal);
    document.getElementById('confirmConnect').addEventListener('click', () => {
      const wsInput = document.getElementById('modalWsUrl');
      if (wsInput) state.wsUrl = wsInput.value.trim() || state.wsUrl;
      closeModal();
      if (selectedMode === 'ws') {
        connectWebSocket(state.wsUrl);
      } else {
        connectSimulated();
      }
    });
  }

  function connectSimulated() {
    closeSocket();
    state.linkMode = 'sim';
    state.phase = 'connecting';
    appendLog('Connecting to AIRMOUSE live telemetry link...', 'info');
    updateMissionUI();

    setTimeout(() => {
      if (state.phase !== 'connecting') return;
      state.connected = true;
      state.phase = 'preflight';
      state.liveDronePose = null;
      initCollections();
      appendLog('Drone Link Connected (Live Simulator) — Streaming telemetry', '');
      renderSurvivors();
      renderRoadmap();
      renderSystemStatus();
      renderTelemetry();
      syncMapsAndCameras();
      updateMissionUI();
    }, 650);
  }

  function connectWebSocket(url) {
    closeSocket();
    state.linkMode = 'ws';
    state.wsUrl = url;
    const settingsInput = document.getElementById('wsUrlInput');
    if (settingsInput) settingsInput.value = url;

    state.phase = 'connecting';
    appendLog(`Connecting WebSocket to ${url}...`, 'info');
    updateMissionUI();

    try {
      const ws = new WebSocket(url);
      state.wsSocket = ws;

      ws.addEventListener('open', () => {
        state.connected = true;
        state.phase = 'preflight';
        initCollections();
        appendLog(`WebSocket Connected (${url}) — Receiving live drone data`, '');
        renderSurvivors();
        renderRoadmap();
        renderSystemStatus();
        renderTelemetry();
        syncMapsAndCameras();
        updateMissionUI();
      });

      ws.addEventListener('message', (evt) => {
        try {
          const pkt = JSON.parse(evt.data);
          ingestTelemetryPacket(pkt);
        } catch {
          // Ignore malformed JSON frames
        }
      });

      ws.addEventListener('error', () => {
        appendLog(`WebSocket error on ${url} — Check companion bridge server`, 'alert');
      });

      ws.addEventListener('close', () => {
        if (state.linkMode === 'ws') {
          disconnectDrone('WebSocket link closed');
        }
      });
    } catch (err) {
      appendLog(`Invalid WebSocket URL: ${url}`, 'alert');
      disconnectDrone();
    }
  }

  function closeSocket() {
    if (state.wsSocket) {
      try {
        state.wsSocket.close();
      } catch {
        // Ignore close errors
      }
      state.wsSocket = null;
    }
  }

  function disconnectDrone(reason = 'Operator disconnected drone link') {
    if (preflightTimer) {
      clearInterval(preflightTimer);
      preflightTimer = null;
    }
    closeSocket();
    state.connected = false;
    state.phase = 'disconnected';
    state.preflightPassed = false;
    state.armed = false;
    state.flightProgress = 0;
    state.elapsedSeconds = 0;
    state.estTimeLeftSeconds = 15 * 60;
    state.selectedSurvivorId = null;
    state.exitFound = false;
    state.liveDronePose = null;

    initCollections();
    if (window.mainMap) {
      window.mainMap.selectSurvivor(null);
      window.mainMap.resetMission(false);
    }
    if (window.fullMap) {
      window.fullMap.selectSurvivor(null);
      window.fullMap.resetMission(false);
    }

    appendLog(reason, 'warn');
    renderSurvivors();
    renderRoadmap();
    renderSystemStatus();
    renderTelemetry();
    syncMapsAndCameras();
    updateMissionUI();
  }

  /**
   * Public live telemetry packet handler for real WebSocket / companion hardware streams.
   * Accepted fields (all optional):
   * { batteryPct, voltage, altitude, speed, headingDeg, rssi, linkQuality,
   *   cpuUsage, ramUsage, storageUsage, temperature, powerDraw, linkLatency,
   *   armed, phase, exitFound, x, y, headingRad, survivors: [...] }
   */
  function ingestTelemetryPacket(pkt) {
    if (!pkt || typeof pkt !== 'object') return;
    if (!state.connected) {
      state.connected = true;
      if (state.phase === 'disconnected' || state.phase === 'connecting') {
        state.phase = 'preflight';
      }
    }

    const numericKeys = [
      'batteryPct', 'voltage', 'altitude', 'speed', 'headingDeg',
      'rssi', 'linkQuality', 'cpuUsage', 'ramUsage', 'storageUsage',
      'temperature', 'powerDraw', 'linkLatency',
    ];
    numericKeys.forEach((k) => {
      if (typeof pkt[k] === 'number' && !Number.isNaN(pkt[k])) state[k] = pkt[k];
    });

    if (typeof pkt.armed === 'boolean') state.armed = pkt.armed;
    if (typeof pkt.exitFound === 'boolean') state.exitFound = pkt.exitFound;
    if (typeof pkt.phase === 'string') state.phase = pkt.phase;

    if (typeof pkt.x === 'number' && typeof pkt.y === 'number') {
      state.liveDronePose = {
        x: pkt.x,
        y: pkt.y,
        headingRad: typeof pkt.headingRad === 'number' ? pkt.headingRad : (state.headingDeg - 90) * (Math.PI / 180),
      };
    }

    if (Array.isArray(pkt.survivors)) {
      pkt.survivors.forEach((item) => {
        const target = survivors.find((s) => s.id === item.id);
        if (target && item.found) {
          target.found = true;
          target.displayConfidence = item.confidence ?? target.confidence;
          target.displayGrid = item.grid ?? target.grid;
          target.status = 'CONFIRMED';
        }
      });
      renderSurvivors();
    }

    renderTelemetry();
    syncMapsAndCameras();
    updateMissionUI();
  }

  // Expose API globally for external integrations / debugging
  window.AIRMOUSE_GCS = {
    connectSimulated,
    connectWebSocket,
    disconnect: () => disconnectDrone('Disconnected via API'),
    ingestTelemetryPacket,
    getState: () => ({ ...state }),
  };

  // =========================================================================
  // GUIDED MISSION FLOW ACTIONS
  // =========================================================================
  let preflightTimer = null;

  function runPreFlightCheck() {
    if (!state.connected || state.phase !== 'preflight') return;
    state.phase = 'checking';
    setStepState(1, 'CHECKING', 'in-progress');
    appendLog('Running automated pre-flight diagnostics...', 'info');
    renderRoadmap();
    updateMissionUI();

    let idx = 0;
    systemModules.forEach((m) => { m.status = 'STANDBY'; });
    renderSystemStatus();

    preflightTimer = setInterval(() => {
      if (idx > 0 && idx <= systemModules.length) {
        systemModules[idx - 1].status = 'OK';
      }
      if (idx < systemModules.length) {
        systemModules[idx].status = 'CHECKING...';
        renderSystemStatus();
        idx++;
      } else {
        clearInterval(preflightTimer);
        preflightTimer = null;
        state.preflightPassed = true;
        state.phase = 'ready';
        setStepState(1, 'COMPLETED', 'completed');
        appendLog('Pre-Flight Check Passed — All 8 subsystems OK', '');
        renderSystemStatus();
        renderRoadmap();
        updateMissionUI();
      }
    }, 170);
  }

  function promptStartMission() {
    openModal({
      title: 'CONFIRM MISSION LAUNCH — AIRMOUSE',
      bodyHtml: `
        <p style="color: var(--text-primary); margin-bottom: 12px; font-size: 13px;">
          All pre-flight checks passed. Ready to arm motors and begin autonomous indoor search?
        </p>
        <div class="kv-grid" style="grid-template-columns: 1fr 1fr; gap: 8px;">
          <div class="kv-box" style="padding: 8px 10px;">
            <div class="kv-k">FLIGHT MODE</div>
            <div class="kv-v" style="font-size: 13px; color: var(--accent-cyan);">AUTO - EXPLORE</div>
          </div>
          <div class="kv-box" style="padding: 8px 10px;">
            <div class="kv-k">TARGET ALTITUDE</div>
            <div class="kv-v" style="font-size: 13px; color: var(--accent-green-bright);">2.45 m AGL</div>
          </div>
          <div class="kv-box" style="padding: 8px 10px;">
            <div class="kv-k">BATTERY CHARGE</div>
            <div class="kv-v" style="font-size: 13px;">${Math.round(state.batteryPct)}% (${state.voltage.toFixed(1)}V)</div>
          </div>
          <div class="kv-box" style="padding: 8px 10px;">
            <div class="kv-k">SYSTEM HEALTH</div>
            <div class="kv-v" style="font-size: 13px; color: var(--accent-green-bright);">8 / 8 OK</div>
          </div>
        </div>`,
      footerHtml: `
        <button class="btn-secondary" id="cancelLaunch">CANCEL</button>
        <button class="btn-primary" id="confirmLaunch" style="background:#16a34a; border-color:#4ade80;">LAUNCH DRONE NOW</button>`,
    });

    document.getElementById('cancelLaunch').addEventListener('click', closeModal);
    document.getElementById('confirmLaunch').addEventListener('click', () => {
      closeModal();
      startMission();
    });
  }

  function startMission() {
    if (!state.connected) return;
    state.phase = 'takeoff';
    state.armed = true;
    state.altitude = 0.2;
    state.speed = 0.6;
    setStepState(2, 'IN PROGRESS', 'in-progress');
    appendLog('Motors Armed — Takeoff & Building Entry initiated', 'info');
    renderRoadmap();
    updateMissionUI();
    syncMapsAndCameras();
  }

  function resetMission() {
    if (!state.connected) {
      disconnectDrone('Reset to offline standby');
      return;
    }
    if (preflightTimer) {
      clearInterval(preflightTimer);
      preflightTimer = null;
    }
    state.phase = 'preflight';
    state.preflightPassed = false;
    state.armed = false;
    state.flightProgress = 0;
    state.elapsedSeconds = 0;
    state.estTimeLeftSeconds = 15 * 60;
    state.selectedSurvivorId = null;
    state.batteryPct = 98;
    state.voltage = 25.1;
    state.altitude = 0;
    state.speed = 0;
    state.headingDeg = 90;
    state.exploredArea = 0;
    state.frontierCount = 0;
    state.exitFound = false;
    state.liveDronePose = null;
    state.cpuUsage = 24;
    state.ramUsage = 41;
    state.temperature = 36;
    state.powerDraw = 8.2;

    initCollections();
    if (window.mainMap) {
      window.mainMap.selectSurvivor(null);
      window.mainMap.resetMission(true);
    }
    if (window.fullMap) {
      window.fullMap.selectSurvivor(null);
      window.fullMap.resetMission(true);
    }
    appendLog('Mission reset — Ready for Pre-Flight Check', 'info');
    renderSurvivors();
    renderRoadmap();
    renderSystemStatus();
    renderTelemetry();
    syncMapsAndCameras();
    updateMissionUI();
  }

  // Primary CTA button routes based on current connection & mission phase
  document.getElementById('btnMissionPrimary').addEventListener('click', () => {
    if (!state.connected && state.phase === 'disconnected') {
      openConnectModal();
    } else if (state.phase === 'preflight') {
      runPreFlightCheck();
    } else if (state.phase === 'ready') {
      promptStartMission();
    } else if (state.phase === 'takeoff' || state.phase === 'explore' || state.phase === 'return') {
      state.phase = 'paused';
      state.speed = 0;
      appendLog('Flight paused — Drone holding position (LOITER)', 'warn');
      updateMissionUI();
      syncMapsAndCameras();
    } else if (state.phase === 'paused') {
      state.phase = 'explore';
      appendLog('Autonomous exploration resumed', 'info');
      updateMissionUI();
      syncMapsAndCameras();
    } else if (state.phase === 'landed') {
      resetMission();
    }
  });

  document.getElementById('btnReturnExit').addEventListener('click', () => {
    if (!state.connected || !['explore', 'paused'].includes(state.phase)) return;
    state.phase = 'return';
    state.exitFound = true;
    setStepState(3, 'COMPLETED', 'completed');
    setStepState(4, 'COMPLETED', 'completed');
    setStepState(5, 'COMPLETED', 'completed');
    setStepState(6, 'IN PROGRESS', 'in-progress');
    appendLog('Operator commanded Return to Exit', 'warn');
    renderRoadmap();
    updateMissionUI();
  });

  document.getElementById('btnDisconnectLink').addEventListener('click', () => {
    if (!state.connected) return;
    disconnectDrone('Drone link disconnected by operator');
  });

  document.getElementById('btnResetMission').addEventListener('click', resetMission);

  document.getElementById('btnSettingsConnect').addEventListener('click', () => {
    const url = document.getElementById('wsUrlInput').value.trim();
    if (url) connectWebSocket(url);
  });

  // =========================================================================
  // MODAL CONTROLLER
  // =========================================================================
  const modal = document.getElementById('appModal');
  const modalCard = document.getElementById('modalCard');
  const modalTitle = document.getElementById('modalTitle');
  const modalBody = document.getElementById('modalBody');
  const modalFooter = document.getElementById('modalFooter');

  function openModal({ title, bodyHtml, footerHtml = '', wide = false }) {
    modalTitle.textContent = title;
    modalBody.innerHTML = bodyHtml;
    modalFooter.innerHTML = footerHtml;
    modalCard.classList.toggle('wide', wide);
    modal.classList.add('open');
  }

  function closeModal() {
    modal.classList.remove('open');
    modalBody.innerHTML = '';
  }

  document.getElementById('modalCloseBtn').addEventListener('click', closeModal);
  modal.addEventListener('click', (e) => {
    if (e.target === modal) closeModal();
  });

  // =========================================================================
  // VIEW SWITCHING (SIDEBAR NAVIGATION)
  // =========================================================================
  function switchView(viewName) {
    document.querySelectorAll('.nav-item').forEach((btn) => {
      btn.classList.toggle('active', btn.dataset.view === viewName);
    });
    document.querySelectorAll('.view-section').forEach((sec) => {
      sec.classList.toggle('active', sec.id === `view-${viewName}`);
    });

    if (viewName === 'map' && window.fullMap) {
      setTimeout(() => window.fullMap.resize(), 30);
    } else if (viewName === 'dashboard' && window.mainMap) {
      setTimeout(() => window.mainMap.resize(), 30);
    }
  }

  document.querySelectorAll('.nav-item').forEach((btn) => {
    btn.addEventListener('click', () => switchView(btn.dataset.view));
  });

  document.querySelectorAll('[data-back-dashboard]').forEach((btn) => {
    btn.addEventListener('click', () => switchView('dashboard'));
  });

  document.getElementById('btnTopSettings').addEventListener('click', () => switchView('settings'));
  document.getElementById('btnExpandMap').addEventListener('click', () => switchView('map'));
  document.getElementById('btnCamExpand').addEventListener('click', () => switchView('cameras'));
  document.getElementById('btnOpenSurvivors').addEventListener('click', () => switchView('survivors'));
  document.getElementById('btnViewSurvivorList').addEventListener('click', () => switchView('survivors'));

  // =========================================================================
  // MAP CONTROLS & INTERACTIONS
  // =========================================================================
  const mainCanvas = document.getElementById('occupancyCanvas');
  const fullCanvas = document.getElementById('occupancyCanvasFull');
  window.mainMap = new OccupancyMapRenderer(mainCanvas, document.getElementById('mapCoordsTooltip'));
  window.fullMap = new OccupancyMapRenderer(fullCanvas, document.getElementById('mapCoordsTooltipFull'));
  window.camSim = new CameraFeedSimulator();

  document.getElementById('mapModeSelect').addEventListener('change', (e) => {
    window.mainMap.setMode(e.target.value);
    window.fullMap.setMode(e.target.value);
    appendLog(`Map view changed to ${e.target.options[e.target.selectedIndex].text}`, 'info');
  });

  document.getElementById('btnRecenterMap').addEventListener('click', () => {
    window.mainMap.recenter();
  });

  document.getElementById('btnZoomIn').addEventListener('click', () => {
    window.mainMap.zoomBy(1.2);
  });

  document.getElementById('btnZoomOut').addEventListener('click', () => {
    window.mainMap.zoomBy(0.84);
  });

  function applyMapPreset(preset) {
    window.mainMap.setViewPreset(preset);
    window.fullMap.setViewPreset(preset);
    const mapBtns = { '3d': ['btnView3D', 'btnFullView3D'], iso: ['btnViewIso', 'btnFullViewIso'], '2d': ['btnView2D', 'btnFullView2D'] };
    Object.entries(mapBtns).forEach(([key, ids]) => {
      ids.forEach((id) => {
        const el = document.getElementById(id);
        if (el) el.classList.toggle('active', key === preset);
      });
    });
  }

  ['3d', 'iso', '2d'].forEach((preset) => {
    const suffix = preset === '3d' ? '3D' : preset === 'iso' ? 'Iso' : '2D';
    const b1 = document.getElementById(`btnView${suffix}`);
    const b2 = document.getElementById(`btnFullView${suffix}`);
    if (b1) b1.addEventListener('click', () => applyMapPreset(preset));
    if (b2) b2.addEventListener('click', () => applyMapPreset(preset));
  });

  const layerPopover = document.getElementById('mapLayerPopover');
  document.getElementById('btnToggleLayers').addEventListener('click', (e) => {
    e.stopPropagation();
    layerPopover.classList.toggle('open');
  });

  document.addEventListener('click', (e) => {
    if (!layerPopover.contains(e.target) && e.target.id !== 'btnToggleLayers') {
      layerPopover.classList.remove('open');
    }
  });

  layerPopover.querySelectorAll('input[type="checkbox"]').forEach((chk) => {
    chk.addEventListener('change', (e) => {
      const layer = e.target.dataset.layer;
      window.mainMap.setLayer(layer, e.target.checked);
      window.fullMap.setLayer(layer, e.target.checked);
    });
  });

  // =========================================================================
  // CAMERA FEED INTERACTIONS
  // =========================================================================
  const camBody = document.getElementById('cameraBody');
  const btnCamGrid = document.getElementById('btnCamGrid');
  const btnCamSingle = document.getElementById('btnCamSingle');

  btnCamGrid.addEventListener('click', () => {
    camBody.classList.remove('single-mode');
    btnCamGrid.classList.add('active');
    btnCamSingle.classList.remove('active');
  });

  btnCamSingle.addEventListener('click', () => {
    camBody.classList.add('single-mode');
    btnCamSingle.classList.add('active');
    btnCamGrid.classList.remove('active');
  });

  document.querySelectorAll('.cam-feed').forEach((feed) => {
    feed.addEventListener('click', () => {
      const camName = feed.dataset.cam || 'LIVE FEED';
      const simType = feed.dataset.sim || 'front';
      openModal({
        title: `${camName} — ${state.connected ? 'LIVE STREAM' : 'NO SIGNAL'}`,
        wide: true,
        bodyHtml: `
          <div style="position:relative; height: 55vh; border-radius:4px; overflow:hidden; border:1px solid var(--border-bright); background:#05070b;">
            <canvas class="sim-cam-canvas" data-sim-cam="${simType}" style="width:100%; height:100%; display:block;"></canvas>
            <span class="cam-label"><i class="cam-rec-dot"></i>${camName} • ${state.connected ? 'STREAM ACTIVE' : 'OFFLINE'}</span>
          </div>`,
        footerHtml: `<button class="btn-secondary" id="modalOkClose">CLOSE</button>`,
      });
      document.getElementById('modalOkClose').addEventListener('click', closeModal);
    });
  });

  // =========================================================================
  // DRONE CONTROLS: MODE, LAND DRONE, EMERGENCY STOP
  // =========================================================================
  document.getElementById('droneModeSelect').addEventListener('change', (e) => {
    if (!state.connected) return;
    appendLog(`Flight mode switched to ${e.target.value}`, 'info');
  });

  document.getElementById('btnLandDrone').addEventListener('click', () => {
    if (!state.connected || !state.armed) return;
    openModal({
      title: 'CONFIRM AUTONOMOUS LANDING',
      bodyHtml: `
        <p style="color: var(--text-primary); margin-bottom: 10px;">
          Bring the drone down safely in a controlled vertical landing at its current position?
        </p>
        <p style="color: var(--text-secondary); font-size: 12px;">
          Current Height: <strong class="mono">${state.altitude.toFixed(2)} m</strong> • Speed: <strong class="mono">${state.speed.toFixed(2)} m/s</strong>
        </p>`,
      footerHtml: `
        <button class="btn-secondary" id="cancelLand">CANCEL</button>
        <button class="btn-primary" id="confirmLand" style="background:#d97706; border-color:#f59e0b;">CONFIRM LANDING</button>`,
    });

    document.getElementById('cancelLand').addEventListener('click', closeModal);
    document.getElementById('confirmLand').addEventListener('click', () => {
      state.phase = 'landing';
      setStepState(7, 'IN PROGRESS', 'in-progress');
      appendLog('Autonomous landing sequence initiated', 'warn');
      renderRoadmap();
      updateMissionUI();
      closeModal();
    });
  });

  const btnEmergency = document.getElementById('btnEmergency');
  btnEmergency.addEventListener('click', () => {
    if (!state.connected) {
      openModal({
        title: 'DRONE OFFLINE',
        bodyHtml: `<p style="color: var(--text-secondary);">No drone is currently connected. Click <strong>CONNECT DRONE</strong> first.</p>`,
        footerHtml: `<button class="btn-secondary" id="modalOkClose">CLOSE</button>`,
      });
      document.getElementById('modalOkClose').addEventListener('click', closeModal);
      return;
    }

    if (state.phase !== 'emergency') {
      openModal({
        title: 'EMERGENCY STOP / HOVER OVERRIDE',
        bodyHtml: `
          <p style="color: #fca5a5; font-weight: 600; margin-bottom: 8px;">
            WARNING: Triggering EMERGENCY STOP will immediately halt autonomous flight and lock all motors.
          </p>
          <p style="color: var(--text-secondary); font-size: 12px;">
            Confirm emergency override for <strong>MISSION 2 : AIRMOUSE</strong>?
          </p>`,
        footerHtml: `
          <button class="btn-secondary" id="cancelEmg">CANCEL</button>
          <button class="btn-emergency" id="confirmEmg">ENGAGE EMERGENCY STOP</button>`,
      });
      document.getElementById('cancelEmg').addEventListener('click', closeModal);
      document.getElementById('confirmEmg').addEventListener('click', () => {
        state.phaseBeforeEmergency = state.phase;
        state.phase = 'emergency';
        state.speed = 0;
        state.armed = false;
        appendLog('EMERGENCY OVERRIDE ENGAGED BY GCS', 'alert');
        renderSystemStatus();
        updateMissionUI();
        syncMapsAndCameras();
        closeModal();
      });
    } else {
      state.phase = ['takeoff', 'explore', 'return', 'landing'].includes(state.phaseBeforeEmergency)
        ? 'paused'
        : state.phaseBeforeEmergency;
      if (state.phase === 'paused') state.armed = true;
      appendLog('Emergency cleared — system safe', 'info');
      renderSystemStatus();
      updateMissionUI();
      syncMapsAndCameras();
    }
  });

  // Settings Toggles
  function bindToggle(id, onChange) {
    const el = document.getElementById(id);
    if (!el) return;
    el.addEventListener('click', () => {
      el.classList.toggle('on');
      onChange(el.classList.contains('on'));
    });
  }

  bindToggle('toggleLiveSim', (on) => { state.liveSimEnabled = on; });
  bindToggle('toggleAutoLogs', (on) => { state.autoLogsEnabled = on; });
  bindToggle('toggleMapOverlay', (on) => {
    window.mainMap.setLayer('grid', on);
    window.mainMap.setLayer('frontiers', on);
    window.fullMap.setLayer('grid', on);
    window.fullMap.setLayer('frontiers', on);
  });

  // =========================================================================
  // LIVE ANIMATION & TELEMETRY STREAMING LOOP
  // =========================================================================
  let lastFrame = performance.now();
  function animLoop(now) {
    const dt = Math.min(0.1, (now - lastFrame) / 1000);
    lastFrame = now;

    if (state.connected && state.linkMode === 'sim' && state.liveSimEnabled) {
      if (state.phase === 'takeoff') {
        state.altitude = Math.min(2.45, state.altitude + dt * 0.9);
        state.speed = Math.min(1.15, state.speed + dt * 0.45);
        state.flightProgress = Math.min(0.06, state.flightProgress + dt * 0.024);
        if (state.altitude >= 2.4 && state.flightProgress >= 0.06) {
          state.phase = 'explore';
          setStepState(2, 'COMPLETED', 'completed');
          setStepState(3, 'IN PROGRESS', 'in-progress');
          setStepState(4, 'IN PROGRESS', 'in-progress');
          appendLog('Entered building — Autonomous SLAM mapping active', '');
          renderRoadmap();
          updateMissionUI();
        }
        syncMapsAndCameras();
      } else if (state.phase === 'explore') {
        state.flightProgress = Math.min(1.0, state.flightProgress + dt * 0.019);
        state.altitude = 2.45 + Math.sin(now * 0.002) * 0.03;
        state.speed = 1.25 + Math.cos(now * 0.003) * 0.05;

        let newlyFound = false;
        survivors.forEach((s) => {
          if (!s.found && state.flightProgress >= s.foundAt) {
            s.found = true;
            s.displayConfidence = s.confidence;
            s.displayGrid = s.grid;
            s.status = 'CONFIRMED';
            newlyFound = true;
            appendLog(`Survivor Detected (ID: ${s.id}) at ${s.grid} — ${s.confidence}%`, '');
          }
        });
        if (newlyFound) renderSurvivors();

        if (!state.exitFound && state.flightProgress >= 0.78) {
          state.exitFound = true;
          setStepState(5, 'COMPLETED', 'completed');
          appendLog('Building Exit Located — Continuing remaining scan', 'info');
          renderRoadmap();
          updateMissionUI();
        }

        if (state.flightProgress >= 1.0) {
          state.phase = 'landing';
          setStepState(3, 'COMPLETED', 'completed');
          setStepState(4, 'COMPLETED', 'completed');
          setStepState(6, 'COMPLETED', 'completed');
          setStepState(7, 'IN PROGRESS', 'in-progress');
          appendLog('Full scan complete — Returning & initiating landing', 'info');
          renderRoadmap();
          updateMissionUI();
        }
        syncMapsAndCameras();
      } else if (state.phase === 'return') {
        state.flightProgress = Math.min(1.0, state.flightProgress + dt * 0.06);
        state.speed = 1.55;
        if (state.flightProgress >= 1.0) {
          state.phase = 'landing';
          setStepState(6, 'COMPLETED', 'completed');
          setStepState(7, 'IN PROGRESS', 'in-progress');
          appendLog('Arrived at Exit — Initiating vertical landing', 'info');
          renderRoadmap();
          updateMissionUI();
        }
        syncMapsAndCameras();
      } else if (state.phase === 'landing') {
        state.altitude = Math.max(0, state.altitude - dt * 0.85);
        state.speed = Math.max(0, state.speed - dt * 0.6);
        if (state.altitude <= 0.01) {
          state.altitude = 0;
          state.speed = 0;
          state.armed = false;
          state.phase = 'landed';
          setStepState(7, 'COMPLETED', 'completed');
          appendLog('Touchdown confirmed — Motors disarmed. Mission Complete!', '');
          renderRoadmap();
          updateMissionUI();
          syncMapsAndCameras();
        }
      }
    }

    if (window.mainMap) window.mainMap.tick(dt);
    if (window.fullMap && document.getElementById('view-map').classList.contains('active')) {
      window.fullMap.tick(dt);
    }
    if (window.camSim) window.camSim.tick(dt);

    requestAnimationFrame(animLoop);
  }
  requestAnimationFrame(animLoop);

  // 1-second live telemetry & clock tick (only streams drone data when connected)
  let logTickCounter = 0;
  setInterval(() => {
    state.clockSeconds += 1;
    document.getElementById('footerClock').textContent = formatClock12h(state.clockSeconds);

    if (!state.connected) return;

    const isActiveMission = ['takeoff', 'explore', 'paused', 'return', 'landing'].includes(state.phase);
    if (isActiveMission) {
      state.elapsedSeconds += 1;
      if (state.estTimeLeftSeconds > 0) state.estTimeLeftSeconds -= 1;
    }

    if (state.linkMode === 'sim' && state.liveSimEnabled) {
      if (state.armed) {
        state.batteryPct = Math.max(15, state.batteryPct - 0.08);
        state.voltage = 21.0 + (state.batteryPct / 100) * 4.2;
        state.cpuUsage = Math.max(38, Math.min(72, state.cpuUsage + (Math.random() - 0.48) * 3));
        state.ramUsage = Math.max(52, Math.min(68, state.ramUsage + (Math.random() - 0.5) * 1.2));
        state.temperature = Math.min(62, Math.max(42, state.temperature + (Math.random() - 0.45) * 0.8));
        state.powerDraw = 31.8 + (Math.random() - 0.5) * 2.2;
        state.linkLatency = Math.max(18, Math.min(40, state.linkLatency + (Math.random() - 0.5) * 3));
        state.rssi = Math.round(-62 + (Math.random() - 0.5) * 3);
        state.linkQuality = Math.max(84, Math.min(99, state.linkQuality + (Math.random() - 0.5) * 2));
      } else {
        state.cpuUsage = Math.max(18, Math.min(28, state.cpuUsage + (Math.random() - 0.5) * 1.5));
        state.ramUsage = Math.max(38, Math.min(44, state.ramUsage + (Math.random() - 0.5) * 0.6));
        state.temperature = Math.max(33, Math.min(39, state.temperature + (Math.random() - 0.5) * 0.4));
        state.powerDraw = 8.2 + (Math.random() - 0.5) * 0.4;
        state.linkLatency = Math.max(15, Math.min(28, state.linkLatency + (Math.random() - 0.5) * 2));
        state.rssi = Math.round(-59 + (Math.random() - 0.5) * 2);
        state.linkQuality = Math.max(92, Math.min(99, state.linkQuality + (Math.random() - 0.5) * 1));
      }

      logTickCounter += 1;
      if (state.autoLogsEnabled && state.phase === 'explore' && logTickCounter % 9 === 0) {
        const messages = [
          'SLAM Loop Closure Verified',
          'Frontier Sector Scanned (0.25m res)',
          'Thermal Frame Synced (NOMINAL)',
          'Path Planner Updated Waypoint',
        ];
        appendLog(messages[Math.floor(Math.random() * messages.length)]);
      }
    }

    updateMissionUI();
    renderTelemetry();
  }, 1000);

  // =========================================================================
  // INITIALIZE DASHBOARD (OFFLINE UNTIL DRONE CONNECTED)
  // =========================================================================
  renderSurvivors();
  renderRoadmap();
  renderSystemStatus();
  renderTelemetry();
  renderLogs();
  syncMapsAndCameras();
  updateMissionUI();
})();
