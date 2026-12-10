/**
 * NIDAR 2026-27 — 3D Simulated Multi-Sensor Camera Feeds
 * Renders 3D perspective Front RGB-D ruined-corridor view, Downward Optical Flow
 * rubble floor view, and FLIR Ironbow Thermal IR human-silhouette view.
 */

class CameraFeedSimulator {
  constructor() {
    this.time = 0;
    this.state = {
      connected: false,
      phase: 'disconnected',
      speed: 0,
      altitude: 0,
      headingDeg: 90,
      nearSurvivor: null,
    };
  }

  updateState(partial) {
    Object.assign(this.state, partial);
  }

  tick(dt) {
    this.time += dt;
    const canvases = document.querySelectorAll('canvas[data-sim-cam]');
    canvases.forEach((canvas) => {
      const rect = canvas.getBoundingClientRect();
      if (rect.width < 10 || rect.height < 10) return;

      const dpr = Math.min(window.devicePixelRatio || 1, 2);
      const targetW = Math.floor(rect.width * dpr);
      const targetH = Math.floor(rect.height * dpr);
      if (canvas.width !== targetW || canvas.height !== targetH) {
        canvas.width = targetW;
        canvas.height = targetH;
      }

      const ctx = canvas.getContext('2d');
      ctx.save();
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);

      const type = canvas.dataset.simCam;
      if (!this.state.connected) {
        this._drawOfflineCam(ctx, rect.width, rect.height, type);
      } else if (type === 'front') {
        this._drawFrontCam(ctx, rect.width, rect.height);
      } else if (type === 'downward') {
        this._drawDownwardCam(ctx, rect.width, rect.height);
      } else if (type === 'thermal') {
        this._drawThermalCam(ctx, rect.width, rect.height);
      }
      ctx.restore();
    });
  }

  _isAirborne() {
    return this.state.connected && ['takeoff', 'explore', 'paused', 'return'].includes(this.state.phase);
  }

  _drawOfflineCam(ctx, w, h, type) {
    ctx.fillStyle = '#06080d';
    ctx.fillRect(0, 0, w, h);

    ctx.strokeStyle = 'rgba(30, 41, 59, 0.35)';
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(0, h / 2); ctx.lineTo(w, h / 2);
    ctx.moveTo(w / 2, 0); ctx.lineTo(w / 2, h);
    ctx.stroke();

    ctx.fillStyle = 'rgba(148, 163, 184, 0.68)';
    ctx.font = '700 10px "JetBrains Mono", monospace';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    const tag = type === 'thermal' ? 'THERMAL' : type === 'downward' ? 'OPTICAL FLOW' : 'RGB-D';
    ctx.fillText(`NO VIDEO SIGNAL (${tag})`, w / 2, h / 2 - 6);
    ctx.fillStyle = 'rgba(100, 116, 139, 0.75)';
    ctx.font = '500 9px "Inter", sans-serif';
    ctx.fillText('Connect drone to start live feed', w / 2, h / 2 + 10);
  }

  _drawFrontCam(ctx, w, h) {
    const airborne = this._isAirborne();
    const travel = airborne && this.state.speed > 0.1 ? this.time * 0.45 : 0;
    const swayX = airborne ? Math.sin(this.time * 1.1) * 5 : 0;
    const swayY = airborne ? Math.cos(this.time * 1.4) * 3 : 0;
    const vx = w * 0.5 + swayX;
    const vy = h * 0.48 + swayY;

    // Far corridor atmospheric background
    const farBg = ctx.createRadialGradient(vx, vy, 4, vx, vy, Math.max(w, h) * 0.75);
    farBg.addColorStop(0, '#5a5f58');
    farBg.addColorStop(0.35, '#2b302d');
    farBg.addColorStop(1, '#121516');
    ctx.fillStyle = farBg;
    ctx.fillRect(0, 0, w, h);

    // 3D Corridor Ceiling, Floor, Left & Right Concrete Walls
    const innerW = w * 0.14;
    const innerH = h * 0.16;
    const ix0 = vx - innerW / 2;
    const ix1 = vx + innerW / 2;
    const iy0 = vy - innerH / 2;
    const iy1 = vy + innerH / 2;

    // Ceiling
    const ceilGrad = ctx.createLinearGradient(0, 0, 0, iy0);
    ceilGrad.addColorStop(0, '#181a1c');
    ceilGrad.addColorStop(1, '#3b3f3c');
    ctx.fillStyle = ceilGrad;
    ctx.beginPath();
    ctx.moveTo(0, 0); ctx.lineTo(w, 0); ctx.lineTo(ix1, iy0); ctx.lineTo(ix0, iy0);
    ctx.closePath();
    ctx.fill();

    // Floor slab
    const floorGrad = ctx.createLinearGradient(0, iy1, 0, h);
    floorGrad.addColorStop(0, '#444842');
    floorGrad.addColorStop(1, '#1a1c19');
    ctx.fillStyle = floorGrad;
    ctx.beginPath();
    ctx.moveTo(ix0, iy1); ctx.lineTo(ix1, iy1); ctx.lineTo(w, h); ctx.lineTo(0, h);
    ctx.closePath();
    ctx.fill();

    // Left Concrete Wall
    const leftGrad = ctx.createLinearGradient(0, 0, ix0, 0);
    leftGrad.addColorStop(0, '#2a2d29');
    leftGrad.addColorStop(1, '#4c514a');
    ctx.fillStyle = leftGrad;
    ctx.beginPath();
    ctx.moveTo(0, 0); ctx.lineTo(ix0, iy0); ctx.lineTo(ix0, iy1); ctx.lineTo(0, h);
    ctx.closePath();
    ctx.fill();

    // Right Concrete Wall
    const rightGrad = ctx.createLinearGradient(ix1, 0, w, 0);
    rightGrad.addColorStop(0, '#4a4f49');
    rightGrad.addColorStop(1, '#232623');
    ctx.fillStyle = rightGrad;
    ctx.beginPath();
    ctx.moveTo(ix1, iy0); ctx.lineTo(w, 0); ctx.lineTo(w, h); ctx.lineTo(ix1, iy1);
    ctx.closePath();
    ctx.fill();

    // Moving 3D structural ribs & recessed side doorways along corridor
    for (let i = 0; i < 5; i++) {
      const t = ((i / 5) + (travel % 0.2)) % 1;
      const p = Math.pow(t, 1.55); // perspective spacing
      const rx0 = ix0 * (1 - p);
      const rx1 = ix1 + (w - ix1) * p;
      const ry0 = iy0 * (1 - p);
      const ry1 = iy1 + (h - iy1) * p;

      ctx.strokeStyle = `rgba(15, 18, 18, ${0.25 + p * 0.45})`;
      ctx.lineWidth = 1 + p * 2.5;
      ctx.strokeRect(rx0, ry0, rx1 - rx0, ry1 - ry0);

      // Doorway openings on walls
      if (i % 2 === 0 && p > 0.12 && p < 0.85) {
        const doorW = (rx1 - rx0) * 0.08;
        const doorH = (ry1 - ry0) * 0.72;
        ctx.fillStyle = 'rgba(10, 12, 14, 0.72)';
        ctx.fillRect(rx0 + 2, ry1 - doorH, doorW, doorH);
        ctx.fillRect(rx1 - doorW - 2, ry1 - doorH, doorW, doorH);
      }
    }

    // Cracked wall fissures & floor debris for realistic disaster interior look
    ctx.strokeStyle = 'rgba(12, 13, 14, 0.7)';
    ctx.lineWidth = 1.4;
    ctx.beginPath();
    ctx.moveTo(w * 0.78, h * 0.14);
    ctx.lineTo(w * 0.84, h * 0.36);
    ctx.lineTo(w * 0.81, h * 0.54);
    ctx.lineTo(w * 0.88, h * 0.72);
    ctx.moveTo(w * 0.16, h * 0.22);
    ctx.lineTo(w * 0.21, h * 0.44);
    ctx.stroke();

    // Subtle rubble patches on floor
    ctx.fillStyle = 'rgba(22, 24, 22, 0.65)';
    for (let d = 0; d < 14; d++) {
      const dx = vx + Math.sin(d * 2.1 + travel * 2) * w * 0.32;
      const dy = iy1 + ((d * 17 + travel * 120) % Math.max(10, h - iy1));
      ctx.fillRect(dx, dy, 4 + (d % 4) * 2, 2.5);
    }

    // Tactical HUD Reticle
    ctx.strokeStyle = 'rgba(74, 222, 128, 0.58)';
    ctx.lineWidth = 1.1;
    ctx.beginPath();
    ctx.moveTo(vx - 14, vy); ctx.lineTo(vx - 4, vy);
    ctx.moveTo(vx + 4, vy); ctx.lineTo(vx + 14, vy);
    ctx.moveTo(vx, vy - 11); ctx.lineTo(vx, vy - 4);
    ctx.moveTo(vx, vy + 4); ctx.lineTo(vx, vy + 11);
    ctx.stroke();

    // Survivor detection bounding box when near one
    if (airborne && this.state.nearSurvivor) {
      const bw = Math.min(76, w * 0.28);
      const bh = Math.min(86, h * 0.46);
      const bx = vx - bw * 0.5 + 16;
      const by = vy - bh * 0.35;
      ctx.strokeStyle = '#4ade80';
      ctx.lineWidth = 1.6;
      ctx.strokeRect(bx, by, bw, bh);
      ctx.fillStyle = 'rgba(20, 83, 45, 0.85)';
      ctx.fillRect(bx, by - 14, bw, 14);
      ctx.fillStyle = '#bbf7d0';
      ctx.font = '600 9px "JetBrains Mono", monospace';
      ctx.fillText(`SURV #${this.state.nearSurvivor.id} ${this.state.nearSurvivor.confidence}%`, bx + 3, by - 4);
    }

    ctx.fillStyle = 'rgba(226, 232, 240, 0.85)';
    ctx.font = '600 9.5px "JetBrains Mono", monospace';
    const label = airborne
      ? `ALT ${this.state.altitude.toFixed(2)}m • HDG ${this.state.headingDeg}° • RGB-D OK`
      : 'RGB-D LIVE • ON LAUNCH PAD';
    ctx.fillText(label, 8, h - 8);
  }

  _drawDownwardCam(ctx, w, h) {
    const airborne = this._isAirborne();
    const scroll = airborne ? (this.time * this.state.speed * 28) : 0;

    // Concrete rubble floor base
    const grad = ctx.createRadialGradient(w * 0.5, h * 0.45, 5, w * 0.5, h * 0.5, Math.max(w, h) * 0.7);
    grad.addColorStop(0, '#525651');
    grad.addColorStop(0.55, '#2b2e2b');
    grad.addColorStop(1, '#121413');
    ctx.fillStyle = grad;
    ctx.fillRect(0, 0, w, h);

    // Side concrete walls framing the downward corridor view
    ctx.fillStyle = 'rgba(18, 20, 20, 0.72)';
    ctx.fillRect(0, 0, w * 0.12, h);
    ctx.fillRect(w * 0.88, 0, w * 0.12, h);

    // Scrolling floor expansion joints
    const step = 24;
    const offset = scroll % step;
    ctx.strokeStyle = 'rgba(255, 255, 255, 0.08)';
    ctx.lineWidth = 1;
    ctx.beginPath();
    for (let x = w * 0.15; x < w * 0.86; x += step) {
      ctx.moveTo(x, 0); ctx.lineTo(x, h);
    }
    for (let y = offset; y < h; y += step) {
      ctx.moveTo(w * 0.12, y); ctx.lineTo(w * 0.88, y);
    }
    ctx.stroke();

    // Debris chunks moving downward as drone flies forward
    ctx.fillStyle = 'rgba(18, 20, 18, 0.65)';
    for (let i = 0; i < 16; i++) {
      const rx = w * 0.18 + ((i * 37) % Math.max(20, w * 0.64));
      const ry = ((i * 29 + scroll) % h);
      ctx.fillRect(rx, ry, 5 + (i % 4) * 2, 4);
    }

    // Optical flow velocity vectors
    if (airborne && this.state.speed > 0.1) {
      ctx.strokeStyle = '#4ade80';
      ctx.lineWidth = 1.2;
      for (let gx = w * 0.24; gx < w * 0.78; gx += 26) {
        for (let gy = 20; gy < h - 18; gy += 24) {
          ctx.beginPath();
          ctx.moveTo(gx, gy);
          ctx.lineTo(gx, gy + 7);
          ctx.stroke();
          ctx.fillStyle = '#4ade80';
          ctx.fillRect(gx - 1, gy + 6, 2, 2);
        }
      }
    }

    ctx.fillStyle = 'rgba(226, 232, 240, 0.85)';
    ctx.font = '600 9.5px "JetBrains Mono", monospace';
    ctx.fillText(airborne ? `FLOW ${this.state.speed.toFixed(2)} m/s` : 'FLOW LOCKED', 8, h - 8);
  }

  _drawThermalCam(ctx, w, h) {
    const airborne = this._isAirborne();
    const swayX = airborne ? Math.sin(this.time * 1.1) * 3 : 0;

    // FLIR Ironbow deep purple-magenta corridor background
    const bg = ctx.createRadialGradient(w * 0.5, h * 0.48, 4, w * 0.5, h * 0.5, Math.max(w, h) * 0.75);
    bg.addColorStop(0, '#581c87');
    bg.addColorStop(0.55, '#3b0764');
    bg.addColorStop(1, '#120524');
    ctx.fillStyle = bg;
    ctx.fillRect(0, 0, w, h);

    // 3D room wall edges in thermal purple-blue
    ctx.strokeStyle = 'rgba(168, 85, 247, 0.38)';
    ctx.lineWidth = 1.2;
    const rx = w * 0.28 + swayX;
    const ry = h * 0.18;
    const rw = w * 0.44;
    const rh = h * 0.62;
    ctx.strokeRect(rx, ry, rw, rh);
    ctx.beginPath();
    ctx.moveTo(0, 0); ctx.lineTo(rx, ry);
    ctx.moveTo(w, 0); ctx.lineTo(rx + rw, ry);
    ctx.moveTo(0, h); ctx.lineTo(rx, ry + rh);
    ctx.moveTo(w, h); ctx.lineTo(rx + rw, ry + rh);
    ctx.stroke();

    // Glowing Standing Human Thermal Silhouette (matches reference FLIR Ironbow feed)
    const cx = w * 0.5 + swayX;
    const floorY = h * 0.84;
    const personH = Math.min(h * 0.54, 96);
    const showStrong = airborne && (this.state.nearSurvivor || Math.sin(this.time * 0.5) > -0.3);

    if (showStrong) {
      const aura = ctx.createRadialGradient(cx, floorY - personH * 0.5, 2, cx, floorY - personH * 0.5, personH * 0.72);
      aura.addColorStop(0, 'rgba(254, 240, 138, 0.92)');
      aura.addColorStop(0.35, 'rgba(249, 115, 22, 0.65)');
      aura.addColorStop(0.7, 'rgba(220, 38, 38, 0.28)');
      aura.addColorStop(1, 'rgba(124, 58, 237, 0)');
      ctx.fillStyle = aura;
      ctx.beginPath();
      ctx.arc(cx, floorY - personH * 0.5, personH * 0.72, 0, Math.PI * 2);
      ctx.fill();

      // Human silhouette (head, shoulders/torso, arms, legs)
      const bodyGrad = ctx.createLinearGradient(cx, floorY - personH, cx, floorY);
      bodyGrad.addColorStop(0, '#fef08a');
      bodyGrad.addColorStop(0.45, '#fb923c');
      bodyGrad.addColorStop(1, '#ea580c');
      ctx.fillStyle = bodyGrad;

      const s = personH / 64;
      // Head
      ctx.beginPath();
      ctx.arc(cx, floorY - personH + 7 * s, 5.5 * s, 0, Math.PI * 2);
      ctx.fill();
      // Torso + Arms + Legs
      ctx.beginPath();
      ctx.moveTo(cx - 10 * s, floorY - personH + 15 * s);
      ctx.lineTo(cx + 10 * s, floorY - personH + 15 * s);
      ctx.lineTo(cx + 13 * s, floorY - personH + 34 * s);
      ctx.lineTo(cx + 8 * s, floorY - personH + 34 * s);
      ctx.lineTo(cx + 7 * s, floorY);
      ctx.lineTo(cx + 2 * s, floorY);
      ctx.lineTo(cx, floorY - 18 * s);
      ctx.lineTo(cx - 2 * s, floorY);
      ctx.lineTo(cx - 7 * s, floorY);
      ctx.lineTo(cx - 8 * s, floorY - personH + 34 * s);
      ctx.lineTo(cx - 13 * s, floorY - personH + 34 * s);
      ctx.closePath();
      ctx.fill();
    }

    // Ironbow palette bar
    const scaleGrad = ctx.createLinearGradient(0, 12, 0, h - 18);
    scaleGrad.addColorStop(0, '#fef08a');
    scaleGrad.addColorStop(0.4, '#f97316');
    scaleGrad.addColorStop(0.75, '#9333ea');
    scaleGrad.addColorStop(1, '#1e1b4b');
    ctx.fillStyle = scaleGrad;
    ctx.fillRect(w - 10, 12, 4, Math.max(10, h - 30));

    ctx.fillStyle = 'rgba(241, 245, 249, 0.9)';
    ctx.font = '600 9.5px "JetBrains Mono", monospace';
    ctx.fillText(this.state.nearSurvivor ? '36.8°C HUMAN DETECTED' : showStrong ? '36.4°C SIGNATURE' : '21.4°C AMB', 8, h - 8);
  }
}

window.CameraFeedSimulator = CameraFeedSimulator;
