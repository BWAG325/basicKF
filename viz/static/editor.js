class TrajectoryEditor {
  constructor(opts = {}) {
    this.onChange = opts.onChange || (() => {});
    this.onSave = opts.onSave || (() => {});
    this.simOverlay = null;

    this.mode = 'trapezoid';
    this.loop_mode = 'pingpong';
    this.default_speed = 2.8;
    this.default_accel = 4.0;
    this.default_spin = 0.0;
    this.max_speed = 3.5;
    this.max_accel = 4.0;
    this.max_jerk = null;
    this.constrain_positions = false;
    this.showFeasibleZone = true;
    this.duration = 12.0;
    this.eval_start = 3.0;
    this.waypoints = [];
    this.selectedIdx = 0;
    this.selectedSegIdx = 0;
    this.hoverIdx = -1;
    this.hoverSegIdx = -1;
    this.dragIdx = -1;
    this.dragMoved = false;
    this.snapCloseActive = false;
    this.showReturnSegs = false;
    this.undoStack = [];
    this.autoRun = true;
    this.showFilterOverlay = true;
    this._view = null;
    this._lastPreviewSegs = [];
    this._lastPreviewSegMap = new Map();
    this._lastSegLabelBoxes = [];
    this._lastFittedSegs = [];
    this._feasibleCache = null;
    this._dragAnchor = null;
    this._dragGhost = null;

    this._initTemplates();
    this.applyTemplate('burst_fold', false);
    this._bindDom();
    this.syncControlsFromState();
    this.render();
  }

  _mkWp(o) {
    return {
      x: o.x ?? 4.5,
      y: o.y ?? 0.0,
      z: o.z ?? 0.2,
      speed: o.speed ?? -1,
      accel: o.accel ?? -1,
      dwell: o.dwell ?? 0.0,
      spin_rate: o.spin_rate ?? null,
      seg_type: o.seg_type ?? 'auto',
      target_speed: o.target_speed ?? null,
      target_accel: o.target_accel ?? null,
    };
  }

  _initTemplates() {
    this.templates = {
      burst_fold: {
        mode: 'trapezoid', loop_mode: 'pingpong',
        default_speed: 3.2, default_accel: 4.0, default_spin: 0.0,
        duration: 12.0, eval_start: 3.0,
        waypoints: [
          { x: 4.5, y: -2.4, dwell: 0.35 },
          { x: 4.5, y:  2.4, dwell: 0.35 },
        ],
      },
      profile_accel_cruise: {
        mode: 'profile', loop_mode: 'pingpong',
        default_speed: 2.8, default_accel: 4.0, default_spin: 0.0,
        duration: 12.0, eval_start: 3.0,
        waypoints: [
          { x: 4.5, y: -2.4, dwell: 0.25, seg_type: 'const_accel', target_accel: 4.0 },
          { x: 4.5, y: -1.2, seg_type: 'auto' },
          { x: 4.5, y:  1.2, seg_type: 'const_accel', target_accel: -4.0 },
          { x: 4.5, y:  2.4, dwell: 0.25, seg_type: 'auto' },
        ],
      },
      profile_mid_vel: {
        mode: 'profile', loop_mode: 'pingpong',
        default_speed: 2.5, default_accel: 4.0, default_spin: 0.0,
        duration: 12.0, eval_start: 3.0,
        waypoints: [
          { x: 4.5, y: -2.5, dwell: 0.2, seg_type: 'auto' },
          { x: 4.5, y: -1.0, seg_type: 'const_vel', target_speed: 3.0 },
          { x: 4.5, y:  1.0, seg_type: 'auto' },
          { x: 4.5, y:  2.5, dwell: 0.2, seg_type: 'auto' },
        ],
      },
      profile_closed_loop: {
        mode: 'profile', loop_mode: 'loop',
        default_speed: 2.6, default_accel: 4.0, default_spin: 0.0,
        duration: 12.0, eval_start: 3.0,
        waypoints: [
          { x: 3.5, y: -2.0, seg_type: 'const_vel', target_speed: 3.0 },
          { x: 3.5, y:  2.0, seg_type: 'auto' },
          { x: 6.0, y:  2.0, seg_type: 'const_vel', target_speed: 2.0 },
          { x: 6.0, y: -2.0, seg_type: 'auto' },
        ],
      },
      constrained_loop: {
        mode: 'profile', loop_mode: 'loop',
        default_speed: 2.4, default_accel: 4.0, default_spin: 0.0,
        max_speed: 3.2, max_accel: 4.0, max_jerk: null, constrain_positions: true,
        duration: 12.0, eval_start: 3.0,
        waypoints: [
          { x: 2.8, y: -1.8, seg_type: 'const_vel', target_speed: 2.4 },
          { x: 2.8, y:  1.8, seg_type: 'auto' },
          { x: 6.8, y:  1.8, seg_type: 'const_vel', target_speed: 2.0 },
          { x: 6.8, y: -1.8, seg_type: 'auto' },
        ],
      },
      s_curve: {
        mode: 'spline', loop_mode: 'pingpong',
        default_speed: 2.8, default_accel: 4.0, default_spin: 0.0,
        duration: 12.0, eval_start: 3.0,
        waypoints: [
          { x: 3.2, y: -2.2, dwell: 0.2 },
          { x: 4.0, y:  1.4 },
          { x: 4.8, y: -1.4 },
          { x: 5.5, y:  1.5 },
          { x: 6.2, y: -1.8, dwell: 0.2 },
        ],
      },
      figure8: {
        mode: 'spline', loop_mode: 'loop',
        default_speed: 2.6, default_accel: 4.0, default_spin: 0.0,
        duration: 14.0, eval_start: 3.0,
        waypoints: [
          { x: 4.8, y:  0.0 },
          { x: 6.1, y:  1.6 },
          { x: 3.5, y:  1.6 },
          { x: 4.8, y:  0.0 },
          { x: 6.1, y: -1.6 },
          { x: 3.5, y: -1.6 },
        ],
      },
      l_rush: {
        mode: 'trapezoid', loop_mode: 'pingpong',
        default_speed: 3.0, default_accel: 4.0, default_spin: 0.0,
        duration: 12.0, eval_start: 3.0,
        waypoints: [
          { x: 6.0, y: -2.0, dwell: 0.25 },
          { x: 3.5, y: -2.0, dwell: 0.25 },
          { x: 3.5, y:  2.0, dwell: 0.25 },
        ],
      },
      ellipse_spin: {
        mode: 'spline', loop_mode: 'loop',
        default_speed: 2.4, default_accel: 4.0, default_spin: 5.0,
        duration: 12.0, eval_start: 3.0,
        waypoints: [
          { x: 6.6, y:  0.0 },
          { x: 4.8, y:  1.8 },
          { x: 3.0, y:  0.0 },
          { x: 4.8, y: -1.8 },
        ],
      },
    };
  }

  _snapshot() {
    return JSON.stringify({
      mode: this.mode,
      loop_mode: this.loop_mode,
      default_speed: this.default_speed,
      default_accel: this.default_accel,
      default_spin: this.default_spin,
      max_speed: this.max_speed,
      max_accel: this.max_accel,
      max_jerk: this.max_jerk,
      constrain_positions: this.constrain_positions,
      duration: this.duration,
      eval_start: this.eval_start,
      waypoints: this.waypoints,
      selectedIdx: this.selectedIdx,
      selectedSegIdx: this.selectedSegIdx,
    });
  }

  _pushUndo() {
    const snap = this._snapshot();
    if (this.undoStack.length && this.undoStack[this.undoStack.length - 1] === snap) return;
    this.undoStack.push(snap);
    if (this.undoStack.length > 40) this.undoStack.shift();
  }

  undo() {
    if (!this.undoStack.length) return;
    const prev = JSON.parse(this.undoStack.pop());
    Object.assign(this, prev);
    this._feasibleCache = null;
    this.syncControlsFromState();
    this.render();
    if (this.autoRun) this.onChange();
  }

  applyTemplate(key, trigger = true) {
    const tpl = this.templates[key];
    if (!tpl) return;
    if (this.waypoints.length) this._pushUndo();
    this.mode = tpl.mode;
    this.loop_mode = tpl.loop_mode;
    this.default_speed = tpl.default_speed;
    this.default_accel = tpl.default_accel;
    this.default_spin = tpl.default_spin;
    this.constrain_positions = Boolean(tpl.constrain_positions);
    if (tpl.max_speed !== undefined) this.max_speed = tpl.max_speed;
    if (tpl.max_accel !== undefined) this.max_accel = tpl.max_accel;
    if (tpl.max_jerk !== undefined) this.max_jerk = tpl.max_jerk;
    this.duration = tpl.duration;
    this.eval_start = tpl.eval_start;
    this.waypoints = tpl.waypoints.map(w => this._mkWp(w));
    this.selectedIdx = 0;
    this.selectedSegIdx = 0;
    this.simOverlay = null;
    this._feasibleCache = null;
    this.syncControlsFromState();
    this.render();
    if (trigger && this.autoRun) this.onChange();
  }

  loadFromScenarioData(data) {
    if (!data || !data.waypoints) return;
    this._pushUndo();
    const wp = data.waypoints;
    const sim = data.sim || {};
    this.mode = wp.mode || 'trapezoid';
    this.loop_mode = wp.loop_mode || 'pingpong';
    this.default_speed = Number(wp.default_speed ?? 2.5);
    this.default_accel = Number(wp.default_accel ?? 4.0);
    this.default_spin = Number(wp.default_spin ?? 0.0);
    this.max_speed = (wp.max_speed !== undefined && Number(wp.max_speed) > 0) ? Number(wp.max_speed) : 3.5;
    this.max_accel = (wp.max_accel !== undefined && Number(wp.max_accel) > 0) ? Number(wp.max_accel) : 4.0;
    this.max_jerk = (wp.max_jerk !== undefined && Number(wp.max_jerk) > 0) ? Number(wp.max_jerk) : null;
    this.constrain_positions = Boolean(wp.constrain_positions);
    this.duration = Number(sim.duration ?? 12.0);
    this.eval_start = Number(sim.eval_start ?? 2.0);
    this.waypoints = (wp.points || []).map(p => this._mkWp({
      x: Number(p.pos?.[0] ?? 4.5),
      y: Number(p.pos?.[1] ?? 0.0),
      z: Number(p.pos?.[2] ?? 0.2),
      speed: p.speed !== undefined ? Number(p.speed) : -1,
      accel: p.accel !== undefined ? Number(p.accel) : -1,
      dwell: Number(p.dwell ?? 0.0),
      spin_rate: p.spin_rate !== undefined ? Number(p.spin_rate) : null,
      seg_type: p.seg_type || 'auto',
      target_speed: p.target_speed !== undefined ? Number(p.target_speed) : null,
      target_accel: p.target_accel !== undefined ? Number(p.target_accel) : null,
    }));
    this.selectedIdx = 0;
    this.selectedSegIdx = 0;
    this.simOverlay = null;
    this._feasibleCache = null;
    if (data.name) {
      const nameEl = document.getElementById('ed-save-name');
      if (nameEl) nameEl.value = data.name;
    }
    this.syncControlsFromState();
    this.render();
  }

  getPayload() {
    return {
      mode: this.mode,
      loop_mode: this.loop_mode,
      default_speed: this.default_speed,
      default_accel: this.default_accel,
      default_spin: this.default_spin,
      max_speed: (this.max_speed !== null && this.max_speed > 0) ? this.max_speed : null,
      max_accel: (this.max_accel !== null && this.max_accel > 0) ? this.max_accel : null,
      max_jerk: (this.max_jerk !== null && this.max_jerk > 0) ? this.max_jerk : null,
      constrain_positions: Boolean(this.constrain_positions),
      duration: this.duration,
      eval_start: this.eval_start,
      waypoints: this.waypoints.map(w => ({ ...w })),
    };
  }

  setSimOverlay(data) {
    this.simOverlay = data;
    this.render();
  }

  _hasAnyLimit() {
    return (this.max_speed !== null && this.max_speed > 0) ||
           (this.max_accel !== null && this.max_accel > 0) ||
           (this.max_jerk !== null && this.max_jerk > 0);
  }

  _segmentViolation(vp, ap, jp) {
    let viol = 0;
    if (this.max_speed > 0 && vp > this.max_speed + 1e-3) {
      viol += (vp - this.max_speed) / Math.max(0.5, this.max_speed);
    }
    if (this.max_accel > 0 && Math.abs(ap) > this.max_accel + 1e-3) {
      viol += (Math.abs(ap) - this.max_accel) / Math.max(0.5, this.max_accel);
    }
    if (this.max_jerk > 0 && jp > this.max_jerk + 1e-3) {
      viol += (jp - this.max_jerk) / Math.max(1.0, this.max_jerk);
    }
    return viol;
  }

  _evalPlanLimitsFast(overrideIdx = -1, ox = 0, oy = 0, customPts = null) {
    const srcPts = customPts || this.waypoints;
    const M = srcPts.length;
    if (M < 2) {
      return { feasible: true, totalViol: 0, peakV: 0, peakA: 0, peakJ: 0, reason: '', segs: [] };
    }
    const pts = (overrideIdx >= 0 && overrideIdx < M)
      ? srcPts.map((w, i) => (i === overrideIdx ? { ...w, x: ox, y: oy } : w))
      : srcPts;

    let segs = [];
    if (this.mode === 'profile') {
      segs = this._solveProfilePreview(pts, false).fittedSegs;
    } else if (this.mode === 'trapezoid') {
      const seq = pts.map((w, i) => ({ ...w, origIdx: i }));
      if (this.loop_mode === 'pingpong') {
        for (let i = M - 2; i >= 1; i--) seq.push({ ...pts[i], origIdx: i });
      }
      const n = seq.length;
      const closed = this.loop_mode !== 'once';
      const segCount = closed ? n : n - 1;
      for (let k = 0; k < segCount; k++) {
        const a = seq[k], b = seq[(k + 1) % n];
        const L = Math.hypot(b.x - a.x, b.y - a.y);
        const vm = Math.max(0.1, a.speed > 0 ? a.speed : this.default_speed);
        const am = Math.max(0.1, a.accel > 0 ? a.accel : this.default_accel);
        let vp = 0;
        if (L >= 1e-6) {
          const dTri = (vm * vm) / am;
          vp = L >= dTri ? vm : Math.sqrt(L * am);
        }
        const af = L >= 1e-6 ? am : 0;
        const viol = this._segmentViolation(vp, af, 0);
        segs.push({
          segment_index: k, from_point: a.origIdx, to_point: b.origIdx,
          is_return: this.loop_mode === 'pingpong' && k >= M - 1,
          constraint: 'trapezoid', length: L, v_start: 0, v_end: 0,
          v_peak: vp, a_fitted: af, j_fitted: 0,
          limit_violated: viol > 1e-6,
        });
      }
    } else {
      const seq = pts.map((w, i) => ({ ...w, origIdx: i }));
      if (this.loop_mode === 'pingpong') {
        for (let i = M - 2; i >= 1; i--) seq.push({ ...pts[i], origIdx: i });
      }
      const n = seq.length;
      const closed = this.loop_mode !== 'once';
      const segCount = closed ? n : n - 1;
      const effV = w => Math.max(0.1, w.speed > 0 ? w.speed : this.default_speed);
      const Tnom = new Array(segCount).fill(0);
      const Lseg = new Array(segCount).fill(0);
      for (let k = 0; k < segCount; k++) {
        const a = seq[k], b = seq[(k + 1) % n];
        const L = Math.hypot(b.x - a.x, b.y - a.y);
        Lseg[k] = L;
        if (L >= 1e-6) Tnom[k] = Math.max(0.15, L / Math.max(0.2, effV(a)));
      }
      const V = Array.from({ length: n }, () => [0, 0]);
      for (let k = 0; k < n; k++) {
        if (seq[k].dwell > 1e-6) continue;
        if (!closed && (k === 0 || k === n - 1)) continue;
        if (this.loop_mode === 'pingpong' && (k === 0 || k === M - 1)) continue;
        const pn = (k + n - 1) % n, nn = (k + 1) % n;
        const ps = (k + segCount - 1) % segCount, ns = k % segCount;
        if (Lseg[ps] < 1e-6 || Lseg[ns] < 1e-6) continue;
        const dtSpan = Math.max(0.1, Tnom[ps] + Tnom[ns]);
        let vx = (seq[nn].x - seq[pn].x) / dtSpan, vy = (seq[nn].y - seq[pn].y) / dtSpan;
        const cap = 1.35 * Math.max(0.2, effV(seq[k]));
        const vn = Math.hypot(vx, vy);
        if (vn > cap) { vx *= cap / vn; vy *= cap / vn; }
        V[k] = [vx, vy];
      }
      for (let k = 0; k < segCount; k++) {
        const a = seq[k], b = seq[(k + 1) % n];
        const L = Lseg[k];
        const v0 = V[k], v1 = V[(k + 1) % n];
        let vp = Math.hypot(v0[0], v0[1]), ap = 0, jp = 0;
        if (L >= 1e-6) {
          let T = Tnom[k];
          if (Math.hypot(v0[0], v0[1]) < 1e-6 || Math.hypot(v1[0], v1[1]) < 1e-6) T *= 1.2;
          const dpx = b.x - a.x, dpy = b.y - a.y;
          const a0x = 6 * dpx / (T * T) - 2 * (2 * v0[0] + v1[0]) / T;
          const a0y = 6 * dpy / (T * T) - 2 * (2 * v0[1] + v1[1]) / T;
          const jx = -12 * dpx / (T * T * T) + 6 * (v0[0] + v1[0]) / (T * T);
          const jy = -12 * dpy / (T * T * T) + 6 * (v0[1] + v1[1]) / (T * T);
          jp = Math.hypot(jx, jy);
          vp = Math.max(Math.hypot(v0[0], v0[1]), Math.hypot(v1[0], v1[1]));
          ap = Math.max(Math.hypot(a0x, a0y), Math.hypot(a0x + jx * T, a0y + jy * T));
          for (let q = 1; q < 12; q++) {
            const tau = T * (q / 12);
            vp = Math.max(vp, Math.hypot(v0[0] + a0x * tau + 0.5 * jx * tau * tau, v0[1] + a0y * tau + 0.5 * jy * tau * tau));
            ap = Math.max(ap, Math.hypot(a0x + jx * tau, a0y + jy * tau));
          }
        }
        const viol = this._segmentViolation(vp, ap, jp);
        segs.push({
          segment_index: k, from_point: a.origIdx, to_point: b.origIdx,
          is_return: this.loop_mode === 'pingpong' && k >= M - 1,
          constraint: 'spline', length: L,
          v_start: Math.hypot(v0[0], v0[1]), v_end: Math.hypot(v1[0], v1[1]),
          v_peak: vp, a_fitted: ap, j_fitted: jp,
          limit_violated: viol > 1e-6,
        });
      }
    }

    let totalViol = 0, peakV = 0, peakA = 0, peakJ = 0, worstSeg = null, worstViol = 0;
    for (const s of segs) {
      const vp = Number(s.v_peak || 0), ap = Math.abs(Number(s.a_fitted || 0)), jp = Number(s.j_fitted || 0);
      peakV = Math.max(peakV, vp);
      peakA = Math.max(peakA, ap);
      peakJ = Math.max(peakJ, jp);
      let sv = this._segmentViolation(vp, ap, jp);
      if (s.length < 0.05) sv += (0.05 - s.length) * 10.0;
      totalViol += sv;
      if (sv > worstViol) { worstViol = sv; worstSeg = s; }
    }
    let reason = '';
    if (worstSeg && worstViol > 1e-6) {
      if (this.max_accel > 0 && Math.abs(worstSeg.a_fitted) > this.max_accel + 1e-3) {
        reason = `S${worstSeg.segment_index} a=${Math.abs(worstSeg.a_fitted).toFixed(1)}>${this.max_accel}`;
      } else if (this.max_speed > 0 && worstSeg.v_peak > this.max_speed + 1e-3) {
        reason = `S${worstSeg.segment_index} v=${worstSeg.v_peak.toFixed(1)}>${this.max_speed}`;
      } else if (this.max_jerk > 0 && worstSeg.j_fitted > this.max_jerk + 1e-3) {
        reason = `S${worstSeg.segment_index} j=${worstSeg.j_fitted.toFixed(0)}>${this.max_jerk}`;
      } else if (worstSeg.length < 0.05) {
        reason = `S${worstSeg.segment_index} 过短`;
      }
    }
    return { feasible: totalViol <= 1e-6, totalViol, peakV, peakA, peakJ, reason, segs };
  }

  _getFeasibleGrid(idx) {
    const M = this.waypoints.length;
    if (idx < 0 || idx >= M || !this._hasAnyLimit()) return null;
    const sigPts = this.waypoints.map((w, i) =>
      i === idx ? `X:${w.dwell}:${w.speed}:${w.accel}:${w.seg_type}:${w.target_speed}:${w.target_accel}`
                : `${w.x.toFixed(2)},${w.y.toFixed(2)},${w.dwell},${w.speed},${w.accel},${w.seg_type},${w.target_speed},${w.target_accel}`
    ).join('|');
    const key = `${this.mode}|${this.loop_mode}|${this.default_speed}|${this.default_accel}|${this.max_speed}|${this.max_accel}|${this.max_jerk}|${idx}|${sigPts}`;
    if (this._feasibleCache && this._feasibleCache.key === key) return this._feasibleCache;

    const nx = 24, ny = 20, x0 = 1.0, x1 = 9.0, y0 = -4.5, y1 = 4.5;
    const grid = [];
    const feasiblePts = [];
    for (let iy = 0; iy < ny; iy++) {
      const row = [];
      const gy = y0 + (iy + 0.5) * (y1 - y0) / ny;
      for (let ix = 0; ix < nx; ix++) {
        const gx = x0 + (ix + 0.5) * (x1 - x0) / nx;
        const ok = this._evalPlanLimitsFast(idx, gx, gy).feasible;
        row.push(ok);
        if (ok) feasiblePts.push([gx, gy]);
      }
      grid.push(row);
    }
    this._feasibleCache = { key, nx, ny, x0, x1, y0, y1, grid, feasiblePts };
    return this._feasibleCache;
  }

  _clampPointToLimits(idx, tx, ty, anchor) {
    if (!this.constrain_positions || !this._hasAnyLimit() || this.waypoints.length < 2) {
      return { x: tx, y: ty, clamped: false, reason: '' };
    }
    const direct = this._evalPlanLimitsFast(idx, tx, ty);
    if (direct.feasible) {
      return { x: tx, y: ty, clamped: false, reason: '' };
    }

    const clampBox = (px, py) => [Math.max(1.0, Math.min(9.0, px)), Math.max(-4.5, Math.min(4.5, py))];
    const cands = [];
    const pushCand = (cx, cy) => {
      const [bx, by] = clampBox(cx, cy);
      if (this._evalPlanLimitsFast(idx, bx, by).feasible) cands.push([bx, by]);
    };

    const bisectFeasible = (fx, fy, ix, iy, steps = 10) => {
      let lx = fx, ly = fy, hx = ix, hy = iy;
      for (let s = 0; s < steps; s++) {
        const mx = 0.5 * (lx + hx), my = 0.5 * (ly + hy);
        if (this._evalPlanLimitsFast(idx, mx, my).feasible) { lx = mx; ly = my; }
        else { hx = mx; hy = my; }
      }
      pushCand(lx, ly);
    };

    // 1. Ray bisection from anchor if anchor is feasible
    if (anchor && this._evalPlanLimitsFast(idx, anchor.x, anchor.y).feasible) {
      bisectFeasible(anchor.x, anchor.y, tx, ty, 10);
    }

    // 2. Radial scan from adjacent waypoints toward (tx, ty)
    const M = this.waypoints.length;
    const neighbors = [];
    if (this.loop_mode !== 'once' || idx > 0) neighbors.push(this.waypoints[(idx + M - 1) % M]);
    if (this.loop_mode !== 'once' || idx + 1 < M) neighbors.push(this.waypoints[(idx + 1) % M]);
    for (const nb of neighbors) {
      let ux = tx - nb.x, uy = ty - nb.y;
      const dist = Math.hypot(ux, uy);
      if (dist > 1e-5) { ux /= dist; uy /= dist; }
      else { ux = 0; uy = 1; }
      const radii = [0.4, 0.8, 1.2, 1.6, 2.2, 2.8, 3.5, 4.3, 5.2, 6.2];
      let firstOk = null, lastOk = null;
      for (const r of radii) {
        const [rx, ry] = clampBox(nb.x + r * ux, nb.y + r * uy);
        if (this._evalPlanLimitsFast(idx, rx, ry).feasible) {
          if (!firstOk) firstOk = [rx, ry];
          lastOk = [rx, ry];
          pushCand(rx, ry);
        }
      }
      if (firstOk) bisectFeasible(firstOk[0], firstOk[1], tx, ty, 8);
      if (lastOk && lastOk !== firstOk) bisectFeasible(lastOk[0], lastOk[1], tx, ty, 8);
    }

    // 3. Nearest feasible cells from cached feasible grid
    const fGrid = this._getFeasibleGrid(idx);
    if (fGrid && fGrid.feasiblePts.length) {
      const sorted = fGrid.feasiblePts
        .map(p => ({ p, d: Math.hypot(p[0] - tx, p[1] - ty) }))
        .sort((a, b) => a.d - b.d)
        .slice(0, 3);
      for (const item of sorted) {
        bisectFeasible(item.p[0], item.p[1], tx, ty, 8);
      }
    }

    if (cands.length) {
      let best = cands[0], bestD = Infinity;
      for (const p of cands) {
        const d = Math.hypot(p[0] - tx, p[1] - ty);
        if (d < bestD) { bestD = d; best = p; }
      }
      const rx = Math.round(best[0] * 100) / 100;
      const ry = Math.round(best[1] * 100) / 100;
      const useRound = this._evalPlanLimitsFast(idx, rx, ry).feasible;
      return {
        x: useRound ? rx : Number(best[0].toFixed(3)),
        y: useRound ? ry : Number(best[1].toFixed(3)),
        clamped: true,
        reason: direct.reason,
      };
    }

    // Fallback: least-violating point among target, anchor, and grid
    let bestPt = [tx, ty], bestV = direct.totalViol;
    if (anchor) {
      const av = this._evalPlanLimitsFast(idx, anchor.x, anchor.y).totalViol;
      if (av < bestV) { bestV = av; bestPt = [anchor.x, anchor.y]; }
    }
    return { x: bestPt[0], y: bestPt[1], clamped: true, reason: direct.reason };
  }

  projectAllWaypointsToLimits() {
    const M = this.waypoints.length;
    if (M < 2 || !this._hasAnyLimit()) return;
    this._pushUndo();
    this.simOverlay = null;
    this._feasibleCache = null;

    let pts = this.waypoints.map(w => ({ ...w }));
    const clampBox = p => {
      p.x = Math.max(1.0, Math.min(9.0, p.x));
      p.y = Math.max(-4.5, Math.min(4.5, p.y));
    };

    let cur = this._evalPlanLimitsFast(-1, 0, 0, pts);
    for (let iter = 0; iter < 40 && cur.totalViol > 1e-6; iter++) {
      const disp = Array.from({ length: M }, () => [0, 0]);
      const activeV = new Array(M).fill(false);

      for (const s of cur.segs) {
        if (s.is_return || !s.limit_violated) continue;
        const i = s.from_point, j = s.to_point;
        if (i < 0 || i >= M || j < 0 || j >= M) continue;
        activeV[i] = true; activeV[j] = true;
        const dx = pts[j].x - pts[i].x, dy = pts[j].y - pts[i].y;
        const L = Math.hypot(dx, dy);
        const ux = L > 1e-6 ? dx / L : 1, uy = L > 1e-6 ? dy / L : 0;
        const aOver = this.max_accel > 0 ? Math.max(0, Math.abs(s.a_fitted) - this.max_accel - 1e-3) : 0;
        const jOver = this.max_jerk > 0 ? Math.max(0, s.j_fitted - this.max_jerk - 1e-3) : 0;
        const vOver = this.max_speed > 0 ? Math.max(0, s.v_peak - this.max_speed - 1e-3) : 0;

        if (s.constraint === 'const_accel' && vOver > 0) {
          const ac = Math.max(0.1, Math.abs(s.a_fitted));
          const vLim2 = this.max_speed * this.max_speed;
          const lTgt = s.a_fitted >= 0
            ? Math.max(0.1, (vLim2 - s.v_start * s.v_start) / (2 * ac)) * 0.992
            : Math.max(0.1, (vLim2 - s.v_end * s.v_end) / (2 * ac)) * 0.992;
          if (L > lTgt) {
            const delta = 0.75 * (L - lTgt);
            const wi = (i === 0 && this.loop_mode !== 'loop') ? 0.15 : 0.5;
            const wj = 1 - wi;
            disp[i][0] += wi * delta * ux; disp[i][1] += wi * delta * uy;
            disp[j][0] -= wj * delta * ux; disp[j][1] -= wj * delta * uy;
          }
        } else if (aOver > 0 || jOver > 0) {
          let lNeed = L;
          if (s.j_fitted > 1e-3) {
            const sa = (this.max_accel > 0 && Math.abs(s.a_fitted) > this.max_accel) ? Math.abs(s.a_fitted) / this.max_accel : 1;
            const sj = (this.max_jerk > 0 && s.j_fitted > this.max_jerk) ? Math.sqrt(s.j_fitted / this.max_jerk) : 1;
            lNeed = L * Math.min(1.35, Math.max(sa, sj) * 1.03);
          } else {
            const aLim = Math.max(0.1, this.max_accel > 0 ? this.max_accel : this.default_accel);
            lNeed = Math.abs(s.v_end * s.v_end - s.v_start * s.v_start) / (2 * aLim) * 1.015;
            if (lNeed <= L + 1e-3) lNeed = L * 1.15;
          }
          const delta = Math.min(0.8, Math.max(0.02, 0.75 * (lNeed - L)));
          disp[i][0] -= 0.5 * delta * ux; disp[i][1] -= 0.5 * delta * uy;
          disp[j][0] += 0.5 * delta * ux; disp[j][1] += 0.5 * delta * uy;
        } else if ((s.constraint === 'auto' || s.constraint === 'spline') && vOver > 0) {
          const delta = Math.min(0.6, 0.4 * L * (s.v_peak / this.max_speed - 1));
          disp[i][0] -= 0.5 * delta * ux; disp[i][1] -= 0.5 * delta * uy;
          disp[j][0] += 0.5 * delta * ux; disp[j][1] += 0.5 * delta * uy;
        }
      }

      let accepted = false;
      for (const alpha of [1.0, 0.5, 0.25]) {
        const cand = pts.map((w, k) => {
          const copy = { ...w, x: w.x + alpha * disp[k][0], y: w.y + alpha * disp[k][1] };
          clampBox(copy);
          return copy;
        });
        const ce = this._evalPlanLimitsFast(-1, 0, 0, cand);
        if (ce.totalViol + 1e-9 < cur.totalViol) {
          pts = cand; cur = ce; accepted = true; break;
        }
      }

      if (!accepted) {
        let coordImproved = false;
        const dirs = [[1,0],[-1,0],[0,1],[0,-1],[0.7071,0.7071],[0.7071,-0.7071],[-0.7071,0.7071],[-0.7071,-0.7071]];
        for (const step of [0.35, 0.12, 0.04]) {
          for (let v = 0; v < M; v++) {
            if (!activeV[v]) continue;
            let bestV = cur.totalViol, bestX = pts[v].x, bestY = pts[v].y;
            for (const [dx, dy] of dirs) {
              const cand = pts.map((w, k) => {
                if (k !== v) return w;
                const copy = { ...w, x: w.x + step * dx, y: w.y + step * dy };
                clampBox(copy);
                return copy;
              });
              const ce = this._evalPlanLimitsFast(-1, 0, 0, cand);
              if (ce.totalViol + 1e-9 < bestV) {
                bestV = ce.totalViol; bestX = cand[v].x; bestY = cand[v].y;
              }
            }
            if (bestV + 1e-9 < cur.totalViol) {
              pts[v].x = bestX; pts[v].y = bestY;
              cur = this._evalPlanLimitsFast(-1, 0, 0, pts);
              coordImproved = true;
            }
          }
        }
        if (!coordImproved) break;
      }
    }

    this.waypoints = pts.map(w => this._mkWp({ ...w, x: Number(w.x.toFixed(2)), y: Number(w.y.toFixed(2)) }));
    this._feasibleCache = null;
    this.syncControlsFromState();
    this.render();
    if (this.autoRun) this.onChange();
  }

  _forwardSegCount() {
    if (this.waypoints.length < 2) return 0;
    return this.loop_mode === 'loop' ? this.waypoints.length : (this.waypoints.length - 1);
  }

  _bindDom() {
    const canvas = document.getElementById('c-editor');
    if (!canvas) return;

    const getWorldFromEvent = e => {
      const rect = canvas.getBoundingClientRect();
      const px = e.clientX - rect.left;
      const py = e.clientY - rect.top;
      if (!this._view) return { x: 4.5, y: 0.0, px, py };
      const { x0, x1, y0, y1, pad, pw, ph } = this._view;
      const wx = x0 + ((px - pad.l) / pw) * (x1 - x0);
      const wy = y0 + (1 - (py - pad.t) / ph) * (y1 - y0);
      return { x: wx, y: wy, px, py };
    };

    const findHit = (px, py) => {
      if (!this._view) return -1;
      let best = -1, bestD = 14;
      this.waypoints.forEach((w, idx) => {
        const sx = this._view.X(w.x);
        const sy = this._view.Y(w.y);
        const d = Math.hypot(px - sx, py - sy);
        if (d < bestD) { bestD = d; best = idx; }
      });
      return best;
    };

    const findSegHit = (px, py) => {
      if (!this._view) return -1;
      for (let i = this._lastSegLabelBoxes.length - 1; i >= 0; i--) {
        const b = this._lastSegLabelBoxes[i];
        if (px >= b.x && px <= b.x + b.w && py >= b.y && py <= b.y + b.h) {
          return b.segIdx;
        }
      }
      const nFwd = this._forwardSegCount();
      let best = -1, bestD = 14;
      for (let sIdx = 0; sIdx < nFwd; sIdx++) {
        const segObj = this._lastPreviewSegMap.get(sIdx);
        const pts = segObj ? segObj.pts : null;
        if (!pts || pts.length < 2) continue;
        for (let i = 1; i < pts.length; i++) {
          const ax = this._view.X(pts[i - 1].x), ay = this._view.Y(pts[i - 1].y);
          const bx = this._view.X(pts[i].x), by = this._view.Y(pts[i].y);
          const dx = bx - ax, dy = by - ay;
          const len2 = dx * dx + dy * dy;
          const t = len2 > 1e-6 ? Math.max(0, Math.min(1, ((px - ax) * dx + (py - ay) * dy) / len2)) : 0;
          const d = Math.hypot(px - (ax + t * dx), py - (ay + t * dy));
          if (d < bestD) { bestD = d; best = sIdx; }
        }
      }
      return best;
    };

    canvas.addEventListener('contextmenu', e => e.preventDefault());

    canvas.addEventListener('dblclick', e => {
      const { px, py } = getWorldFromEvent(e);
      if (findHit(px, py) === 0) {
        this.toggleClosedLoop();
      }
    });

    canvas.addEventListener('mousedown', e => {
      const { x, y, px, py } = getWorldFromEvent(e);
      const hit = findHit(px, py);
      if (e.button === 2) {
        if (hit >= 0 && this.waypoints.length > 2) {
          this._pushUndo();
          this.waypoints.splice(hit, 1);
          this.selectedIdx = Math.min(this.selectedIdx, this.waypoints.length - 1);
          this.selectedSegIdx = Math.min(this.selectedSegIdx, Math.max(0, this._forwardSegCount() - 1));
          this.syncControlsFromState();
          this.render();
          if (this.autoRun) this.onChange();
        }
        return;
      }
      if (e.button !== 0) return;

      if (hit >= 0) {
        this._pushUndo();
        this.selectedIdx = hit;
        if (hit < this._forwardSegCount()) this.selectedSegIdx = hit;
        this.dragIdx = hit;
        this.dragMoved = false;
        this.snapCloseActive = false;
        this._dragAnchor = { x: this.waypoints[hit].x, y: this.waypoints[hit].y };
        this._dragGhost = null;
        this.syncControlsFromState();
        this.render();
        return;
      }

      if (!e.shiftKey) {
        const segHit = findSegHit(px, py);
        if (segHit >= 0) {
          this.selectSegment(segHit);
          return;
        }
      }

      if (this._view && px >= this._view.pad.l && px <= this._view.pad.l + this._view.pw &&
          py >= this._view.pad.t && py <= this._view.pad.t + this._view.ph) {
        this._pushUndo();
        const snap = !e.shiftKey;
        const rawX = Math.max(1.0, Math.min(9.0, snap ? Math.round(x * 10) / 10 : Number(x.toFixed(2))));
        const rawY = Math.max(-4.5, Math.min(4.5, snap ? Math.round(y * 10) / 10 : Number(y.toFixed(2))));
        const insertPos = Math.min(this.waypoints.length, this.selectedIdx + 1);
        this.waypoints.splice(insertPos, 0, this._mkWp({ x: rawX, y: rawY }));
        if (this.constrain_positions && this._hasAnyLimit()) {
          const cl = this._clampPointToLimits(insertPos, rawX, rawY, null);
          this.waypoints[insertPos].x = cl.x;
          this.waypoints[insertPos].y = cl.y;
        }
        this._feasibleCache = null;
        this.selectedIdx = insertPos;
        this.selectedSegIdx = Math.min(insertPos, Math.max(0, this._forwardSegCount() - 1));
        this.syncControlsFromState();
        this.render();
        if (this.autoRun) this.onChange();
      }
    });

    canvas.addEventListener('mousemove', e => {
      const { x, y, px, py } = getWorldFromEvent(e);
      const curEl = document.getElementById('ed-cursor');

      if (this.dragIdx >= 0) {
        const snap = !e.shiftKey;
        let nx = Math.max(1.0, Math.min(9.0, snap ? Math.round(x * 10) / 10 : Number(x.toFixed(2))));
        let ny = Math.max(-4.5, Math.min(4.5, snap ? Math.round(y * 10) / 10 : Number(y.toFixed(2))));
        let wantSnapClose = false;
        if (this.dragIdx === this.waypoints.length - 1 && this.waypoints.length >= 4 && this.loop_mode !== 'loop' && this._view) {
          const p0 = this.waypoints[0];
          const dP0 = Math.hypot(px - this._view.X(p0.x), py - this._view.Y(p0.y));
          if (dP0 < 16) {
            wantSnapClose = true;
            nx = p0.x;
            ny = p0.y;
          }
        }
        const snapChanged = wantSnapClose !== this.snapCloseActive;
        this.snapCloseActive = wantSnapClose;

        let clampedGhost = null;
        if (!wantSnapClose && this.constrain_positions && this._hasAnyLimit()) {
          const cl = this._clampPointToLimits(this.dragIdx, nx, ny, this._dragAnchor);
          if (cl.clamped) clampedGhost = { x: nx, y: ny, reason: cl.reason };
          nx = cl.x;
          ny = cl.y;
        }
        this._dragGhost = clampedGhost;

        const wp = this.waypoints[this.dragIdx];
        if (snapChanged || clampedGhost || Math.abs(wp.x - nx) > 1e-4 || Math.abs(wp.y - ny) > 1e-4) {
          wp.x = nx;
          wp.y = ny;
          this._dragAnchor = { x: wp.x, y: wp.y };
          this.dragMoved = true;
          this.simOverlay = null;
          this.syncWaypointInputs();
          this.render();
        }
        if (curEl) {
          if (this.snapCloseActive) {
            curEl.textContent = `松手头尾相接闭合 (合并P${this.dragIdx}到P0)`;
          } else if (this._dragGhost) {
            curEl.textContent = `受物理约束限制 (${this._dragGhost.reason || '已锁定最近可行位置'})`;
          } else {
            curEl.textContent = `光标: x=${x.toFixed(2)}m, y=${y.toFixed(2)}m`;
          }
        }
        return;
      }

      const hit = findHit(px, py);
      const segHit = hit < 0 ? findSegHit(px, py) : -1;
      canvas.style.cursor = hit >= 0 ? 'grab' : (segHit >= 0 ? 'pointer' : 'crosshair');
      if (curEl) {
        if (segHit >= 0) {
          const toIdx = (segHit + 1) % this.waypoints.length;
          const isClosing = this.loop_mode === 'loop' && segHit === this.waypoints.length - 1;
          curEl.textContent = `点击选中 S${segHit} (P${segHit}→P${toIdx})${isClosing ? ' [头尾闭合段]' : ''}`;
        } else if (hit === 0) {
          curEl.textContent = `P0 (${x.toFixed(2)}, ${y.toFixed(2)}) · 双击切换头尾相接`;
        } else if (hit >= 0) {
          const tailTip = (hit === this.waypoints.length - 1 && this.waypoints.length >= 4 && this.loop_mode !== 'loop')
            ? ' (拖至P0可头尾相接)' : '';
          curEl.textContent = `P${hit}${tailTip} · 右键删除`;
        } else {
          curEl.textContent = `光标: x=${x.toFixed(2)}m, y=${y.toFixed(2)}m`;
        }
      }
      if (hit !== this.hoverIdx || segHit !== this.hoverSegIdx) {
        this.hoverIdx = hit;
        this.hoverSegIdx = segHit;
        this.render();
      }
    });

    window.addEventListener('mouseup', () => {
      if (this.dragIdx >= 0) {
        if (this.snapCloseActive && this.waypoints.length >= 4) {
          this.waypoints.pop();
          this.loop_mode = 'loop';
          this.selectedIdx = this.waypoints.length - 1;
          this.selectedSegIdx = this.waypoints.length - 1;
          this.snapCloseActive = false;
          this.dragIdx = -1;
          this.dragMoved = false;
          this._dragAnchor = null;
          this._dragGhost = null;
          this._feasibleCache = null;
          this.simOverlay = null;
          canvas.style.cursor = 'crosshair';
          this.syncControlsFromState();
          this.render();
          if (this.autoRun) this.onChange();
          return;
        }
        const hadGhost = Boolean(this._dragGhost);
        const moved = this.dragMoved;
        this.snapCloseActive = false;
        this.dragIdx = -1;
        this.dragMoved = false;
        this._dragAnchor = null;
        this._dragGhost = null;
        this._feasibleCache = null;
        canvas.style.cursor = this.hoverIdx >= 0 ? 'grab' : (this.hoverSegIdx >= 0 ? 'pointer' : 'crosshair');
        if (hadGhost) this.render();
        if (moved && this.autoRun) this.onChange();
      }
    });

    canvas.addEventListener('mouseleave', () => {
      if (this.hoverIdx >= 0 || this.hoverSegIdx >= 0) {
        this.hoverIdx = -1;
        this.hoverSegIdx = -1;
        this.render();
      }
    });

    const bindNum = (id, fn) => {
      const el = document.getElementById(id);
      if (!el) return;
      el.addEventListener('change', () => {
        this._pushUndo();
        this.simOverlay = null;
        this._feasibleCache = null;
        fn(el.value);
        this.syncControlsFromState();
        this.render();
        if (this.autoRun) this.onChange();
      });
    };

    bindNum('ed-mode', v => { this.mode = v; });
    bindNum('ed-def-speed', v => { this.default_speed = Math.max(0.1, parseFloat(v) || 2.5); });
    bindNum('ed-def-accel', v => { this.default_accel = Math.max(0.1, parseFloat(v) || 4.0); });
    bindNum('ed-def-spin', v => { this.default_spin = parseFloat(v) || 0.0; });
    bindNum('ed-duration', v => { this.duration = Math.max(2.0, parseFloat(v) || 12.0); });
    bindNum('ed-eval-start', v => { this.eval_start = Math.max(0.0, parseFloat(v) || 2.0); });

    const parseOptPos = v => {
      const t = String(v).trim();
      if (t === '') return null;
      const n = parseFloat(t);
      return (!isNaN(n) && n > 0) ? n : null;
    };
    bindNum('ed-max-speed', v => { this.max_speed = parseOptPos(v); });
    bindNum('ed-max-accel', v => { this.max_accel = parseOptPos(v); });
    bindNum('ed-max-jerk', v => { this.max_jerk = parseOptPos(v); });

    const cPosEl = document.getElementById('ed-constrain-pos');
    if (cPosEl) cPosEl.addEventListener('change', e => {
      this._pushUndo();
      this.simOverlay = null;
      this.constrain_positions = e.target.checked;
      this._feasibleCache = null;
      this.syncControlsFromState();
      this.render();
      if (this.autoRun) this.onChange();
    });
    const showFeasEl = document.getElementById('ed-show-feasible');
    if (showFeasEl) showFeasEl.addEventListener('change', e => {
      this.showFeasibleZone = e.target.checked;
      this.render();
    });

    bindNum('wp-x', v => {
      const wp = this.waypoints[this.selectedIdx];
      const nx = Math.max(0.5, Math.min(20, parseFloat(v) || 4.5));
      if (this.constrain_positions && this._hasAnyLimit()) {
        const cl = this._clampPointToLimits(this.selectedIdx, nx, wp.y, { x: wp.x, y: wp.y });
        wp.x = cl.x; wp.y = cl.y;
      } else {
        wp.x = nx;
      }
    });
    bindNum('wp-y', v => {
      const wp = this.waypoints[this.selectedIdx];
      const ny = Math.max(-10, Math.min(10, parseFloat(v) || 0.0));
      if (this.constrain_positions && this._hasAnyLimit()) {
        const cl = this._clampPointToLimits(this.selectedIdx, wp.x, ny, { x: wp.x, y: wp.y });
        wp.x = cl.x; wp.y = cl.y;
      } else {
        wp.y = ny;
      }
    });
    bindNum('wp-z', v => { this.waypoints[this.selectedIdx].z = Math.max(-1, Math.min(3, parseFloat(v) || 0.2)); });
    bindNum('wp-dwell', v => { this.waypoints[this.selectedIdx].dwell = Math.max(0, parseFloat(v) || 0); });

    bindNum('wp-speed', v => {
      const w = this.waypoints[this.selectedSegIdx];
      if (!w) return;
      const n = parseFloat(v);
      w.speed = (!isNaN(n) && n > 0) ? n : -1;
    });
    bindNum('wp-accel', v => {
      const w = this.waypoints[this.selectedSegIdx];
      if (!w) return;
      const n = parseFloat(v);
      w.accel = (!isNaN(n) && n > 0) ? n : -1;
    });
    bindNum('seg-spin', v => {
      const w = this.waypoints[this.selectedSegIdx];
      if (!w) return;
      const t = String(v).trim();
      if (t === '') w.spin_rate = null;
      else {
        const n = parseFloat(t);
        w.spin_rate = isNaN(n) ? null : n;
      }
    });

    const wpSelEl = document.getElementById('ed-wp-select');
    if (wpSelEl) wpSelEl.addEventListener('change', e => this.selectWaypoint(parseInt(e.target.value, 10)));
    const segSelEl = document.getElementById('ed-seg-select');
    if (segSelEl) segSelEl.addEventListener('change', e => this.selectSegment(parseInt(e.target.value, 10)));
    const retEl = document.getElementById('ed-show-return');
    if (retEl) retEl.addEventListener('change', e => {
      this.showReturnSegs = e.target.checked;
      this._renderSegmentTable(this._lastFittedSegs);
    });

    bindNum('seg-type', v => {
      const w = this.waypoints[this.selectedSegIdx];
      if (!w) return;
      w.seg_type = v;
      if (v === 'const_vel' && !(w.target_speed > 0)) w.target_speed = this.default_speed;
      if (v === 'const_accel' && (w.target_accel === null || w.target_accel === undefined)) w.target_accel = this.default_accel;
      if (v === 'burst_stop') {
        if (!(w.target_speed > 0)) w.target_speed = this.default_speed;
        if (w.target_accel === null || w.target_accel === undefined || Math.abs(w.target_accel) < 1e-6) {
          w.target_accel = this.default_accel;
        }
      }
    });
    bindNum('seg-speed', v => {
      const w = this.waypoints[this.selectedSegIdx];
      if (!w) return;
      const n = parseFloat(v);
      w.target_speed = (!isNaN(n) && n > 0) ? n : null;
    });
    bindNum('seg-accel', v => {
      const w = this.waypoints[this.selectedSegIdx];
      if (!w) return;
      const t = String(v).trim();
      if (t === '') w.target_accel = null;
      else {
        const n = parseFloat(t);
        w.target_accel = isNaN(n) ? null : n;
      }
    });

    const autoEl = document.getElementById('ed-auto-run');
    if (autoEl) autoEl.addEventListener('change', e => { this.autoRun = e.target.checked; });
    const ovEl = document.getElementById('ed-overlay');
    if (ovEl) ovEl.addEventListener('change', e => { this.showFilterOverlay = e.target.checked; this.render(); });
  }

  applyDefaultsToAll() {
    this._pushUndo();
    this.simOverlay = null;
    this.waypoints.forEach(w => {
      w.speed = -1;
      w.accel = -1;
      w.spin_rate = null;
    });
    this.syncControlsFromState();
    this.render();
    if (this.autoRun) this.onChange();
  }

  resetAllConstraints() {
    this._pushUndo();
    this.simOverlay = null;
    this.waypoints.forEach(w => {
      w.seg_type = 'auto';
      w.target_speed = null;
      w.target_accel = null;
    });
    this.syncControlsFromState();
    this.render();
    if (this.autoRun) this.onChange();
  }

  setLoopMode(mode) {
    if (!['once', 'pingpong', 'loop'].includes(mode) || this.loop_mode === mode) return;
    this._pushUndo();
    this.simOverlay = null;
    this.loop_mode = mode;
    this.selectedSegIdx = Math.min(this.selectedSegIdx, Math.max(0, this._forwardSegCount() - 1));
    this.syncControlsFromState();
    this.render();
    if (this.autoRun) this.onChange();
  }

  toggleClosedLoop() {
    this._pushUndo();
    this.simOverlay = null;
    if (this.loop_mode === 'loop') {
      this.loop_mode = 'pingpong';
      this.selectedSegIdx = Math.min(this.selectedSegIdx, Math.max(0, this._forwardSegCount() - 1));
    } else {
      this.loop_mode = 'loop';
      if (this.waypoints.length >= 2) {
        this.selectedIdx = this.waypoints.length - 1;
        this.selectedSegIdx = this.waypoints.length - 1;
      }
    }
    this.syncControlsFromState();
    this.render();
    if (this.autoRun) this.onChange();
  }

  switchToProfileMode() {
    if (this.mode === 'profile') return;
    this._pushUndo();
    this.simOverlay = null;
    this.mode = 'profile';
    this.syncControlsFromState();
    this.render();
    if (this.autoRun) this.onChange();
  }

  selectWaypoint(idx) {
    if (isNaN(idx) || idx < 0 || idx >= this.waypoints.length) return;
    this.selectedIdx = idx;
    const nFwd = this._forwardSegCount();
    if (nFwd > 0) this.selectedSegIdx = Math.min(idx, nFwd - 1);
    this.syncControlsFromState();
    this.render();
  }

  stepWaypoint(delta) {
    const n = this.waypoints.length;
    if (!n) return;
    this.selectWaypoint((this.selectedIdx + delta + n) % n);
  }

  selectSegment(sIdx) {
    const nFwd = this._forwardSegCount();
    if (isNaN(sIdx) || sIdx < 0 || sIdx >= nFwd) return;
    this.selectedSegIdx = sIdx;
    this.selectedIdx = sIdx;
    this.syncControlsFromState();
    this.render();
    const activeRow = document.querySelector('#ed-seg-table tbody tr.seg-active');
    if (activeRow) activeRow.scrollIntoView({ block: 'nearest' });
  }

  stepSegment(delta) {
    const nFwd = this._forwardSegCount();
    if (!nFwd) return;
    this.selectSegment((this.selectedSegIdx + delta + nFwd) % nFwd);
  }

  insertMidpointOnSelectedSegment() {
    const M = this.waypoints.length;
    if (M < 2) return;
    this._pushUndo();
    this.simOverlay = null;
    const nFwd = this._forwardSegCount();
    const sIdx = Math.max(0, Math.min(this.selectedSegIdx, nFwd - 1));
    const a = this.waypoints[sIdx];
    const b = this.waypoints[(sIdx + 1) % M];
    const nw = this._mkWp({
      x: Number(((a.x + b.x) * 0.5).toFixed(2)),
      y: Number(((a.y + b.y) * 0.5).toFixed(2)),
      z: Number(((a.z + b.z) * 0.5).toFixed(2)),
      seg_type: a.seg_type === 'const_vel' ? 'const_vel' : 'auto',
      target_speed: a.seg_type === 'const_vel' ? a.target_speed : null,
    });
    const insertPos = sIdx + 1;
    this.waypoints.splice(insertPos, 0, nw);
    this.selectedIdx = insertPos;
    this.selectedSegIdx = Math.min(insertPos, Math.max(0, this._forwardSegCount() - 1));
    this.syncControlsFromState();
    this.render();
    if (this.autoRun) this.onChange();
  }

  moveSelected(delta) {
    const nxt = this.selectedIdx + delta;
    if (nxt < 0 || nxt >= this.waypoints.length) return;
    this._pushUndo();
    this.simOverlay = null;
    const tmp = this.waypoints[this.selectedIdx];
    this.waypoints[this.selectedIdx] = this.waypoints[nxt];
    this.waypoints[nxt] = tmp;
    this.selectedIdx = nxt;
    this.syncControlsFromState();
    this.render();
    if (this.autoRun) this.onChange();
  }

  insertAfterSelected() {
    this._pushUndo();
    this.simOverlay = null;
    const a = this.waypoints[this.selectedIdx];
    const b = this.waypoints[(this.selectedIdx + 1) % this.waypoints.length];
    const nw = this._mkWp({
      x: Number(((a.x + b.x) * 0.5).toFixed(2)),
      y: Number(((a.y + b.y) * 0.5).toFixed(2)),
      z: a.z,
    });
    this.waypoints.splice(this.selectedIdx + 1, 0, nw);
    this.selectedIdx += 1;
    this.selectedSegIdx = Math.min(this.selectedIdx, Math.max(0, this._forwardSegCount() - 1));
    this.syncControlsFromState();
    this.render();
    if (this.autoRun) this.onChange();
  }

  deleteSelected() {
    if (this.waypoints.length <= 2) return;
    this._pushUndo();
    this.simOverlay = null;
    this.waypoints.splice(this.selectedIdx, 1);
    this.selectedIdx = Math.min(this.selectedIdx, this.waypoints.length - 1);
    this.selectedSegIdx = Math.min(this.selectedSegIdx, Math.max(0, this._forwardSegCount() - 1));
    this.syncControlsFromState();
    this.render();
    if (this.autoRun) this.onChange();
  }

  syncWaypointInputs() {
    const w = this.waypoints[this.selectedIdx];
    if (!w) return;
    const set = (id, v) => { const el = document.getElementById(id); if (el) el.value = v; };
    const titleEl = document.getElementById('ed-wp-title');
    if (titleEl) titleEl.textContent = `P${this.selectedIdx} (${this.selectedIdx + 1}/${this.waypoints.length})`;

    const wpSel = document.getElementById('ed-wp-select');
    if (wpSel) {
      wpSel.innerHTML = '';
      this.waypoints.forEach((pt, idx) => {
        const opt = document.createElement('option');
        opt.value = String(idx);
        opt.textContent = `P${idx} (${pt.x.toFixed(1)}, ${pt.y.toFixed(1)})`;
        if (idx === this.selectedIdx) opt.selected = true;
        wpSel.appendChild(opt);
      });
    }

    set('wp-x', w.x.toFixed(2));
    set('wp-y', w.y.toFixed(2));
    set('wp-z', w.z.toFixed(2));
    set('wp-dwell', w.dwell.toFixed(2));
  }

  _renderSegmentChipsAndInfo(segSummaries) {
    const nFwd = this._forwardSegCount();
    const M = this.waypoints.length;
    const sIdx = this.selectedSegIdx;
    const isClosed = this.loop_mode === 'loop';
    const typeShort = { auto: '自', const_vel: '速', const_accel: '加', burst_stop: '停' };

    const chipsEl = document.getElementById('ed-seg-chips');
    if (chipsEl) {
      chipsEl.innerHTML = '';
      for (let k = 0; k < nFwd; k++) {
        const w = this.waypoints[k];
        const isClosing = isClosed && k === M - 1;
        const fs = Array.isArray(segSummaries)
          ? segSummaries.find(r => r.segment_index === k && !r.is_return)
          : null;
        const btn = document.createElement('button');
        btn.type = 'button';
        let cls = 'seg-chip';
        if (k === sIdx) cls += ' active';
        if (isClosing) cls += ' closing';
        if (fs && (fs.limit_violated || (this.mode === 'profile' && fs.adjusted))) {
          cls += ' warn';
        } else if (this.mode === 'profile' && (w.seg_type || 'auto') !== 'auto') {
          cls += ' fixed';
        }
        btn.className = cls;
        const prefix = isClosing ? '🔗' : '';
        const suffix = this.mode === 'profile' ? `·${typeShort[w.seg_type || 'auto'] || '自'}` : '';
        btn.textContent = `${prefix}S${k}${suffix}`;
        const toIdx = (k + 1) % M;
        btn.title = `S${k} (P${k}→P${toIdx})${isClosing ? ' [头尾闭合段]' : ''}`;
        btn.addEventListener('click', () => this.selectSegment(k));
        chipsEl.appendChild(btn);
      }
    }

    const infoEl = document.getElementById('ed-seg-basic-info');
    if (infoEl && this.mode !== 'profile') {
      const fs = Array.isArray(segSummaries)
        ? segSummaries.find(r => r.segment_index === sIdx && !r.is_return)
        : null;
      if (fs) {
        infoEl.textContent = `长度 ${Number(fs.length).toFixed(2)}m · 单程时长 ${Number(fs.duration).toFixed(2)}s · 峰值速度 ${Number(fs.v_peak).toFixed(2)} m/s`;
      } else {
        infoEl.textContent = '长度 -- · 单程时长 --';
      }
    }
  }

  syncSegmentInputs(segSummaries = null) {
    const M = this.waypoints.length;
    const nFwd = this._forwardSegCount();
    if (this.selectedSegIdx >= nFwd) this.selectedSegIdx = Math.max(0, nFwd - 1);
    const sIdx = this.selectedSegIdx;
    const w = this.waypoints[sIdx];
    if (!w) return;

    const isProfile = this.mode === 'profile';
    const isClosed = this.loop_mode === 'loop';
    const toIdx = (sIdx + 1) % M;
    const isClosing = isClosed && sIdx === M - 1;

    const titleEl = document.getElementById('ed-seg-title');
    if (titleEl) {
      titleEl.textContent = `S${sIdx} (P${sIdx}→P${toIdx})${isClosing ? ' · 头尾闭合' : ''}`;
    }

    const segSel = document.getElementById('ed-seg-select');
    if (segSel) {
      segSel.innerHTML = '';
      const typeLabel = { auto: '自动', const_vel: '定速', const_accel: '定加', burst_stop: '急停' };
      for (let k = 0; k < nFwd; k++) {
        const wk = this.waypoints[k];
        const nxt = (k + 1) % M;
        const closingTag = (isClosed && k === M - 1) ? ' 🔗闭合' : '';
        const stTag = isProfile ? ` [${typeLabel[wk.seg_type || 'auto'] || '自动'}]` : '';
        const opt = document.createElement('option');
        opt.value = String(k);
        opt.textContent = `S${k}: P${k}→P${nxt}${closingTag}${stTag}`;
        if (k === sIdx) opt.selected = true;
        segSel.appendChild(opt);
      }
    }

    const btnReset = document.getElementById('btn-reset-constraints');
    const btnSwitchProf = document.getElementById('btn-switch-profile');
    if (btnReset) btnReset.style.display = isProfile ? 'inline-block' : 'none';
    if (btnSwitchProf) btnSwitchProf.style.display = isProfile ? 'none' : 'inline-block';

    const profFields = document.getElementById('seg-profile-fields');
    const basicFields = document.getElementById('seg-basic-fields');
    const profTableBox = document.getElementById('ed-profile-table-box');
    const lblWpAccel = document.getElementById('lbl-wp-accel');
    const lblShowRet = document.getElementById('lbl-show-return');
    const chkShowRet = document.getElementById('ed-show-return');

    if (profFields) profFields.style.display = isProfile ? 'grid' : 'none';
    if (basicFields) basicFields.style.display = isProfile ? 'none' : 'block';
    if (profTableBox) profTableBox.style.display = isProfile ? 'block' : 'none';
    if (lblWpAccel) lblWpAccel.style.display = this.mode === 'trapezoid' ? 'flex' : 'none';
    if (lblShowRet) lblShowRet.style.display = (isProfile && this.loop_mode === 'pingpong') ? 'flex' : 'none';
    if (chkShowRet) chkShowRet.checked = this.showReturnSegs;

    const set = (id, v) => { const el = document.getElementById(id); if (el) el.value = v; };
    set('seg-spin', w.spin_rate !== null && w.spin_rate !== undefined ? w.spin_rate : '');
    set('wp-speed', w.speed > 0 ? w.speed : '');
    set('wp-accel', w.accel > 0 ? w.accel : '');

    if (isProfile) {
      const st = w.seg_type || 'auto';
      set('seg-type', st);
      const lblSpd = document.getElementById('lbl-seg-speed');
      const lblAcc = document.getElementById('lbl-seg-accel');
      if (lblSpd) lblSpd.style.display = (st === 'const_vel' || st === 'burst_stop') ? 'flex' : 'none';
      if (lblAcc) lblAcc.style.display = (st === 'const_accel' || st === 'burst_stop') ? 'flex' : 'none';
      set('seg-speed', (w.target_speed !== null && w.target_speed !== undefined && w.target_speed > 0) ? w.target_speed : '');
      set('seg-accel', (w.target_accel !== null && w.target_accel !== undefined) ? w.target_accel : '');
    }

    this._renderSegmentChipsAndInfo(segSummaries ?? this._lastFittedSegs);
  }

  syncControlsFromState() {
    this._feasibleCache = null;
    const set = (id, v) => { const el = document.getElementById(id); if (el) el.value = v; };
    set('ed-mode', this.mode);
    set('ed-def-speed', this.default_speed);
    set('ed-def-accel', this.default_accel);
    set('ed-def-spin', this.default_spin);
    set('ed-duration', this.duration);
    set('ed-eval-start', this.eval_start);

    const cPosEl = document.getElementById('ed-constrain-pos');
    if (cPosEl) cPosEl.checked = Boolean(this.constrain_positions);
    const showFeasEl = document.getElementById('ed-show-feasible');
    if (showFeasEl) showFeasEl.checked = Boolean(this.showFeasibleZone);
    set('ed-max-speed', (this.max_speed !== null && this.max_speed > 0) ? this.max_speed : '');
    set('ed-max-accel', (this.max_accel !== null && this.max_accel > 0) ? this.max_accel : '');
    set('ed-max-jerk', (this.max_jerk !== null && this.max_jerk > 0) ? this.max_jerk : '');

    document.querySelectorAll('#ed-loop-group .link-btn').forEach(btn => {
      const lm = btn.dataset.loop;
      btn.classList.toggle('active', lm === this.loop_mode);
      btn.classList.toggle('loop-active', lm === 'loop' && this.loop_mode === 'loop');
    });
    const quickClose = document.getElementById('btn-quick-close');
    if (quickClose) {
      const isLoop = this.loop_mode === 'loop';
      quickClose.classList.toggle('is-closed', isLoop);
      quickClose.textContent = isLoop ? '🔗 已头尾相接' : '🔗 头尾相接';
    }

    this.syncWaypointInputs();
    this.syncSegmentInputs();
    this._updateLimitStatusBadge();
  }

  _updateLimitStatusBadge() {
    const el = document.getElementById('ed-limit-status');
    if (!el) return;
    if (!this._hasAnyLimit()) {
      el.className = 'limit-badge off';
      el.textContent = '未设置上限';
      return;
    }
    const ev = this._evalPlanLimitsFast();
    if (!this.constrain_positions && ev.feasible) {
      el.className = 'limit-badge ok';
      el.textContent = `未锁点 · 满足 (${ev.peakA.toFixed(1)}m/s²)`;
    } else if (!this.constrain_positions) {
      el.className = 'limit-badge warn';
      el.textContent = `未锁点 · ⚠️ ${ev.reason}`;
    } else if (ev.feasible) {
      el.className = 'limit-badge ok';
      el.textContent = `✅ 满足约束 (v=${ev.peakV.toFixed(1)}, a=${ev.peakA.toFixed(1)})`;
    } else {
      el.className = 'limit-badge warn';
      el.textContent = `⚠️ 超限: ${ev.reason}`;
    }
  }

  _emitTrapBlocks(p0, ux, uy, L, vm, am, segIdx, outBlocks) {
    const dTri = (vm * vm) / am;
    if (L >= dTri) {
      const ta = vm / am, tc = (L - dTri) / vm;
      outBlocks.push({ segIdx, p0: [p0[0], p0[1]], v0: [0, 0], a0: [am * ux, am * uy], j: [0, 0], T: ta });
      const p1 = [p0[0] + 0.5 * am * ux * ta * ta, p0[1] + 0.5 * am * uy * ta * ta];
      if (tc > 1e-6) {
        outBlocks.push({ segIdx, p0: p1, v0: [vm * ux, vm * uy], a0: [0, 0], j: [0, 0], T: tc });
      }
      const p2 = [p1[0] + vm * ux * tc, p1[1] + vm * uy * tc];
      outBlocks.push({ segIdx, p0: p2, v0: [vm * ux, vm * uy], a0: [-am * ux, -am * uy], j: [0, 0], T: ta });
      return { dur: 2 * ta + Math.max(0, tc), vp: vm };
    }
    const ta = Math.sqrt(L / am);
    const vp = am * ta;
    outBlocks.push({ segIdx, p0: [p0[0], p0[1]], v0: [0, 0], a0: [am * ux, am * uy], j: [0, 0], T: ta });
    outBlocks.push({
      segIdx,
      p0: [p0[0] + 0.5 * L * ux, p0[1] + 0.5 * L * uy],
      v0: [vp * ux, vp * uy],
      a0: [-am * ux, -am * uy],
      j: [0, 0],
      T: ta,
    });
    return { dur: 2 * ta, vp };
  }

  // 与 C++ buildProfilePlan 一致的前端实时求解预览
  _solveProfilePreview(ptsOverride = null, emitBlocks = true) {
    const wps = ptsOverride || this.waypoints;
    const M = wps.length;
    const closed = this.loop_mode !== 'once';
    const segs = [];
    if (this.loop_mode === 'pingpong') {
      for (let k = 0; k + 1 < M; k++) {
        const a = wps[k], b = wps[k + 1];
        segs.push({
          from_point: k, to_point: k + 1, is_return: false,
          p0: [a.x, a.y], p1: [b.x, b.y], dwell: a.dwell,
          speed_hint: a.speed, accel_hint: a.accel,
          seg_type: a.seg_type || 'auto',
          target_speed: a.target_speed,
          has_target_accel: a.target_accel !== null && a.target_accel !== undefined,
          target_accel: a.target_accel ?? 0,
        });
      }
      for (let j = 0; j + 1 < M; j++) {
        const r = M - 2 - j;
        const f = wps[r], dep = wps[r + 1], dst = wps[r];
        const hasTa = f.target_accel !== null && f.target_accel !== undefined;
        segs.push({
          from_point: r + 1, to_point: r, is_return: true,
          p0: [dep.x, dep.y], p1: [dst.x, dst.y], dwell: dep.dwell,
          speed_hint: f.speed, accel_hint: f.accel,
          seg_type: f.seg_type || 'auto',
          target_speed: f.target_speed,
          has_target_accel: hasTa,
          target_accel: hasTa ? -f.target_accel : 0,
        });
      }
    } else {
      const S = closed ? M : M - 1;
      for (let k = 0; k < S; k++) {
        const nxt = (k + 1) % M;
        const a = wps[k], b = wps[nxt];
        segs.push({
          from_point: k, to_point: nxt, is_return: false,
          p0: [a.x, a.y], p1: [b.x, b.y], dwell: a.dwell,
          speed_hint: a.speed, accel_hint: a.accel,
          seg_type: a.seg_type || 'auto',
          target_speed: a.target_speed,
          has_target_accel: a.target_accel !== null && a.target_accel !== undefined,
          target_accel: a.target_accel ?? 0,
        });
      }
    }

    const S = segs.length;
    const N = closed ? S : S + 1;
    for (const s of segs) {
      const dx = s.p1[0] - s.p0[0], dy = s.p1[1] - s.p0[1];
      s.L = Math.hypot(dx, dy);
      s.u = s.L >= 1e-6 ? [dx / s.L, dy / s.L] : [1, 0];
    }

    const nodeDwell = new Array(N).fill(0);
    for (let k = 0; k < S; k++) nodeDwell[k] = segs[k].dwell;
    if (!closed) nodeDwell[N - 1] = wps[M - 1].dwell;

    const pinned = new Array(N).fill(false);
    const preferred = new Array(N).fill(false);
    const vNode = new Array(N).fill(-1);

    for (let k = 0; k < N; k++) {
      if (nodeDwell[k] > 1e-6) pinned[k] = true;
      if (!closed && (k === 0 || k === N - 1)) pinned[k] = true;
      if (this.loop_mode === 'pingpong' && (k === 0 || k === M - 1)) pinned[k] = true;
      const hasOut = closed || k < S, hasIn = closed || k > 0;
      const outS = k, inS = (k + S - 1) % S;
      if (hasOut && (segs[outS].seg_type === 'burst_stop' || segs[outS].L < 1e-6)) pinned[k] = true;
      if (hasIn && (segs[inS].seg_type === 'burst_stop' || segs[inS].L < 1e-6)) pinned[k] = true;
      if (hasIn && hasOut && segs[inS].L >= 1e-6 && segs[outS].L >= 1e-6) {
        const dot = segs[inS].u[0] * segs[outS].u[0] + segs[inS].u[1] * segs[outS].u[1];
        if (dot < -0.99) pinned[k] = true;
        else if (segs[inS].seg_type !== 'auto' && segs[outS].seg_type !== 'auto' && dot < 0.9999) pinned[k] = true;
      }
      if (pinned[k]) vNode[k] = 0;
    }

    const cvTarget = s => Math.max(0.1, (s.target_speed > 0 ? s.target_speed : (s.speed_hint > 0 ? s.speed_hint : this.default_speed)));
    for (let k = 0; k < S; k++) {
      if (segs[k].seg_type !== 'const_vel' || segs[k].L < 1e-6) continue;
      const vc = cvTarget(segs[k]);
      const ns = k, ne = (k + 1) % N;
      if (!pinned[ns]) { vNode[ns] = vc; preferred[ns] = true; }
      if (!pinned[ne]) { vNode[ne] = vc; preferred[ne] = true; }
    }

    const propagateConstAccel = () => {
      for (let iter = 0; iter < 3; iter++) {
        for (let k = 0; k < S; k++) {
          if (segs[k].seg_type !== 'const_accel' || segs[k].L < 1e-6) continue;
          const ac = segs[k].has_target_accel ? segs[k].target_accel : this.default_accel;
          const ns = k, ne = (k + 1) % N;
          if (vNode[ns] >= 0 && !pinned[ne] && !preferred[ne]) {
            const v2 = vNode[ns] * vNode[ns] + 2 * ac * segs[k].L;
            if (v2 >= 0) vNode[ne] = Math.sqrt(v2);
          }
        }
        for (let k = S - 1; k >= 0; k--) {
          if (segs[k].seg_type !== 'const_accel' || segs[k].L < 1e-6) continue;
          const ac = segs[k].has_target_accel ? segs[k].target_accel : this.default_accel;
          const ns = k, ne = (k + 1) % N;
          if (vNode[ne] >= 0 && !pinned[ns] && !preferred[ns]) {
            const v2 = vNode[ne] * vNode[ne] - 2 * ac * segs[k].L;
            if (v2 >= 0) vNode[ns] = Math.sqrt(v2);
          }
        }
      }
    };
    propagateConstAccel();

    for (let k = 0; k < S; k++) {
      if (segs[k].seg_type !== 'const_accel' || segs[k].L < 1e-6) continue;
      const ns = k, ne = (k + 1) % N;
      if (vNode[ns] < 0 && vNode[ne] < 0) {
        const ac = segs[k].has_target_accel ? segs[k].target_accel : this.default_accel;
        const vRef = Math.max(0.2, segs[k].speed_hint > 0 ? segs[k].speed_hint : this.default_speed);
        const minV2 = 0.16;
        if (ac >= 0) {
          if (!pinned[ns]) vNode[ns] = Math.sqrt(Math.max(minV2, vRef * vRef - ac * segs[k].L));
        } else {
          if (!pinned[ne]) vNode[ne] = Math.sqrt(Math.max(minV2, vRef * vRef + ac * segs[k].L));
        }
        propagateConstAccel();
      }
    }

    for (let k = 0; k < N; k++) {
      if (vNode[k] >= 0) continue;
      let sum = 0, cnt = 0;
      if (closed || k > 0) { const pn = (k + N - 1) % N; if (vNode[pn] > 0) { sum += vNode[pn]; cnt++; } }
      if (closed || k + 1 < N) { const nn = (k + 1) % N; if (vNode[nn] > 0) { sum += vNode[nn]; cnt++; } }
      const defV = this.max_speed > 0 ? Math.min(this.default_speed, this.max_speed) : this.default_speed;
      vNode[k] = cnt > 0 ? sum / cnt : Math.max(0.2, defV);
    }

    const V = Array.from({ length: N }, () => [0, 0]);
    for (let k = 0; k < N; k++) {
      if (vNode[k] < 1e-6) continue;
      const hasOut = closed || k < S, hasIn = closed || k > 0;
      const outS = k, inS = (k + S - 1) % S;
      if (hasOut && segs[outS].seg_type !== 'auto' && segs[outS].L >= 1e-6) {
        V[k] = [vNode[k] * segs[outS].u[0], vNode[k] * segs[outS].u[1]];
      } else if (hasIn && segs[inS].seg_type !== 'auto' && segs[inS].L >= 1e-6) {
        V[k] = [vNode[k] * segs[inS].u[0], vNode[k] * segs[inS].u[1]];
      } else if (hasIn && hasOut && segs[inS].L >= 1e-6 && segs[outS].L >= 1e-6) {
        const dot = segs[inS].u[0] * segs[outS].u[0] + segs[inS].u[1] * segs[outS].u[1];
        if (dot > 0.999) V[k] = [vNode[k] * segs[outS].u[0], vNode[k] * segs[outS].u[1]];
        else {
          const cx = segs[outS].p1[0] - segs[inS].p0[0], cy = segs[outS].p1[1] - segs[inS].p0[1];
          const cn = Math.hypot(cx, cy);
          if (cn > 1e-6) V[k] = [vNode[k] * cx / cn, vNode[k] * cy / cn];
        }
      } else if (hasOut && segs[outS].L >= 1e-6) {
        V[k] = [vNode[k] * segs[outS].u[0], vNode[k] * segs[outS].u[1]];
      } else if (hasIn && segs[inS].L >= 1e-6) {
        V[k] = [vNode[k] * segs[inS].u[0], vNode[k] * segs[inS].u[1]];
      }
    }

    const blocks = [];
    const fittedSegs = [];
    let cycleT = 0;
    const pushBlock = emitBlocks ? b => blocks.push(b) : () => {};

    for (let k = 0; k < S; k++) {
      const s = segs[k];
      if (s.dwell > 1e-6) {
        pushBlock({ segIdx: k, p0: s.p0, v0: [0, 0], a0: [0, 0], j: [0, 0], T: s.dwell });
        cycleT += s.dwell;
      }
      const info = {
        segment_index: k, from_point: s.from_point, to_point: s.to_point, is_return: s.is_return,
        constraint: s.seg_type, length: s.L, duration: 0, v_start: 0, v_end: 0, v_peak: 0, a_fitted: 0, j_fitted: 0,
        adjusted: false, limit_violated: false, note: '',
      };
      if (s.L < 1e-6) {
        info.limit_violated = true;
        fittedSegs.push(info);
        continue;
      }

      const V0 = V[k], V1 = V[(k + 1) % N];
      const v0 = V0[0] * s.u[0] + V0[1] * s.u[1];
      const v1 = V1[0] * s.u[0] + V1[1] * s.u[1];
      info.v_start = Math.hypot(V0[0], V0[1]);
      info.v_end = Math.hypot(V1[0], V1[1]);

      const defV = Math.max(0.1, s.speed_hint > 0 ? s.speed_hint : this.default_speed);
      const defA = Math.max(0.1, s.accel_hint > 0 ? s.accel_hint : this.default_accel);

      if (s.seg_type === 'burst_stop') {
        const vm = Math.max(0.1, s.target_speed > 0 ? s.target_speed : defV);
        const am = Math.max(0.1, (s.has_target_accel && Math.abs(s.target_accel) > 1e-6) ? Math.abs(s.target_accel) : defA);
        const tmpB = [];
        const r = this._emitTrapBlocks(s.p0, s.u[0], s.u[1], s.L, vm, am, k, emitBlocks ? blocks : tmpB);
        cycleT += r.dur; info.duration = r.dur; info.v_peak = r.vp; info.a_fitted = am;
        info.adjusted = r.vp < vm - 1e-3;
        info.note = info.adjusted ? `峰值降至 ${r.vp.toFixed(2)} m/s` : `急启急停 ±${am.toFixed(1)}`;
      } else if (s.seg_type === 'const_vel') {
        const vc = cvTarget(s);
        const aLim = Math.max(0.1, (s.has_target_accel && Math.abs(s.target_accel) > 1e-6) ? Math.abs(s.target_accel) : defA);
        if (Math.abs(v0 - vc) < 1e-4 && Math.abs(v1 - vc) < 1e-4) {
          const dur = s.L / vc;
          pushBlock({ segIdx: k, p0: s.p0, v0: [vc * s.u[0], vc * s.u[1]], a0: [0, 0], j: [0, 0], T: dur });
          cycleT += dur; info.duration = dur; info.v_peak = vc; info.a_fitted = 0;
          info.note = `精确匀速 ${vc.toFixed(2)} m/s`;
        } else {
          const dIn = Math.abs(vc * vc - v0 * v0) / (2 * aLim);
          const dOut = Math.abs(v1 * v1 - vc * vc) / (2 * aLim);
          if (dIn + dOut <= s.L + 1e-9) {
            const dCr = Math.max(0, s.L - dIn - dOut);
            let curP = [...s.p0], curT = 0;
            if (dIn > 1e-6) {
              const tIn = Math.abs(vc - v0) / aLim, aIn = (vc >= v0 ? aLim : -aLim);
              pushBlock({ segIdx: k, p0: [...curP], v0: [v0 * s.u[0], v0 * s.u[1]], a0: [aIn * s.u[0], aIn * s.u[1]], j: [0, 0], T: tIn });
              curP = [curP[0] + (v0 * tIn + 0.5 * aIn * tIn * tIn) * s.u[0], curP[1] + (v0 * tIn + 0.5 * aIn * tIn * tIn) * s.u[1]];
              curT += tIn;
            }
            if (dCr > 1e-6) {
              const tCr = dCr / vc;
              pushBlock({ segIdx: k, p0: [...curP], v0: [vc * s.u[0], vc * s.u[1]], a0: [0, 0], j: [0, 0], T: tCr });
              curP = [curP[0] + dCr * s.u[0], curP[1] + dCr * s.u[1]];
              curT += tCr;
            }
            if (dOut > 1e-6) {
              const tOut = Math.abs(v1 - vc) / aLim, aOut = (v1 >= vc ? aLim : -aLim);
              pushBlock({ segIdx: k, p0: [...curP], v0: [vc * s.u[0], vc * s.u[1]], a0: [aOut * s.u[0], aOut * s.u[1]], j: [0, 0], T: tOut });
              curT += tOut;
            }
            cycleT += curT; info.duration = curT; info.v_peak = Math.max(v0, vc, v1);
            info.a_fitted = (dIn > 1e-6 || dOut > 1e-6) ? aLim : 0;
            info.note = `定速 ${vc.toFixed(2)} m/s(含过渡)`;
          } else if (Math.abs(v1 * v1 - v0 * v0) <= 2 * aLim * s.L + 1e-9) {
            const vMidSq = vc >= Math.min(v0, v1) ? 0.5 * (v0 * v0 + v1 * v1) + aLim * s.L : 0.5 * (v0 * v0 + v1 * v1) - aLim * s.L;
            if (vMidSq >= 0) {
              const vMid = Math.sqrt(vMidSq), t1 = Math.abs(vMid - v0) / aLim, t2 = Math.abs(v1 - vMid) / aLim;
              let curP = [...s.p0], curT = 0;
              if (t1 > 1e-6) {
                const a1 = vMid >= v0 ? aLim : -aLim;
                pushBlock({ segIdx: k, p0: [...curP], v0: [v0 * s.u[0], v0 * s.u[1]], a0: [a1 * s.u[0], a1 * s.u[1]], j: [0, 0], T: t1 });
                curP = [curP[0] + (v0 * t1 + 0.5 * a1 * t1 * t1) * s.u[0], curP[1] + (v0 * t1 + 0.5 * a1 * t1 * t1) * s.u[1]];
                curT += t1;
              }
              if (t2 > 1e-6) {
                const a2 = v1 >= vMid ? aLim : -aLim;
                pushBlock({ segIdx: k, p0: [...curP], v0: [vMid * s.u[0], vMid * s.u[1]], a0: [a2 * s.u[0], a2 * s.u[1]], j: [0, 0], T: t2 });
                curT += t2;
              }
              cycleT += curT; info.duration = curT; info.v_peak = Math.max(v0, vMid, v1); info.a_fitted = aLim;
              info.adjusted = true; info.note = `距离不足, 三角峰值 ${vMid.toFixed(2)}`;
            }
          }
          if (info.duration === 0) {
            const aEff = (v1 * v1 - v0 * v0) / (2 * s.L), dur = (2 * s.L) / Math.max(1e-4, v0 + v1);
            pushBlock({ segIdx: k, p0: s.p0, v0: V0, a0: [aEff * s.u[0], aEff * s.u[1]], j: [0, 0], T: dur });
            cycleT += dur; info.duration = dur; info.v_peak = Math.max(v0, v1); info.a_fitted = aEff;
            info.adjusted = true; info.note = `首尾速差大, a=${aEff.toFixed(2)}`;
          }
        }
      } else if (s.seg_type === 'const_accel') {
        const ac = s.has_target_accel ? s.target_accel : defA;
        if (v0 < 1e-6 && v1 < 1e-6) {
          const am = Math.max(0.1, Math.abs(ac)), ta = Math.sqrt(s.L / am), vp = am * ta;
          pushBlock({ segIdx: k, p0: s.p0, v0: [0, 0], a0: [am * s.u[0], am * s.u[1]], j: [0, 0], T: ta });
          pushBlock({
            segIdx: k,
            p0: [s.p0[0] + 0.5 * s.L * s.u[0], s.p0[1] + 0.5 * s.L * s.u[1]],
            v0: [vp * s.u[0], vp * s.u[1]], a0: [-am * s.u[0], -am * s.u[1]], j: [0, 0], T: ta,
          });
          cycleT += 2 * ta; info.duration = 2 * ta; info.v_peak = vp; info.a_fitted = am;
          info.adjusted = true; info.note = `两端0速, 对称加减速 ±${am.toFixed(2)}`;
        } else {
          const aEff = (v1 * v1 - v0 * v0) / (2 * s.L), dur = (2 * s.L) / Math.max(1e-4, v0 + v1);
          pushBlock({ segIdx: k, p0: s.p0, v0: V0, a0: [aEff * s.u[0], aEff * s.u[1]], j: [0, 0], T: dur });
          cycleT += dur; info.duration = dur; info.v_peak = Math.max(v0, v1); info.a_fitted = aEff;
          info.adjusted = Math.abs(aEff - ac) > 0.05;
          info.note = info.adjusted ? `约束冲突, 调为 a=${aEff.toFixed(2)}` : `匀变速 a=${aEff.toFixed(2)}`;
        }
      } else {
        const perp0 = Math.hypot(V0[0] - v0 * s.u[0], V0[1] - v0 * s.u[1]);
        const perp1 = Math.hypot(V1[0] - v1 * s.u[0], V1[1] - v1 * s.u[1]);
        const collinear = perp0 < 1e-5 && perp1 < 1e-5 && v0 >= -1e-6 && v1 >= -1e-6;
        if (info.v_start < 1e-6 && info.v_end < 1e-6) {
          const tmpB = [];
          const r = this._emitTrapBlocks(s.p0, s.u[0], s.u[1], s.L, defV, defA, k, emitBlocks ? blocks : tmpB);
          cycleT += r.dur; info.duration = r.dur; info.v_peak = r.vp; info.a_fitted = defA;
          info.note = `自动梯形 (${r.vp.toFixed(2)} m/s)`;
        } else if (collinear) {
          const aFit = (v1 * v1 - v0 * v0) / (2 * s.L), dur = (2 * s.L) / Math.max(1e-4, v0 + v1);
          pushBlock({ segIdx: k, p0: s.p0, v0: V0, a0: [aFit * s.u[0], aFit * s.u[1]], j: [0, 0], T: dur });
          cycleT += dur; info.duration = dur; info.v_peak = Math.max(v0, v1); info.a_fitted = aFit;
          info.adjusted = Math.abs(aFit) > 1.05 * defA;
          info.note = Math.abs(aFit) < 0.05 ? `自动拟合匀速 ${(0.5 * (v0 + v1)).toFixed(2)}` : `自动匀变速 a=${aFit.toFixed(2)}`;
        } else {
          const vAvg = 0.5 * (info.v_start + info.v_end);
          let Tbase = Math.max(0.2, s.L / Math.max(0.3, vAvg > 0.2 ? vAvg : defV));
          if (info.v_start < 1e-6 || info.v_end < 1e-6) Tbase *= 1.2;
          const dpx = s.p1[0] - s.p0[0], dpy = s.p1[1] - s.p0[1];
          const evalH = candT => {
            const a0x = 6 * dpx / (candT * candT) - 2 * (2 * V0[0] + V1[0]) / candT;
            const a0y = 6 * dpy / (candT * candT) - 2 * (2 * V0[1] + V1[1]) / candT;
            const jx = -12 * dpx / (candT * candT * candT) + 6 * (V0[0] + V1[0]) / (candT * candT);
            const jy = -12 * dpy / (candT * candT * candT) + 6 * (V0[1] + V1[1]) / (candT * candT);
            let vp = Math.max(info.v_start, info.v_end);
            let ap = Math.max(Math.hypot(a0x, a0y), Math.hypot(a0x + jx * candT, a0y + jy * candT));
            for (let q = 1; q < 16; q++) {
              const tau = candT * (q / 16);
              vp = Math.max(vp, Math.hypot(V0[0] + a0x * tau + 0.5 * jx * tau * tau, V0[1] + a0y * tau + 0.5 * jy * tau * tau));
              ap = Math.max(ap, Math.hypot(a0x + jx * tau, a0y + jy * tau));
            }
            return { T: candT, a0x, a0y, jx, jy, vp, ap, jp: Math.hypot(jx, jy) };
          };
          let bestH = evalH(Tbase);
          if (this._hasAnyLimit()) {
            let bestViol = Infinity, bestPen = Infinity;
            for (const sc of [1.0, 1.12, 1.25, 1.38, 1.50, 0.90]) {
              const h = evalH(Math.max(0.15, Tbase * sc));
              const v = this._segmentViolation(h.vp, h.ap, h.jp);
              const pen = Math.abs(sc - 1.0);
              if (v + 1e-9 < bestViol || (Math.abs(v - bestViol) <= 1e-9 && pen < bestPen)) {
                bestViol = v; bestPen = pen; bestH = h;
              }
            }
          }
          pushBlock({ segIdx: k, p0: s.p0, v0: V0, a0: [bestH.a0x, bestH.a0y], j: [bestH.jx, bestH.jy], T: bestH.T });
          cycleT += bestH.T;
          info.duration = bestH.T; info.v_peak = bestH.vp; info.a_fitted = bestH.ap; info.j_fitted = bestH.jp;
          info.adjusted = bestH.ap > 1.25 * defA;
          info.note = `平滑转弯(峰值a=${bestH.ap.toFixed(1)})`;
        }
      }
      info.limit_violated = this._segmentViolation(info.v_peak, info.a_fitted, info.j_fitted) > 1e-6;
      fittedSegs.push(info);
    }
    if (!closed && wps[M - 1].dwell > 1e-6) cycleT += wps[M - 1].dwell;
    return { blocks, fittedSegs, cycleT };
  }

  _samplePreview() {
    if (this.waypoints.length < 2) {
      return { pts: [], perSeg: [], perSegMap: new Map(), fittedSegs: [], cycleT: 0, peakV: 0, peakA: 0 };
    }
    const origM = this.waypoints.length;
    const seq = this.waypoints.map((w, idx) => ({ ...w, origIdx: idx }));
    if (this.loop_mode === 'pingpong') {
      for (let i = origM - 2; i >= 1; i--) seq.push({ ...this.waypoints[i], origIdx: i });
    }
    const n = seq.length;
    const closed = this.loop_mode !== 'once';
    const segCount = closed ? n : n - 1;
    const effV = w => Math.max(0.1, w.speed > 0 ? w.speed : this.default_speed);
    const effA = w => Math.max(0.1, w.accel > 0 ? w.accel : this.default_accel);

    let blocks = [];
    let fittedSegs = [];
    let cycleT = 0;

    if (this.mode === 'profile') {
      const prof = this._solveProfilePreview();
      blocks = prof.blocks;
      fittedSegs = prof.fittedSegs;
      cycleT = prof.cycleT;
    } else if (this.mode === 'trapezoid') {
      for (let k = 0; k < segCount; k++) {
        const a = seq[k], b = seq[(k + 1) % n];
        if (a.dwell > 1e-6) {
          blocks.push({ segIdx: k, p0: [a.x, a.y], v0: [0, 0], a0: [0, 0], j: [0, 0], T: a.dwell });
          cycleT += a.dwell;
        }
        const dx = b.x - a.x, dy = b.y - a.y;
        const L = Math.hypot(dx, dy);
        let dur = 0, vp = 0;
        if (L >= 1e-6) {
          const r = this._emitTrapBlocks([a.x, a.y], dx / L, dy / L, L, effV(a), effA(a), k, blocks);
          dur = r.dur; vp = r.vp;
          cycleT += dur;
        }
        fittedSegs.push({
          segment_index: k,
          from_point: a.origIdx,
          to_point: b.origIdx,
          is_return: this.loop_mode === 'pingpong' && k >= origM - 1,
          is_closing: this.loop_mode === 'loop' && k === origM - 1,
          constraint: 'trapezoid',
          length: L,
          duration: dur,
          v_start: 0,
          v_end: 0,
          v_peak: vp,
          a_fitted: effA(a),
          adjusted: false,
          note: '',
        });
      }
      if (!closed && seq[n - 1].dwell > 1e-6) cycleT += seq[n - 1].dwell;
    } else {
      const Tnom = new Array(segCount).fill(0);
      const Lseg = new Array(segCount).fill(0);
      for (let k = 0; k < segCount; k++) {
        const a = seq[k], b = seq[(k + 1) % n];
        const L = Math.hypot(b.x - a.x, b.y - a.y);
        Lseg[k] = L;
        if (L >= 1e-6) Tnom[k] = Math.max(0.15, L / Math.max(0.2, effV(a)));
      }
      const V = Array.from({ length: n }, () => [0, 0]);
      for (let k = 0; k < n; k++) {
        if (seq[k].dwell > 1e-6) continue;
        if (!closed && (k === 0 || k === n - 1)) continue;
        if (this.loop_mode === 'pingpong' && (k === 0 || k === origM - 1)) continue;
        const pn = (k + n - 1) % n, nn = (k + 1) % n;
        const ps = (k + segCount - 1) % segCount, ns = k % segCount;
        if (Lseg[ps] < 1e-6 || Lseg[ns] < 1e-6) continue;
        const dtSpan = Math.max(0.1, Tnom[ps] + Tnom[ns]);
        let vx = (seq[nn].x - seq[pn].x) / dtSpan;
        let vy = (seq[nn].y - seq[pn].y) / dtSpan;
        const cap = 1.35 * Math.max(0.2, effV(seq[k]));
        const vn = Math.hypot(vx, vy);
        if (vn > cap) { vx *= cap / vn; vy *= cap / vn; }
        V[k] = [vx, vy];
      }
      for (let k = 0; k < segCount; k++) {
        const a = seq[k], b = seq[(k + 1) % n];
        if (a.dwell > 1e-6) {
          blocks.push({ segIdx: k, p0: [a.x, a.y], v0: [0, 0], a0: [0, 0], j: [0, 0], T: a.dwell });
          cycleT += a.dwell;
        }
        let dur = 0, vp = 0;
        const v0 = V[k], v1 = V[(k + 1) % n];
        if (Lseg[k] >= 1e-6) {
          let T = Tnom[k];
          if (Math.hypot(v0[0], v0[1]) < 1e-6 || Math.hypot(v1[0], v1[1]) < 1e-6) T *= 1.2;
          const dpx = b.x - a.x, dpy = b.y - a.y;
          const a0x = 6 * dpx / (T * T) - 2 * (2 * v0[0] + v1[0]) / T;
          const a0y = 6 * dpy / (T * T) - 2 * (2 * v0[1] + v1[1]) / T;
          const jx = -12 * dpx / (T * T * T) + 6 * (v0[0] + v1[0]) / (T * T);
          const jy = -12 * dpy / (T * T * T) + 6 * (v0[1] + v1[1]) / (T * T);
          blocks.push({ segIdx: k, p0: [a.x, a.y], v0, a0: [a0x, a0y], j: [jx, jy], T });
          dur = T;
          cycleT += T;
          vp = Math.max(Math.hypot(v0[0], v0[1]), Math.hypot(v1[0], v1[1]));
          for (let q = 1; q < 12; q++) {
            const tau = T * (q / 12);
            vp = Math.max(vp, Math.hypot(v0[0] + a0x * tau + 0.5 * jx * tau * tau, v0[1] + a0y * tau + 0.5 * jy * tau * tau));
          }
        }
        fittedSegs.push({
          segment_index: k,
          from_point: a.origIdx,
          to_point: b.origIdx,
          is_return: this.loop_mode === 'pingpong' && k >= origM - 1,
          is_closing: this.loop_mode === 'loop' && k === origM - 1,
          constraint: 'spline',
          length: Lseg[k],
          duration: dur,
          v_start: Math.hypot(v0[0], v0[1]),
          v_end: Math.hypot(v1[0], v1[1]),
          v_peak: vp,
          a_fitted: 0,
          adjusted: false,
          note: '',
        });
      }
      if (!closed && seq[n - 1].dwell > 1e-6) cycleT += seq[n - 1].dwell;
    }

    const pts = [];
    const perSegMap = new Map();
    let peakV = 0, peakA = 0;
    for (const s of blocks) {
      const steps = Math.max(4, Math.ceil(s.T / 0.025));
      if (!perSegMap.has(s.segIdx)) perSegMap.set(s.segIdx, { segIdx: s.segIdx, pts: [] });
      const bucket = perSegMap.get(s.segIdx).pts;
      for (let i = 0; i <= steps; i++) {
        const tau = s.T * (i / steps);
        const x = s.p0[0] + s.v0[0] * tau + 0.5 * s.a0[0] * tau * tau + (1 / 6) * s.j[0] * tau * tau * tau;
        const y = s.p0[1] + s.v0[1] * tau + 0.5 * s.a0[1] * tau * tau + (1 / 6) * s.j[1] * tau * tau * tau;
        const vx = s.v0[0] + s.a0[0] * tau + 0.5 * s.j[0] * tau * tau;
        const vy = s.v0[1] + s.a0[1] * tau + 0.5 * s.j[1] * tau * tau;
        const ax = s.a0[0] + s.j[0] * tau;
        const ay = s.a0[1] + s.j[1] * tau;
        const vm = Math.hypot(vx, vy), am = Math.hypot(ax, ay);
        if (vm > peakV) peakV = vm;
        if (am > peakA) peakA = am;
        const pt = { x, y, vx, vy, am, segIdx: s.segIdx };
        pts.push(pt);
        bucket.push(pt);
      }
    }
    const perSeg = Array.from(perSegMap.values());
    return { pts, perSeg, perSegMap, fittedSegs, cycleT, peakV, peakA };
  }

  _renderSegmentTable(fittedSegs) {
    const tbody = document.querySelector('#ed-seg-table tbody');
    if (!tbody || this.mode !== 'profile') return;
    const rowsData = (this.simOverlay && Array.isArray(this.simOverlay.fitted_segments) && this.simOverlay.fitted_segments.length)
      ? this.simOverlay.fitted_segments
      : (fittedSegs || []);
    const nFwd = this._forwardSegCount();
    const M = this.waypoints.length;
    const isClosed = this.loop_mode === 'loop';
    const labelMap = { auto: '自动', const_vel: '定速', const_accel: '定加', burst_stop: '急启停' };

    tbody.innerHTML = '';
    const filtered = (this.showReturnSegs && this.loop_mode === 'pingpong')
      ? rowsData
      : rowsData.filter(s => !s.is_return && s.segment_index < nFwd);

    filtered.forEach(s => {
      const tr = document.createElement('tr');
      const isReturn = Boolean(s.is_return);
      const isClosing = !isReturn && isClosed && s.segment_index === M - 1;
      if (isReturn) tr.className = 'seg-return-row';
      else if (s.segment_index === this.selectedSegIdx) tr.className = 'seg-active';
      const tagCls = (s.adjusted || s.limit_violated) ? 'tag-warn' : (s.constraint === 'auto' ? 'tag-auto' : 'tag-fixed');
      const lbl = labelMap[s.constraint] || s.constraint;
      const prefix = isClosing ? '🔗' : (isReturn ? '↩' : '');
      const violTag = s.limit_violated ? ' ⚠️' : '';
      tr.innerHTML = `<td>${prefix}S${s.segment_index} (${s.from_point}→${s.to_point})${violTag}</td>
        <td class="${tagCls}">${lbl}</td>
        <td>${Number(s.length).toFixed(2)}m</td>
        <td>${Number(s.v_start).toFixed(2)}→${Number(s.v_end).toFixed(2)}</td>
        <td>${Number(s.a_fitted).toFixed(2)}</td>
        <td>${Number(s.duration).toFixed(2)}s</td>
        <td class="${(s.adjusted || s.limit_violated) ? 'tag-warn' : ''}">${s.note || ''}</td>`;
      if (!isReturn) {
        tr.addEventListener('click', () => this.selectSegment(s.segment_index));
      }
      tbody.appendChild(tr);
    });
  }

  _drawSegHalo(ctx, segObj, color, width, dash = []) {
    if (!segObj || !segObj.pts || segObj.pts.length < 2) return;
    const { X, Y } = this._view;
    ctx.save();
    ctx.beginPath();
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.lineCap = 'round';
    ctx.setLineDash(dash);
    segObj.pts.forEach((p, idx) => {
      if (idx === 0) ctx.moveTo(X(p.x), Y(p.y));
      else ctx.lineTo(X(p.x), Y(p.y));
    });
    ctx.stroke();
    ctx.restore();
  }

  render() {
    const canvas = document.getElementById('c-editor');
    if (!canvas) return;
    const dpr = window.devicePixelRatio || 1;
    const rect = canvas.parentElement.getBoundingClientRect();
    if (rect.width < 10 || rect.height < 10) return;
    canvas.width = Math.round(rect.width * dpr);
    canvas.height = Math.round(rect.height * dpr);
    const ctx = canvas.getContext('2d');
    ctx.scale(dpr, dpr);

    const W = rect.width, H = rect.height;
    const pad = { l: 42, r: 16, t: 14, b: 24 };
    const pw = W - pad.l - pad.r, ph = H - pad.t - pad.b;

    const worldW = 10.0, worldH = 9.6;
    const scale = Math.min(pw / worldW, ph / worldH);
    const spanX = pw / scale, spanY = ph / scale;
    const midX = 4.5, midY = 0.0;
    const x0 = midX - 0.5 * spanX, x1 = midX + 0.5 * spanX;
    const y0 = midY - 0.5 * spanY, y1 = midY + 0.5 * spanY;
    const X = v => pad.l + ((v - x0) / (x1 - x0)) * pw;
    const Y = v => pad.t + (1 - (v - y0) / (y1 - y0)) * ph;
    this._view = { x0, x1, y0, y1, pad, pw, ph, X, Y };

    ctx.clearRect(0, 0, W, H);
    ctx.fillStyle = '#0b1120';
    ctx.fillRect(pad.l, pad.t, pw, ph);

    ctx.save();
    ctx.beginPath();
    ctx.rect(pad.l, pad.t, pw, ph);
    ctx.clip();

    // 1m Grid
    ctx.strokeStyle = 'rgba(148, 163, 184, 0.14)';
    ctx.lineWidth = 1;
    for (let gx = Math.ceil(x0); gx <= Math.floor(x1); gx++) {
      const px = X(gx);
      ctx.beginPath(); ctx.moveTo(px, pad.t); ctx.lineTo(px, pad.t + ph); ctx.stroke();
    }
    for (let gy = Math.ceil(y0); gy <= Math.floor(y1); gy++) {
      const py = Y(gy);
      ctx.beginPath(); ctx.moveTo(pad.l, py); ctx.lineTo(pad.l + pw, py); ctx.stroke();
    }

    // Concentric range rings around camera (0, 0)
    ctx.strokeStyle = 'rgba(56, 189, 248, 0.16)';
    ctx.setLineDash([4, 4]);
    [2, 4, 6, 8].forEach(r => {
      ctx.beginPath();
      ctx.arc(X(0), Y(0), r * scale, -Math.PI * 0.45, Math.PI * 0.45);
      ctx.stroke();
    });

    // Camera FOV cone (75 deg half angle)
    const fov = 75 * Math.PI / 180;
    ctx.strokeStyle = 'rgba(56, 189, 248, 0.28)';
    ctx.beginPath();
    ctx.moveTo(X(0), Y(0));
    ctx.lineTo(X(12 * Math.cos(fov)), Y(12 * Math.sin(fov)));
    ctx.moveTo(X(0), Y(0));
    ctx.lineTo(X(12 * Math.cos(-fov)), Y(12 * Math.sin(-fov)));
    ctx.stroke();
    ctx.setLineDash([]);

    // Camera marker at (0, 0)
    ctx.fillStyle = '#38bdf8';
    ctx.beginPath();
    ctx.moveTo(X(0) + 10, Y(0));
    ctx.lineTo(X(0) - 5, Y(0) - 6);
    ctx.lineTo(X(0) - 5, Y(0) + 6);
    ctx.closePath();
    ctx.fill();

    // Feasible zone overlay when physical position constraints are active
    if (this.constrain_positions && this.showFeasibleZone && this._hasAnyLimit() && this.waypoints.length >= 2) {
      const activeIdx = this.dragIdx >= 0 ? this.dragIdx : this.selectedIdx;
      const fGrid = this._getFeasibleGrid(activeIdx);
      if (fGrid) {
        const dxW = (fGrid.x1 - fGrid.x0) / fGrid.nx;
        const dyW = (fGrid.y1 - fGrid.y0) / fGrid.ny;
        for (let iy = 0; iy < fGrid.ny; iy++) {
          const cy0 = fGrid.y0 + iy * dyW, cy1 = cy0 + dyW;
          const syTop = Y(cy1), syH = Y(cy0) - syTop;
          for (let ix = 0; ix < fGrid.nx; ix++) {
            const cx0 = fGrid.x0 + ix * dxW, cx1 = cx0 + dxW;
            const sxL = X(cx0), sxW = X(cx1) - sxL;
            const ok = fGrid.grid[iy][ix];
            ctx.fillStyle = ok ? 'rgba(16, 185, 129, 0.08)' : 'rgba(244, 63, 94, 0.075)';
            ctx.fillRect(sxL, syTop, sxW + 0.5, syH + 0.5);
          }
        }
        ctx.strokeStyle = 'rgba(52, 211, 153, 0.50)';
        ctx.lineWidth = 1.2;
        ctx.beginPath();
        for (let iy = 0; iy < fGrid.ny; iy++) {
          const cy0 = fGrid.y0 + iy * dyW, cy1 = cy0 + dyW;
          for (let ix = 0; ix < fGrid.nx; ix++) {
            const ok = fGrid.grid[iy][ix];
            const cx0 = fGrid.x0 + ix * dxW, cx1 = cx0 + dxW;
            if (ix + 1 < fGrid.nx && ok !== fGrid.grid[iy][ix + 1]) {
              const ex = X(cx1);
              ctx.moveTo(ex, Y(cy0)); ctx.lineTo(ex, Y(cy1));
            }
            if (iy + 1 < fGrid.ny && ok !== fGrid.grid[iy + 1][ix]) {
              const ey = Y(cy1);
              ctx.moveTo(X(cx0), ey); ctx.lineTo(X(cx1), ey);
            }
          }
        }
        ctx.stroke();
      }
    }

    // Preview trajectory colored by acceleration
    const prev = this._samplePreview();
    this._lastPreviewSegs = prev.perSeg;
    this._lastPreviewSegMap = prev.perSegMap;
    this._lastFittedSegs = (this.simOverlay && Array.isArray(this.simOverlay.fitted_segments) && this.simOverlay.fitted_segments.length)
      ? this.simOverlay.fitted_segments
      : prev.fittedSegs;
    this._renderSegmentChipsAndInfo(this._lastFittedSegs);
    this._renderSegmentTable(this._lastFittedSegs);
    this._updateLimitStatusBadge();

    const statsEl = document.getElementById('ed-stats');
    if (statsEl) {
      statsEl.textContent =
        `航点: ${this.waypoints.length} | 单圈: ${prev.cycleT.toFixed(2)}s | 峰值速度: ${prev.peakV.toFixed(2)} m/s | 峰值加速度: ${prev.peakA.toFixed(2)} m/s²`;
    }

    const M = this.waypoints.length;
    const isClosed = this.loop_mode === 'loop';
    if (isClosed && M >= 2) {
      this._drawSegHalo(ctx, prev.perSegMap.get(M - 1), 'rgba(16, 185, 129, 0.24)', 7, [6, 4]);
    }
    if (this.hoverSegIdx >= 0 && this.hoverSegIdx !== this.selectedSegIdx) {
      this._drawSegHalo(ctx, prev.perSegMap.get(this.hoverSegIdx), 'rgba(56, 189, 248, 0.22)', 8);
    }
    if (this.selectedSegIdx >= 0) {
      const selClosing = isClosed && this.selectedSegIdx === M - 1;
      this._drawSegHalo(
        ctx,
        prev.perSegMap.get(this.selectedSegIdx),
        selClosing ? 'rgba(16, 185, 129, 0.42)' : 'rgba(56, 189, 248, 0.40)',
        10
      );
    }

    if (prev.pts.length > 1) {
      for (let i = 1; i < prev.pts.length; i++) {
        const a = prev.pts[i - 1], b = prev.pts[i];
        const am = b.am;
        ctx.strokeStyle = am > 2.5 ? '#f43f5e' : (am > 1.0 ? '#f59e0b' : '#38bdf8');
        ctx.lineWidth = 2.6;
        ctx.beginPath();
        ctx.moveTo(X(a.x), Y(a.y));
        ctx.lineTo(X(b.x), Y(b.y));
        ctx.stroke();
      }
      const step = Math.max(8, Math.floor(prev.pts.length / 10));
      for (let i = step; i < prev.pts.length - 2; i += step) {
        const p = prev.pts[i];
        const ang = Math.atan2(p.vy, p.vx);
        if (Math.hypot(p.vx, p.vy) < 0.15) continue;
        const sx = X(p.x), sy = Y(p.y), sa = -ang;
        ctx.fillStyle = '#e2e8f0';
        ctx.beginPath();
        ctx.moveTo(sx + 7 * Math.cos(sa), sy + 7 * Math.sin(sa));
        ctx.lineTo(sx - 5 * Math.cos(sa - 0.55), sy - 5 * Math.sin(sa - 0.55));
        ctx.lineTo(sx - 5 * Math.cos(sa + 0.55), sy - 5 * Math.sin(sa + 0.55));
        ctx.closePath();
        ctx.fill();
      }
    }

    // Inline clickable segment label pills across all modes
    this._lastSegLabelBoxes = [];
    const nFwd = this._forwardSegCount();
    const segRows = this._lastFittedSegs;
    for (let k = 0; k < nFwd; k++) {
      const segObj = prev.perSegMap.get(k);
      if (!segObj || !segObj.pts.length) continue;
      const pts = segObj.pts;
      const mid = pts[Math.floor(pts.length / 2)];
      const fs = Array.isArray(segRows) ? segRows.find(r => r.segment_index === k && !r.is_return) : null;
      const isClosing = isClosed && k === M - 1;
      const prefix = isClosing ? '🔗' : '';
      let tag = `${prefix}S${k}`;
      if (this.mode === 'profile' && fs) {
        tag = fs.constraint === 'const_accel'
          ? `${prefix}S${k}:a=${Number(fs.a_fitted).toFixed(1)}`
          : (fs.constraint === 'const_vel'
            ? `${prefix}S${k}:v=${Number(fs.v_peak).toFixed(1)}`
            : (fs.constraint === 'burst_stop'
              ? `${prefix}S${k}:急停`
              : `${prefix}S${k}:自动${Number(fs.v_peak).toFixed(1)}`));
      }
      const lx = X(mid.x) + 10, ly = Y(mid.y) - 10;
      ctx.font = '10px monospace';
      const tw = ctx.measureText(tag).width + 10;
      const bx = lx - tw / 2, by = ly - 8, bw = tw, bh = 16;
      const isSelSeg = k === this.selectedSegIdx;
      const isHovSeg = k === this.hoverSegIdx;

      ctx.fillStyle = isSelSeg
        ? (isClosing ? 'rgba(5, 150, 105, 0.94)' : 'rgba(2, 132, 199, 0.92)')
        : (isHovSeg ? 'rgba(51, 65, 85, 0.94)' : 'rgba(15, 23, 42, 0.84)');
      ctx.fillRect(bx, by, bw, bh);
      if (isSelSeg || isHovSeg || isClosing) {
        ctx.strokeStyle = isClosing ? '#34d399' : (isSelSeg ? '#bae6fd' : '#38bdf8');
        ctx.lineWidth = isSelSeg ? 1.3 : 1;
        ctx.strokeRect(bx, by, bw, bh);
      }
      ctx.fillStyle = (fs && fs.adjusted) ? '#fbbf24' : '#f1f5f9';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText(tag, lx, ly);
      this._lastSegLabelBoxes.push({ segIdx: k, x: bx, y: by, w: bw, h: bh });
    }

    // Optional overlay from C++ runner
    if (this.showFilterOverlay && this.simOverlay) {
      const d = this.simOverlay;
      ctx.fillStyle = 'rgba(148, 163, 184, 0.38)';
      for (let i = 0; i < d.cx_obs.length; i++) {
        ctx.fillRect(X(d.cx_obs[i]) - 1.1, Y(d.cy_obs[i]) - 1.1, 2.2, 2.2);
      }
      const drawOv = (ax, ay, col, dash) => {
        ctx.beginPath();
        ctx.strokeStyle = col;
        ctx.lineWidth = 1.6;
        ctx.setLineDash(dash);
        for (let i = 0; i < ax.length; i++) {
          const sx = X(ax[i]), sy = Y(ay[i]);
          if (i === 0) ctx.moveTo(sx, sy); else ctx.lineTo(sx, sy);
        }
        ctx.stroke();
        ctx.setLineDash([]);
      };
      drawOv(d.cx_cv, d.cy_cv, 'rgba(56,189,248,0.85)', [4, 4]);
      drawOv(d.cx_imm, d.cy_imm, 'rgba(244,63,94,0.95)', []);
    }

    // Drag-clamp ghost indicator when cursor exits feasible boundary
    if (this.dragIdx >= 0 && this._dragGhost && this.waypoints[this.dragIdx]) {
      const wp = this.waypoints[this.dragIdx];
      const wx = X(wp.x), wy = Y(wp.y);
      const gx = X(this._dragGhost.x), gy = Y(this._dragGhost.y);
      ctx.save();
      ctx.strokeStyle = 'rgba(244, 63, 94, 0.75)';
      ctx.lineWidth = 1.4;
      ctx.setLineDash([4, 3]);
      ctx.beginPath(); ctx.moveTo(wx, wy); ctx.lineTo(gx, gy); ctx.stroke();
      ctx.setLineDash([]);
      ctx.beginPath();
      ctx.arc(gx, gy, 6.5, 0, 2 * Math.PI);
      ctx.strokeStyle = '#f43f5e';
      ctx.stroke();
      const tip = `受限: ${this._dragGhost.reason || '超出物理约束'}`;
      ctx.font = '10px monospace';
      const tw = ctx.measureText(tip).width + 10;
      ctx.fillStyle = 'rgba(136, 19, 55, 0.90)';
      ctx.fillRect(gx - tw / 2, gy - 24, tw, 15);
      ctx.fillStyle = '#ffe4e6';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText(tip, gx, gy - 16.5);
      ctx.restore();
    }

    // Waypoint handles
    this.waypoints.forEach((w, idx) => {
      const sx = X(w.x), sy = Y(w.y);
      const isSel = idx === this.selectedIdx;
      const isHov = idx === this.hoverIdx;

      if (w.dwell > 1e-6) {
        ctx.beginPath();
        ctx.arc(sx, sy, 12, 0, 2 * Math.PI);
        ctx.strokeStyle = '#f59e0b';
        ctx.lineWidth = 1.6;
        ctx.stroke();
      }

      if (idx === 0 && this.snapCloseActive) {
        ctx.save();
        ctx.beginPath();
        ctx.arc(sx, sy, 17, 0, 2 * Math.PI);
        ctx.strokeStyle = '#34d399';
        ctx.lineWidth = 2.4;
        ctx.setLineDash([4, 3]);
        ctx.stroke();
        ctx.setLineDash([]);
        ctx.fillStyle = 'rgba(5, 150, 105, 0.92)';
        ctx.fillRect(sx - 44, sy - 33, 88, 16);
        ctx.fillStyle = '#ecfdf5';
        ctx.font = 'bold 10px sans-serif';
        ctx.textAlign = 'center';
        ctx.textBaseline = 'middle';
        ctx.fillText('松手头尾相接', sx, sy - 25);
        ctx.restore();
      }

      ctx.beginPath();
      ctx.arc(sx, sy, isSel || isHov ? 9.5 : 8, 0, 2 * Math.PI);
      ctx.fillStyle = idx === 0 ? '#10b981' : (isSel ? '#0284c7' : '#334155');
      ctx.fill();
      ctx.lineWidth = isSel ? 2.4 : 1.5;
      ctx.strokeStyle = isSel ? '#f8fafc' : (isHov ? '#38bdf8' : '#94a3b8');
      ctx.stroke();

      ctx.fillStyle = '#f8fafc';
      ctx.font = 'bold 10px monospace';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText(`P${idx}`, sx, sy + 0.5);
    });

    ctx.restore();

    ctx.fillStyle = '#94a3b8';
    ctx.font = '10px monospace';
    ctx.textBaseline = 'alphabetic';
    for (let gx = Math.ceil(x0); gx <= Math.floor(x1); gx++) {
      ctx.textAlign = 'center';
      ctx.fillText(`${gx}m`, X(gx), H - 7);
    }
    for (let gy = Math.ceil(y0); gy <= Math.floor(y1); gy++) {
      ctx.textAlign = 'right';
      ctx.fillText(`${gy}`, pad.l - 6, Y(gy) + 3);
    }
  }
}

window.TrajectoryEditor = TrajectoryEditor;
