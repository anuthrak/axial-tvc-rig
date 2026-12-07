// Tests → Showcase, for filming and live demos. Four shows, switched live from one panel:
//   TVC motion      motor off; CAL, then SWEEP CIRCLE / SWEEP CORNERS over and over (firmware v1.7.0+): the nozzle
//                   sweeps its full ±GMAX.
//   Throttle        motor on, nozzle held straight: CAL, ARM, THR <pct> every HEARTBEAT_MS (v1.9.0+).
//   TVC + throttle  both of the above at once.
//   Live PID        the controller flies it (v1.15.0+): RUN, FREE OFF, PID <gains of the loop>, ARM, THR heartbeat.
//                   Loops: TVC OFF (gains 0, nozzle straight), P only, PD, PID (the tuned gains), Custom.
//   Switching show while running goes straight there, except that it never starts the motor by itself: from a
//   motor-off show to a motor show it stops and waits for Start. Leaving or entering CAL disarms first (the Nano
//   would cut the motor on the mode change anyway), so going to or from Live PID restarts the motor.
// The stage shows the Bench's 3D rocket (bench.js borrowView) with the rig hidden.
//   pushes    any lean past PUSH_START starts a push; its peak is the most it leaned; "let go" is the last moment it was
//             still within 90 % of the peak; it has recovered once it stays within ±BAND for SETTLE_MS (recover time
//             runs from the let-go). Overshoot = how far past upright along the push, as a share of the peak.
//   hold      RMS tilt over the last HOLD_S seconds of calm flight (samples outside pushes).
// Safety, as in Recovery: the Nano cuts the motor past its tilt cut (40° from v1.16.3), after 0.5 s without a line from this
// page, and on CAL / RUN / FREE ON; here on Stop motor / Space / Esc, closing the panel, leaving the tab, hiding the
// page, a lost link or stale telemetry. Throttle above 60 % needs the kill-switch box ticked.
import { Chart } from './tcharts.js';

const $ = id => document.getElementById(id);
const MIN_FW = [1, 15, 0];
const HEARTBEAT_MS = 150, REPLY_MS = 2500, STALE_MS = 600;
const PUSH_START = 5, BAND = 2, SETTLE_MS = 500, PUSH_MAX_MS = 5000, HOLD_S = 30;
const REQ_T = 2, REQ_OS = 30, HOLD_REQ = 2;
const THR_MIN = 20, THR_MAX = 80, THR_SAFE = 60, THR_PRESETS = [25, 40, 50, 60, 70, 80];
const THRUST_MAX_G = 220, THRUST_REF_G = 150;
const TUNED = { kp: 2.5, kd: 0.9, ki: 0.3 };                 // ST-2, 2026-11-29: 12/12 releases at 50 %
export const MODES = {
  off: { name: 'TVC off', short: 'TVC OFF', g: { kp: 0, kd: 0, ki: 0 }, what: 'Motor on, nozzle held straight: nothing steers.' },
  p: { name: 'P only', short: 'P', g: { kp: TUNED.kp, kd: 0, ki: 0 }, what: 'Pushes back in proportion to the lean: recovers, but swings.' },
  pd: { name: 'PD', short: 'PD', g: { kp: TUNED.kp, kd: TUNED.kd, ki: 0 }, what: 'Adds damping from the tilt rate: snaps back and stops.' },
  pid: { name: 'PID ★', short: 'PID', g: { ...TUNED }, what: 'Adds the integral: also trims out a steady lean. The tuned gains.' },
  custom: { name: 'Custom', short: 'CUSTOM', g: null, what: 'Your own gains from the sliders.' },
};
const MODE_KEYS = ['off', 'p', 'pd', 'pid', 'custom'];
export const PROGS = {
  tvc: { name: 'TVC motion', short: 'TVC', cal: true, motor: false, sweep: true,
    what: 'Motor off. The nozzle sweeps its full ±10°, circle and corner to corner, over and over. The servos need the 12 V on.' },
  thr: { name: 'Throttle', short: 'THROTTLE', cal: true, motor: true, sweep: false,
    what: 'Motor on, nozzle held straight: the throttle alone. Nothing steers, so hold the rocket by the nose or let it rest on a stop.' },
  both: { name: 'TVC + throttle', short: 'TVC + THR', cal: true, motor: true, sweep: true,
    what: 'Motor on while the nozzle sweeps: the thrust swings with it. Nothing steers it back: hold the rocket by the nose.' },
  pid: { name: 'Live PID', short: 'PID', cal: false, motor: true, sweep: false,
    what: 'The controller flies it: push it and it comes back. Switch the loop with 1–5.' },
};
const PROG_KEYS = ['tvc', 'thr', 'both', 'pid'];
const PATTERNS = { both: 'Circle + corners', circle: 'Circle', corners: 'Corners' };
const SWEEP_GAP_MS = 250, SWEEP_DOG_MS = 6000;
const KEY_OPT = 'tvc-showcase-options', KEY_LAST = 'tvc-showcase-last';
const ABORT = Symbol('abort');

function load(key, fallback) { try { return JSON.parse(localStorage.getItem(key)) ?? fallback; } catch { return fallback; } }
function store(key, v) { try { localStorage.setItem(key, JSON.stringify(v)); return true; } catch { return false; } }
const stamp = t => {
  const d = new Date(t), p = n => String(n).padStart(2, '0');
  return `${d.getFullYear()}-${p(d.getMonth() + 1)}-${p(d.getDate())} ${p(d.getHours())}:${p(d.getMinutes())}`;
};
const median = a => { const s = a.filter(v => v != null && Number.isFinite(v)).sort((x, y) => x - y), n = s.length; return n ? (n % 2 ? s[(n - 1) / 2] : (s[n / 2 - 1] + s[n / 2]) / 2) : null; };
const f = (v, d = 1) => (v == null || !Number.isFinite(v) ? '' : v.toFixed(d));
const sideOf = (x, y) => (Math.abs(x) >= Math.abs(y) ? (x >= 0 ? '+X' : '−X') : (y >= 0 ? '+Y' : '−Y'));
const gainScale = pct => THRUST_REF_G / Math.max(THRUST_MAX_G * pct / 100, 50);
const clampThr = v => Math.max(THR_MIN, Math.min(THR_MAX, Math.round(v)));
function download(name, text) {
  const a = document.createElement('a');
  a.href = URL.createObjectURL(new Blob([text], { type: 'text/csv' }));
  a.download = name;
  document.body.appendChild(a); a.click(); a.remove();
  setTimeout(() => URL.revokeObjectURL(a.href), 1000);
}

// ---------- Scoring one push ----------
// s: samples { t (ms), x, y } from the start of the push; returns the push with its numbers
export function scorePush(p) {
  const s = p.samples;
  let k = 0;
  for (let i = 0; i < s.length; i++) if (Math.hypot(s[i].x, s[i].y) > Math.hypot(s[k].x, s[k].y)) k = i;
  const peak = Math.hypot(s[k].x, s[k].y), u = { x: s[k].x / peak, y: s[k].y / peak };
  // Let-go: the last moment after the peak that it was still within 90 % of it
  let go = k;
  while (go + 1 < s.length && Math.hypot(s[go + 1].x, s[go + 1].y) >= 0.9 * peak) go++;
  const after = s.slice(go);
  // Recovered: from the first sample of the final stretch that stays within BAND (at least SETTLE_MS of it)
  let j = after.length - 1;
  while (j >= 0 && Math.hypot(after[j].x, after[j].y) <= BAND) j--;
  const inBand = j < after.length - 1 ? after.at(-1).t - after[j + 1].t : 0;
  const tr = inBand >= SETTLE_MS ? (after[j + 1].t - s[go].t) / 1000 : null;
  const minP = Math.min(...after.map(q => q.x * u.x + q.y * u.y));
  const os = Math.max(0, -minP) / peak * 100;
  return { ...p, peak, side: sideOf(u.x, u.y), tr, os, pass: tr != null && tr <= REQ_T && os <= REQ_OS };
}

export function initShowcase({ send, link, view }) {
  const panel = $('swPanel'), stage = $('swStage');
  let open = false, clean = false;
  let cfg = null, calOn = null, pidReply = null, flying = null;
  let armed = false, fwAct = null, lastThr = 0, lastSample = 0;
  let checks = [false, false, false, false];
  let killOk = false;                                   // kill switch box: throttle above THR_SAFE
  let opt = { thr: 50, mode: 'pid', prog: 'pid', pattern: 'both', custom: { ...TUNED }, ...load(KEY_OPT, {}) };
  opt.thr = clampThr(opt.thr); if (opt.thr > THR_SAFE) opt.thr = THR_SAFE;
  if (!MODES[opt.mode]) opt.mode = 'pid';
  if (!PROGS[opt.prog]) opt.prog = 'pid';
  if (!PATTERNS[opt.pattern]) opt.pattern = 'both';
  let phase = 'idle';                                   // idle | arming | flying | stopped ('flying' = any show running)
  let sweeping = false, sweepNow = null, sweepNext = 'circle', moves = 0, sweepT = 0, sweepDog = 0;
  let note = '', noteWarn = false, copied = 0;
  let beat = 0, staleIv = 0, cancelers = [], aborted = false;
  let live = { tx: null, ty: null, gx: null, gy: null };
  let session = null;                                   // { t, fw, pushes: [], samples: [] }
  let last = load(KEY_LAST, null);
  let push = null;                                      // the push in progress { t0, samples, mode, gains, thr }
  const calm = [];                                      // [t, x, y] outside pushes, last HOLD_S s

  const gainsOf = m => (m === 'custom' ? opt.custom : MODES[m].g);
  const gainsOk = g => [g.kp, g.kd, g.ki].every(v => Number.isFinite(v) && v >= 0) && g.kp <= 10 && g.kd <= 3 && g.ki <= 3;
  const pidCmd = g => `PID ${+g.kp.toFixed(3)} ${+g.kd.toFixed(3)} ${+g.ki.toFixed(3)}`;
  const busy = () => phase === 'flying' || phase === 'arming';
  const P = () => PROGS[opt.prog];
  const watching = () => (phase === 'flying' && opt.prog === 'pid') || (open && link().demo);

  // ---------- Stage: the 3D rocket (borrowed from the Bench), the cards, the tilt chart ----------
  const X = getComputedStyle(document.documentElement).getPropertyValue('--pitch').trim();
  const Y = getComputedStyle(document.documentElement).getPropertyValue('--yaw').trim();
  const chart = new Chart($('swChart'), { title: 'Tilt', sub: '10 s · dashed: ±2° band', unit: '°', symmetric: true, minRange: 6,
    series: [{ id: 'x', label: 'X', color: X }, { id: 'y', label: 'Y', color: Y }], refs: [{ y: BAND }, { y: -BAND }], empty: 'Waiting for the Nano' });
  let raf = 0;
  function loop(now) {
    raf = open ? requestAnimationFrame(loop) : 0;
    if (!open) return;
    chart.draw(now);
  }

  // ---------- Firmware lines ----------
  function handle(line) {
    const p = line.split(',');
    if (p[0] === 'CFG') cfg = { xc: +p[1], yc: +p[2], xd: +p[3], yd: +p[4], tx: +p[5], ty: +p[6], spg: +p[7], spgy: p.length >= 13 ? +p[12] : +p[7] };
    else if (p[0] === 'CAL' && p[1] === 'ON') { calOn = true; if (open && !busy() && opt.prog === 'pid') send('RUN'); }
    else if (p[0] === 'CAL' && p[1] === 'OFF') calOn = false;
    else if (p[0] === 'CAL' && p.length >= 5) {
      // Calibration telemetry: CAL,xServo,yServo,tiltX,tiltY[,rateX,rateY], the tilts before the level trim
      if (calOn !== true) { calOn = true; if (open && !busy() && opt.prog === 'pid') send('RUN'); }
      telemetry(+p[1], +p[2], +p[3] - (cfg?.tx || 0), +p[4] - (cfg?.ty || 0));
      return;
    }
    else if (p[0] === 'SWEEP' && p[1] === 'DONE') {
      if (sweeping && phase === 'flying') { clearTimeout(sweepDog); clearTimeout(sweepT); sweepT = setTimeout(nextSweep, SWEEP_GAP_MS); }
    }
    else if (p[0] === 'PID' && p.length >= 4) { pidReply = { kp: +p[1], kd: +p[2], ki: +p[3] }; flying = pidReply; }
    else if (p[0] === 'THR' && p[1] === 'CUT') {
      const why = { LINK: 'the Nano stopped hearing this page (0.5 s)', TILT: 'the rocket leaned past the tilt cut (40°; 35° before firmware v1.16.3)', MODE: 'the Nano changed mode' }[p[2]] || p[2];
      armed = false;
      if (busy()) abort(`Motor cut by the Nano: ${why}.`, true);
    } else if (p[0] === 'THR' && p.length >= 5) {
      armed = p[1] === 'ARMED'; fwAct = +p[3]; lastThr = performance.now();
      if (!armed && phase === 'flying' && P().motor) abort('Stopped: the motor was disarmed.', true);
    } else if (p[0] === 'ERR') {
      if (busy()) abort(`The Nano said "${line}".` + (/unknown command|ARM needs CAL|SWEEP/.test(line) ? ' Upload the latest firmware (firmware/nano_tvc).' : ''), true);
    }
    if (open) render();
  }
  // Nozzle angle from a servo position: deflection from that servo's centre (XC / YC), through its direction and ratio
  function telemetry(xs, ys, tx, ty) {
    const now = performance.now();
    live = { tx, ty, gx: (xs - (cfg?.xc ?? 90)) * (cfg?.xd || 1) / (cfg?.spg || 4), gy: (ys - (cfg?.yc ?? 90)) * (cfg?.yd || 1) / (cfg?.spgy || 4) };
    lastSample = now;
    if (!open) return;
    chart.push(now, { x: live.tx, y: live.ty });
    if (watching()) sample(now);
    renderSoon();
  }
  // Flight telemetry: roll,xServo,yServo,tiltX,tiltY[,rateX,rateY] (5 fields in Demo)
  document.addEventListener('tvc:line', ({ detail: line }) => {
    if (/^[A-Z]+,/.test(line)) return;
    const v = line.split(',').map(Number);
    if (v.length < 5 || v.slice(0, 5).some(x => !Number.isFinite(x))) return;
    calOn = false;
    telemetry(v[1], v[2], v[3], v[4]);
  });
  function onLink() {
    cfg = null; calOn = null; armed = false; fwAct = null; flying = null;
    sweeping = false; sweepNow = null; clearTimeout(sweepT); clearTimeout(sweepDog);
    if (busy()) abort('Link lost. The Nano cuts the motor by itself within 0.5 s.', true);
    if (open) render();
  }

  // ---------- Pushes and hold ----------
  function sample(now) {
    const m = Math.hypot(live.tx, live.ty);
    if (session && phase === 'flying' && session.samples.length < 60000)
      session.samples.push([Math.round(now - session.t0), +live.tx.toFixed(2), +live.ty.toFixed(2), +live.gx.toFixed(2), +live.gy.toFixed(2), armed ? fwAct ?? 0 : 0, opt.mode]);
    if (!push && m > PUSH_START) {
      push = { t0: now, at: session ? (now - session.t0) / 1000 : 0, mode: opt.mode, gains: { ...(flying || gainsOf(opt.mode)) }, thr: armed ? fwAct : null, samples: [] };
    }
    if (push) {
      push.samples.push({ t: now - push.t0, x: live.tx, y: live.ty });
      const s = push.samples;
      // Done once it has stayed in the band for SETTLE_MS after the peak, or after PUSH_MAX_MS of trying
      let inBand = 0;
      for (let i = s.length - 1; i >= 0 && Math.hypot(s[i].x, s[i].y) <= BAND; i--) inBand = s.at(-1).t - s[i].t;
      const peakAt = s.reduce((k, q, i) => (Math.hypot(q.x, q.y) > Math.hypot(s[k].x, s[k].y) ? i : k), 0);
      if (inBand >= SETTLE_MS || s.at(-1).t - s[peakAt].t > PUSH_MAX_MS) endPush();
      return;
    }
    calm.push([now, live.tx, live.ty]);
    while (calm.length && now - calm[0][0] > HOLD_S * 1000) calm.shift();
  }
  function endPush() {
    const r = scorePush(push);
    push = null;
    const keep = { ...r, samples: r.samples.filter((_, i) => i % 2 === 0) };
    if (session) session.pushes.push(keep);
    else if (link().demo) demoPushes.push(keep);
    render();
  }
  const demoPushes = [];
  function holdRms() {
    if (calm.length < 50) return null;
    const span = (calm.at(-1)[0] - calm[0][0]) / 1000;
    return { rms: Math.sqrt(calm.reduce((s, p) => s + p[1] ** 2 + p[2] ** 2, 0) / calm.length), span };
  }
  const pushes = () => session?.pushes || (link().demo ? demoPushes : last?.pushes || []);
  function byMode(list) {
    return MODE_KEYS.map(k => {
      const ps = list.filter(p => p.mode === k);
      return ps.length ? { k, n: ps.length, tr: median(ps.map(p => p.tr ?? 99)), os: median(ps.map(p => p.os)), pass: ps.filter(p => p.pass).length, slow: ps.some(p => p.tr == null) } : null;
    }).filter(Boolean);
  }

  // ---------- Arm, fly, stop ----------
  const wait = ms => new Promise((res, rej) => {
    if (aborted) { rej(ABORT); return; }
    const t = setTimeout(res, ms);
    cancelers.push(() => { clearTimeout(t); rej(ABORT); });
  });
  async function until(test, ms, what) {
    const t0 = performance.now();
    while (!test()) {
      if (performance.now() - t0 > ms) throw new Error(what);
      await wait(20);
    }
  }
  // Go to a show from wherever the Nano is: tear down what the show doesn't use, then set up what it needs
  async function enter(prog) {
    const S = PROGS[prog];
    phase = 'arming'; setNote('', false); render();
    if (sweeping && !S.sweep) stopSweep();
    if ((armed || beat) && (!S.motor || S.cal !== !!calOn)) stopMotor();   // CAL / RUN would cut it: stop it cleanly first
    if (S.cal) {
      if (calOn !== true) { send('CAL'); await until(() => calOn === true, REPLY_MS, 'The Nano did not enter calibration mode.'); }
    } else {
      if (calOn) { send('RUN'); await until(() => calOn === false, REPLY_MS, 'The Nano did not leave calibration mode.'); }
      send('FREE OFF');
      pidReply = null; send(pidCmd(gainsOf(opt.mode)));
      await until(() => pidReply, REPLY_MS, 'No reply to PID. Upload firmware v1.15.0 or newer (firmware/nano_tvc).');
    }
    if (S.motor && !armed) {
      send('ARM');
      await until(() => armed, REPLY_MS, 'No reply to ARM.');
      beat = setInterval(() => { if (armed) send(`THR ${opt.thr}`, true); }, HEARTBEAT_MS);
      send(`THR ${opt.thr}`, true);
    }
    if (!session) session = { t: Date.now(), t0: performance.now(), fw: link().fw, pushes: [], samples: [] };
    push = null; calm.length = 0;
    if (!staleIv) staleIv = setInterval(() => { if (phase === 'flying' && performance.now() - lastSample > STALE_MS) abort('Stopped: no telemetry from the Nano for 0.6 s.', true); }, 200);
    phase = 'flying';
    if (S.sweep && !sweeping) startSweep();
    render();
  }
  function start() {
    if (!ready()) return;
    aborted = false; cancelers = [];
    enter(opt.prog).catch(e => { if (e !== ABORT) abort(e.message || String(e), true); });
  }
  // ---------- Nozzle motion: SWEEP CIRCLE / CORNERS back to back (each about 3 s; the Nano says SWEEP,DONE) ----------
  function startSweep() { sweeping = true; moves = 0; sweepNext = opt.pattern === 'corners' ? 'corners' : 'circle'; nextSweep(); }
  function nextSweep() {
    clearTimeout(sweepT); clearTimeout(sweepDog);
    if (!sweeping || phase !== 'flying') return;
    const k = opt.pattern === 'both' ? sweepNext : opt.pattern;
    sweepNext = k === 'circle' ? 'corners' : 'circle';
    sweepNow = k; moves++;
    send(`SWEEP ${k === 'circle' ? 'CIRCLE' : 'CORNERS'}`);
    sweepDog = setTimeout(nextSweep, SWEEP_DOG_MS);   // no SWEEP,DONE (a lost line): go on anyway
    render();
  }
  function stopSweep() {
    clearTimeout(sweepT); clearTimeout(sweepDog);
    if (!sweeping) return;
    sweeping = false; sweepNow = null;
    if (link().port) send('SWEEP OFF');
  }
  function stopMotor() {
    clearInterval(beat); beat = 0;
    if (link().port && (armed || fwAct)) { send('THR 0'); send('DISARM'); }
    armed = false;
  }
  function abort(msg, warn = true) {
    if (!busy()) { if (msg) setNote(msg, warn); render(); return; }
    aborted = true;
    cancelers.forEach(c => c()); cancelers = [];
    stopSweep();
    stopMotor();
    clearInterval(staleIv); staleIv = 0;
    push = null;
    phase = 'stopped';
    saveLast();
    setNote(msg || 'Stopped.', warn);
    render();
  }
  function saveLast() {
    if (!session?.pushes.length) return;
    last = { t: session.t, fw: session.fw, pushes: session.pushes.map(p => ({ ...p, samples: [] })) };
    store(KEY_LAST, last);
  }
  function setNote(t, warn) { note = t; noteWarn = !!warn; }
  function setMode(m) {
    if (!MODES[m]) return;
    opt.mode = m; store(KEY_OPT, opt);
    const g = gainsOf(m);
    if (busy() && gainsOk(g)) send(pidCmd(g));
    render();
  }
  function setProg(k) {
    if (!PROGS[k] || k === opt.prog) return;
    opt.prog = k; store(KEY_OPT, opt);
    if (phase === 'arming') { abort(`Stopped: switched to ${PROGS[k].name} while starting. Press Start.`, false); return; }
    if (phase !== 'flying') { setNote('', false); render(); return; }
    // Never start the motor from a click on a show: from motor off it stops and waits for Start
    if (PROGS[k].motor && !armed) { abort(`Switched to ${PROGS[k].name}: press ${goLabel()} to start the motor.`, false); return; }
    aborted = false; cancelers = [];
    enter(k).catch(e => { if (e !== ABORT) abort(e.message || String(e), true); });
  }
  function setPattern(k) {
    if (!PATTERNS[k]) return;
    opt.pattern = k; store(KEY_OPT, opt);
    if (sweeping) sweepNext = k === 'corners' ? 'corners' : 'circle';   // takes over after the move in progress
    render();
  }
  function setThr(v) {
    v = clampThr(v);
    if (v > THR_SAFE && !killOk) { setNote(`Above ${THR_SAFE} %: tick "Kill switch wired" first.`, true); render(); return; }
    opt.thr = v; store(KEY_OPT, opt);
    if (phase === 'flying' && armed) send(`THR ${opt.thr}`, true);
    render();
  }
  const goLabel = () => (opt.prog === 'tvc' ? 'Start motion' : opt.prog === 'pid' ? 'Arm & fly' : 'Arm & run');

  // ---------- Open / close (tests.js closes the other tests first) ----------
  function show() {
    open = true; panel.hidden = false;
    $('swBtn').classList.add('on');
    if (link().port) { if (calOn && opt.prog === 'pid') send('RUN'); send('PID'); if (!cfg) send('GET'); }
    view?.borrow($('sw3d'));
    if (!raf) raf = requestAnimationFrame(loop);
    render();
  }
  function hide() {
    if (busy()) abort('Stopped: the test was closed.');
    setClean(false);
    view?.give();
    open = false; panel.hidden = true;
    $('swBtn').classList.remove('on');
  }
  function setClean(on) {
    clean = !!on && open;
    document.body.classList.toggle('sw-clean', clean);
    render();
  }
  $('swBtn').onclick = () => (open ? hide() : show());
  $('swClose').onclick = hide;
  $('swKill').onclick = () => abort('Stopped by you.', false);
  $('swStop').onclick = () => abort('Stopped by you.', false);
  $('swProgs').innerHTML = PROG_KEYS.map(k => `<button data-prog="${k}"><b>${PROGS[k].name}</b><small>${PROGS[k].motor ? 'motor on' : 'motor off'}</small></button>`).join('');
  $('swProgs').querySelectorAll('[data-prog]').forEach(b => { b.onclick = () => setProg(b.dataset.prog); });
  $('swPattern').innerHTML = Object.entries(PATTERNS).map(([k, n]) => `<button data-pat="${k}">${n}</button>`).join('');
  $('swPattern').querySelectorAll('[data-pat]').forEach(b => { b.onclick = () => setPattern(b.dataset.pat); });
  $('swStageStop').onclick = () => abort('Stopped by you.', false);
  $('swGo').onclick = start;
  $('swClean').onclick = () => setClean(true);
  $('swStageExit').onclick = () => setClean(false);
  document.addEventListener('keydown', e => {
    if (!open) return;
    const typing = e.target.matches?.('input[type=text], textarea');
    if (e.key === 'Escape') { if (busy()) abort('Stopped by you (Esc).', false); if (clean) setClean(false); else if (!busy()) hide(); return; }
    if (e.code === 'Space' && busy() && !typing) { e.preventDefault(); abort('Stopped by you (Space).', false); return; }
    if (typing || e.ctrlKey || e.metaKey || e.altKey) return;
    if (/^[1-5]$/.test(e.key) && opt.prog === 'pid') { setMode(MODE_KEYS[+e.key - 1]); return; }
    if (P().motor && (e.key === 'ArrowUp' || e.key === 'ArrowDown') && !e.target.matches?.('input[type=range]')) { e.preventDefault(); setThr(opt.thr + (e.key === 'ArrowUp' ? 5 : -5)); return; }
    if (e.key === 'f' || e.key === 'F') setClean(!clean);
  });
  document.addEventListener('visibilitychange', () => { if (document.hidden && busy()) abort('Stopped: the page was hidden.'); });
  document.querySelectorAll('.tab').forEach(b => b.addEventListener('click', () => { if (open && b.dataset.tab !== 'tests') hide(); }));

  panel.querySelectorAll('#swCheck input').forEach((c, i) => { c.onchange = () => { checks[i] = c.checked; render(); }; });
  $('swKillOk').onchange = e => { killOk = e.target.checked; if (!killOk && opt.thr > THR_SAFE) setThr(THR_SAFE); render(); };
  $('swThr').innerHTML = THR_PRESETS.map(v => `<button data-thr="${v}">${v}</button>`).join('');
  $('swThr').querySelectorAll('[data-thr]').forEach(b => { b.onclick = () => setThr(+b.dataset.thr); });
  $('swThrRange').oninput = e => setThr(+e.target.value);
  $('swModes').innerHTML = MODE_KEYS.map((k, i) => `<button data-mode="${k}" title="Key ${i + 1}"><b>${MODES[k].name}</b><small>${i + 1}</small></button>`).join('');
  $('swModes').querySelectorAll('[data-mode]').forEach(b => { b.onclick = () => setMode(b.dataset.mode); });
  const SL = { kp: [0, 6, 0.1], kd: [0, 2, 0.05], ki: [0, 1.5, 0.05] };
  for (const k of ['kp', 'kd', 'ki']) {
    const el = $('sw' + k[0].toUpperCase() + k[1]);
    [el.min, el.max, el.step] = SL[k].map(String);
    el.value = String(opt.custom[k]);
    let t = 0;
    el.oninput = () => {
      opt.custom[k] = +el.value; opt.mode = 'custom'; store(KEY_OPT, opt);
      clearTimeout(t); t = setTimeout(() => { if (busy()) send(pidCmd(opt.custom)); }, 120);   // not every slider step
      render();
    };
  }
  $('swCopyTuned').onclick = () => { opt.custom = { ...TUNED }; for (const k of ['kp', 'kd', 'ki']) $('sw' + k[0].toUpperCase() + k[1]).value = String(TUNED[k]); setMode('custom'); };
  $('swNew').onclick = () => { if (busy()) return; session = null; demoPushes.length = 0; calm.length = 0; push = null; phase = 'idle'; setNote('', false); render(); };
  $('swCsv').onclick = () => { const s = session || last; if (s?.pushes.length) download(`showcase_pushes_${stamp(s.t).replace(' ', '_').replace(':', '')}.csv`, pushCsv(s.pushes)); };
  $('swRaw').onclick = () => { if (session?.samples.length) download(`showcase_samples_${stamp(session.t).replace(' ', '_').replace(':', '')}.csv`, samplesCsv(session)); };
  $('swCopy').onclick = async () => {
    try { await navigator.clipboard.writeText(summary()); copied = Date.now(); render(); setTimeout(render, 1600); } catch {}
  };

  // ---------- Export ----------
  function pushCsv(ps) {
    const rows = ['push,time_s,mode,kp,kd,ki,throttle_pct,side,peak_deg,recover_s,overshoot_pct,pass'];
    ps.forEach((p, i) => rows.push([i + 1, f(p.at, 1), MODES[p.mode]?.short || p.mode, p.gains.kp, p.gains.kd, p.gains.ki, p.thr == null ? '' : f(p.thr, 0), p.side, f(p.peak, 1), p.tr == null ? 'none' : f(p.tr, 2), f(p.os, 0), p.pass ? 1 : 0].join(',')));
    return rows.join('\n') + '\n';
  }
  function samplesCsv(s) {
    return ['t_ms,tilt_x_deg,tilt_y_deg,gimbal_x_deg,gimbal_y_deg,throttle_pct,mode', ...s.samples.map(r => r.join(','))].join('\n') + '\n';
  }
  function summary() {
    const s = session || last, ps = pushes();
    const lines = [`Showcase (live PID), ${s ? stamp(s.t) : ''}${s?.fw ? ` · firmware v${s.fw}` : ''}`,
      `Requirement: back within ±${BAND}° in ≤ ${REQ_T} s, overshoot ≤ ${REQ_OS} %; hold ±${HOLD_REQ}° RMS`];
    const h = holdRms();
    if (h) lines.push(`Hold: ${f(h.rms, 2)}° RMS over the last ${f(h.span, 0)} s of calm flight`);
    for (const m of byMode(ps)) lines.push(`${MODES[m.k].short}: ${m.n} push${m.n > 1 ? 'es' : ''} · recover ${m.tr > PUSH_MAX_MS / 1000 ? 'not within 5 s' : f(m.tr, 2) + ' s'} (median) · overshoot ${f(m.os, 0)} % · ${m.pass}/${m.n} pass`);
    ps.forEach((p, i) => lines.push(`  ${i + 1}. ${MODES[p.mode]?.short || p.mode} · ${p.thr == null ? '' : f(p.thr, 0) + ' % · '}${p.side} ${f(p.peak, 1)}° → ${p.tr == null ? 'not back' : f(p.tr, 2) + ' s'} · overshoot ${f(p.os, 0)} %`));
    return lines.join('\n') + '\n\n' + pushCsv(ps);
  }

  // ---------- Render ----------
  const DASH = '—';
  const fwOld = fw => {
    const m = /^(\d+)\.(\d+)\.(\d+)$/.exec(fw || '');
    if (!m) return false;
    const v = m.slice(1).map(Number);
    for (let i = 0; i < 3; i++) if (v[i] !== MIN_FW[i]) return v[i] < MIN_FW[i];
    return false;
  };
  function setText(id, t) { const el = $(id); if (el.textContent !== t) el.textContent = t; }
  function setHtml(id, h) { const el = $(id); if (el.innerHTML !== h) el.innerHTML = h; }
  const ready = () => link().port && cfg && (!P().motor || checks.every(Boolean)) && !busy() && !(opt.prog === 'pid' && (fwOld(link().fw) || !gainsOk(gainsOf(opt.mode))));
  const sg = v => (v >= 0 ? '+' : '−') + Math.abs(v).toFixed(1);
  let soon = 0;
  function renderSoon() { if (!soon) soon = setTimeout(() => { soon = 0; render(); }, 100); }

  function render() {
    if (!open) return;
    const L = link(), b = busy();
    let msg = '';
    if (!L.port) msg = L.demo ? '' : 'Connect the Arduino to fly. Demo mode shows the views and scores the simulated gusts.';
    else if (opt.prog === 'pid' && fwOld(L.fw)) msg = `Firmware v${L.fw} can't run the motor in flight mode. Upload firmware v1.15.0 or newer (firmware/nano_tvc).`;
    else if (!cfg) msg = 'Waiting for the Nano. It restarts when the port opens and takes about 5 s to boot (keep the rocket still).';
    setText('swMsg', msg); $('swMsg').hidden = !msg;

    const md = MODES[opt.mode], g = gainsOf(opt.mode);
    const S = P(), pid = opt.prog === 'pid';
    setText('swState', phase === 'arming' ? 'Starting…' : phase === 'flying' ? (S.motor ? `${S.name} ${f(fwAct ?? opt.thr, 0)} %` : S.name) : phase === 'stopped' ? 'Stopped' : L.demo ? 'Demo' : S.name);
    // Show picker and the controls each show uses
    $('swProgs').querySelectorAll('[data-prog]').forEach(x => x.classList.toggle('on', x.dataset.prog === opt.prog));
    $('swPattern').querySelectorAll('[data-pat]').forEach(x => x.classList.toggle('on', x.dataset.pat === opt.pattern));
    setText('swProgNote', S.what);
    $('swSweepBox').hidden = !S.sweep;
    $('swThrBox').hidden = !S.motor;
    $('swCheck').hidden = !S.motor;
    $('swPidBox').hidden = $('swByModeBox').hidden = $('swCopyTuned').hidden = !pid;
    $('swState').className = b ? 'bad' : '';
    $('swKill').hidden = !b;
    panel.querySelectorAll('#swCheck input').forEach((c, i) => { c.checked = checks[i]; c.disabled = b; });
    $('swKillOk').checked = killOk;

    // Throttle
    $('swThr').querySelectorAll('[data-thr]').forEach(x => { x.classList.toggle('on', +x.dataset.thr === opt.thr); x.disabled = +x.dataset.thr > THR_SAFE && !killOk; });
    const r = $('swThrRange'); r.max = String(killOk ? THR_MAX : THR_SAFE); if (+r.value !== opt.thr) r.value = String(opt.thr);
    setText('swThrVal', `${opt.thr}`);
    // Modes and gains
    $('swModes').querySelectorAll('[data-mode]').forEach(x => x.classList.toggle('on', x.dataset.mode === opt.mode));
    $('swModes').querySelector('[data-mode="off"]').classList.add('warn');
    for (const k of ['kp', 'kd', 'ki']) setText('sw' + k[0].toUpperCase() + k[1] + 'V', f(opt.custom[k], 2));
    const sc = gainScale(opt.thr);
    setText('swGainNote', `${md.what} Flying with Kp ${f(g.kp, 2)} · Kd ${f(g.kd, 2)} · Ki ${f(g.ki, 2)}` +
      (g.kp > 0 ? ` (×${sc.toFixed(2)} for ${opt.thr} % thrust: a ${(10 / (g.kp * sc)).toFixed(1)}° lean is full gimbal).` : '.') +
      (flying && b ? ` On the Nano: ${flying.kp} · ${flying.kd} · ${flying.ki}.` : ''));
    $('swGo').disabled = !ready();
    setText('swGo', phase === 'arming' ? 'Starting…' : phase === 'flying' ? 'Running…' : goLabel());
    $('swStop').disabled = !b;
    setText('swNote', note);
    $('swNote').classList.toggle('cal-warn', noteWarn && !!note);
    const s = session || last, ps = pushes();
    $('swCsv').disabled = $('swCopy').disabled = !ps.length;
    $('swRaw').disabled = !session?.samples.length;
    $('swNew').disabled = b;
    setText('swCopy', Date.now() - copied < 1500 ? 'Copied ✓' : 'Copy summary');
    setText('swMeta', s ? `${session ? 'This session' : 'Last session'}: ${stamp(s.t)}${s.fw ? ` · firmware v${s.fw}` : ''} · ${ps.length} push${ps.length === 1 ? '' : 'es'}` : '');

    // Stage
    setText('swMode', pid ? md.short : S.short);
    $('swMode').className = 'sw-mode' + (pid && opt.mode === 'off' ? ' off' : '');
    setText('swStageThr', !S.motor ? 'Motor off' : b || armed ? `${f(fwAct ?? opt.thr, 0)} %` : `${opt.thr} % set`);
    setText('swStageGains', pid ? `Kp ${f(g.kp, 2)} · Kd ${f(g.kd, 2)} · Ki ${f(g.ki, 2)}` : S.sweep ? `${PATTERNS[opt.pattern]} · ±10°` : 'Nozzle straight');
    setText('swKeys', pid ? 'Space stop · 1–5 loop · Up / Down throttle · F view' : S.motor ? 'Space stop · Up / Down throttle · F view · drag to orbit' : 'Space stop · F view · drag to orbit');
    const m = live.tx != null ? Math.hypot(live.tx, live.ty) : null;
    setText('swTiltX', live.tx != null ? sg(live.tx) : DASH); setText('swTiltY', live.ty != null ? sg(live.ty) : DASH);
    setText('swGimX', live.gx != null ? sg(live.gx) : DASH); setText('swGimY', live.gy != null ? sg(live.gy) : DASH);
    const lp = ps.at(-1);
    setText('swPushBig', push ? `${f(Math.max(...push.samples.map(q => Math.hypot(q.x, q.y))), 1)}° …` : lp ? `${f(lp.peak, 1)}° → ${lp.tr == null ? 'not back' : f(lp.tr, 2) + ' s'}` : m != null && m > PUSH_START ? 'Pushed…' : 'Push it');
    setText('swPushSub', push ? 'recovering' : lp ? `${MODES[lp.mode]?.short || lp.mode} · ${lp.side} · overshoot ${f(lp.os, 0)} %${lp.thr != null ? ` · ${f(lp.thr, 0)} %` : ''}` : `Tip or tap it past ${PUSH_START}°: time back within ±${BAND}° and overshoot`);
    $('swPushBig').className = 'sw-big' + (!push && lp ? (lp.pass ? ' ok' : ' bad') : '');
    const h = holdRms();
    setText('swHold', h ? `±${f(h.rms, 2)}°` : DASH);
    setText('swHoldSub', h ? `RMS, last ${f(h.span, 0)} s of calm flight · req. ±${HOLD_REQ}°` : `RMS tilt between pushes · req. ±${HOLD_REQ}°`);
    $('swHold').className = 'sw-big' + (h ? (h.rms <= HOLD_REQ ? ' ok' : ' bad') : '');
    setText('swCard1L', pid ? 'Last push' : 'Nozzle');
    setText('swCard2L', pid ? 'Hold' : 'Throttle');
    if (!pid) {   // the other shows: what the nozzle and the motor are doing
      const running = phase === 'flying';
      setText('swPushBig', !S.sweep ? 'Straight' : sweepNow && running ? (sweepNow === 'circle' ? 'Circle' : 'Corners') : 'Ready');
      $('swPushBig').className = 'sw-big';
      setText('swPushSub', S.sweep ? (running ? `${moves} move${moves === 1 ? '' : 's'} · ${PATTERNS[opt.pattern]} · full ±10°` : `${PATTERNS[opt.pattern]}, full ±10°, repeating`) : 'held at centre, nothing steers');
      setText('swHold', S.motor ? (armed ? `${f(fwAct, 0)} %` : 'Off') : 'Off');
      $('swHold').className = 'sw-big' + (S.motor && armed ? ' ok' : '');
      setText('swHoldSub', S.motor ? `target ${opt.thr} % · Up / Down to change` : 'motor off in this show');
    }
    setHtml('swLog', ps.slice(-8).reverse().map((p, i) => `<li><span>#${ps.length - i}</span><span class="sw-tag${p.mode === 'off' ? ' off' : ''}">${MODES[p.mode]?.short || p.mode}</span><span>${p.side} ${f(p.peak, 1)}°</span><b class="${p.pass ? 'ok' : 'bad'}">${p.tr == null ? 'not back' : f(p.tr, 2) + ' s'}</b><span>${f(p.os, 0)} %</span></li>`).join('') || '<li class="empty">No pushes yet</li>');
    const bm = byMode(ps);
    setHtml('swByMode', bm.map(x => `<tr><td><span class="sw-tag${x.k === 'off' ? ' off' : ''}">${MODES[x.k].short}</span></td><td>${x.n}</td><td class="${x.tr <= REQ_T ? 'ok' : 'bad'}">${x.tr > PUSH_MAX_MS / 1000 ? '> 5' : f(x.tr, 2)}</td><td class="${x.os <= REQ_OS ? 'ok' : 'bad'}">${f(x.os, 0)}</td><td>${x.pass}/${x.n}</td></tr>`).join('') || `<tr><td colspan="5">${DASH}</td></tr>`);
    $('swStageStop').hidden = !b;
    $('swStageExit').hidden = !clean;
  }

  const level = () => (!open ? null : armed && fwAct != null && performance.now() - lastThr < 1000 ? fwAct / 85 : 0);
  return { handle, onLink, isOpen: () => open, close: hide, level, refresh: () => open && render() };
}
