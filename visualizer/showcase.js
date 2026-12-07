// Showcase tab: the demo surface, for filming and live demos. Four shows, switched live:
//   TVC motion      motor off; CAL, then SWEEP CIRCLE / SWEEP CORNERS over and over (firmware v1.7.0+): the nozzle
//                   sweeps its full ±GMAX.
//   Throttle        motor on, nozzle held straight: CAL, ARM, THR <pct> every HEARTBEAT_MS (v1.9.0+).
//   TVC + throttle  both of the above at once.
//   Live PID        the controller flies it (v1.15.0+): RUN, FREE OFF, PID <gains of the loop>, ARM, THR heartbeat.
//                   Loops: TVC OFF (gains 0, nozzle straight), P only, PD, PID (the tuned gains), Custom.
// Switching show while running goes straight there, except that it never starts the motor by itself: from a motor-off
// show to a motor show it stops and waits for Start. Leaving or entering CAL disarms first (the Nano would cut the motor
// on the mode change anyway), so going to or from Live PID restarts the motor.
// Hold: RMS tilt over the last HOLD_S seconds of calm Live PID flight. A lean past PUSH_START (a push) and the time
// until it is back within ±BAND for SETTLE_MS are left out, so pushing it around doesn't count against the hold.
// The stage is the Bench's 3D rocket (bench.js borrowView) with the rig hidden, while this tab is open.
// Safety: the Nano cuts the motor past its tilt cut (40° from v1.16.3), after 0.5 s without a line from this page, and on
// CAL / RUN / FREE ON; this page stops it on Stop / Space / Esc, leaving the tab, hiding the page, a lost link or stale
// telemetry. Throttle above 60 % needs the kill-switch box ticked.
import { Chart } from './tcharts.js';

const $ = id => document.getElementById(id);
const MIN_FW = [1, 15, 0];
const HEARTBEAT_MS = 150, REPLY_MS = 2500, STALE_MS = 600;
const PUSH_START = 5, BAND = 2, SETTLE_MS = 500, PUSH_MAX_MS = 5000, HOLD_S = 30, HOLD_REQ = 2;
const THR_MIN = 20, THR_MAX = 80, THR_SAFE = 60, THR_PRESETS = [25, 40, 50, 60, 70, 80];
const THRUST_MAX_G = 220, THRUST_REF_G = 150;
const TUNED = { kp: 2.5, kd: 0.9, ki: 0.3 };                 // ST-2, 2026-12-06: 8/8 releases at 60 %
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
    what: 'The controller flies it: push it and it comes back. Hold shows how still it stays between pushes.' },
};
const PROG_KEYS = ['tvc', 'thr', 'both', 'pid'];
const PATTERNS = { both: 'Circle + corners', circle: 'Circle', corners: 'Corners' };
const SWEEP_GAP_MS = 250, SWEEP_DOG_MS = 6000;
const KEY_OPT = 'tvc-showcase-options';
const ABORT = Symbol('abort');

function load(key, fallback) { try { return JSON.parse(localStorage.getItem(key)) ?? fallback; } catch { return fallback; } }
function store(key, v) { try { localStorage.setItem(key, JSON.stringify(v)); return true; } catch { return false; } }
const f = (v, d = 1) => (v == null || !Number.isFinite(v) ? '' : v.toFixed(d));
const gainScale = pct => THRUST_REF_G / Math.max(THRUST_MAX_G * pct / 100, 50);
const clampThr = v => Math.max(THR_MIN, Math.min(THR_MAX, Math.round(v)));

export function initShowcase({ send, link, view }) {
  const main = $('showMain');
  let open = false, clean = false;
  let cfg = null, calOn = null, pidReply = null, flying = null;
  let armed = false, fwAct = null, fwTgt = null, lastThr = 0, lastSample = 0;
  const checks = [false, false, false, false];
  let killOk = false;                                   // kill switch box: throttle above THR_SAFE
  let opt = { thr: 50, mode: 'pid', prog: 'pid', pattern: 'both', custom: { ...TUNED }, ...load(KEY_OPT, {}) };
  opt.thr = clampThr(opt.thr); if (opt.thr > THR_SAFE) opt.thr = THR_SAFE;
  if (!MODES[opt.mode]) opt.mode = 'pid';
  if (!PROGS[opt.prog]) opt.prog = 'pid';
  if (!PATTERNS[opt.pattern]) opt.pattern = 'both';
  let phase = 'idle';                                   // idle | arming | flying | stopped ('flying' = any show running)
  let note = '', noteWarn = false, copied = 0;
  let beat = 0, staleIv = 0, cancelers = [], aborted = false;
  let sweeping = false, sweepNow = null, sweepNext = 'circle', moves = 0, sweepT = 0, sweepDog = 0;
  let live = { tx: null, ty: null, gx: null, gy: null };
  let push = null;                                      // a push in progress { t0, samples }: left out of the hold
  const calm = [];                                      // [t, x, y] of calm Live PID flight, last HOLD_S s
  let started = null;                                   // when the current show started (for the summary)

  const gainsOf = m => (m === 'custom' ? opt.custom : MODES[m].g);
  const gainsOk = g => [g.kp, g.kd, g.ki].every(v => Number.isFinite(v) && v >= 0) && g.kp <= 10 && g.kd <= 3 && g.ki <= 3;
  const pidCmd = g => `PID ${+g.kp.toFixed(3)} ${+g.kd.toFixed(3)} ${+g.ki.toFixed(3)}`;
  const busy = () => phase === 'flying' || phase === 'arming';
  const P = () => PROGS[opt.prog];
  const watching = () => (phase === 'flying' && opt.prog === 'pid') || (open && link().demo);

  // ---------- Charts: tilt, nozzle, throttle (and the clean view's own tilt chart) ----------
  const css = n => getComputedStyle(document.documentElement).getPropertyValue(n).trim();
  const X = css('--pitch'), Y = css('--yaw'), N = css('--muted');
  const xy = [{ id: 'x', label: 'X', color: X }, { id: 'y', label: 'Y', color: Y }];
  const C = {
    tilt: new Chart($('swCTilt'), { title: 'Tilt', sub: '10 s · dashed: ±2°', unit: '°', symmetric: true, minRange: 4, series: xy, refs: [{ y: BAND }, { y: -BAND }], empty: 'Waiting for the Nano' }),
    gim: new Chart($('swCGim'), { title: 'Nozzle', sub: 'From the servo position · 10 s', unit: '°', symmetric: true, minRange: 4, series: xy, empty: 'Waiting for the Nano' }),
    thr: new Chart($('swCThr'), { title: 'Throttle', sub: '30 s', unit: '%', span: 30, yMin: 0, yMax: 90,
      series: [{ id: 'a', label: 'Actual', color: X }, { id: 't', label: 'Target', color: N, dash: true }], empty: 'Motor off' }),
    clean: new Chart($('swChart'), { title: 'Tilt', sub: '10 s · dashed: ±2° band', unit: '°', symmetric: true, minRange: 6, series: xy, refs: [{ y: BAND }, { y: -BAND }], empty: 'Waiting for the Nano' }),
  };
  let raf = 0;
  function loop(now) {
    raf = open ? requestAnimationFrame(loop) : 0;
    if (!open) return;
    for (const c of Object.values(C)) c.draw(now);
  }

  // ---------- Firmware lines (bench.js passes every CAL / CFG / THR / PID / SWEEP / ERR line) ----------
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
      armed = false; fwAct = 0; fwTgt = 0;
      if (busy()) abort(`Motor cut by the Nano: ${why}.`, true);
    } else if (p[0] === 'THR' && p.length >= 5) {
      armed = p[1] === 'ARMED'; fwTgt = armed ? +p[2] : 0; fwAct = armed ? +p[3] : 0; lastThr = performance.now();
      if (open) C.thr.push(lastThr, { a: fwAct, t: fwTgt });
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
    C.tilt.push(now, { x: live.tx, y: live.ty });
    C.clean.push(now, { x: live.tx, y: live.ty });
    C.gim.push(now, { x: live.gx, y: live.gy });
    if (!armed && now - lastThr > 400) { C.thr.push(now, { a: 0, t: 0 }); lastThr = now; }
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
    cfg = null; calOn = null; armed = false; fwAct = fwTgt = null; flying = null;
    sweeping = false; sweepNow = null; clearTimeout(sweepT); clearTimeout(sweepDog);
    if (busy()) abort('Link lost. The Nano cuts the motor by itself within 0.5 s.', true);
    if (open) render();
  }

  // ---------- Hold: calm flight only (pushes left out) ----------
  function sample(now) {
    const m = Math.hypot(live.tx, live.ty);
    if (!push && m > PUSH_START) push = { t0: now, samples: [] };
    if (push) {
      push.samples.push({ t: now - push.t0, x: live.tx, y: live.ty });
      const s = push.samples;
      let inBand = 0;
      for (let i = s.length - 1; i >= 0 && Math.hypot(s[i].x, s[i].y) <= BAND; i--) inBand = s.at(-1).t - s[i].t;
      if (inBand >= SETTLE_MS || s.at(-1).t > PUSH_MAX_MS + 2000) push = null;
      return;
    }
    calm.push([now, live.tx, live.ty]);
    while (calm.length && now - calm[0][0] > HOLD_S * 1000) calm.shift();
  }
  function holdRms() {
    if (calm.length < 50) return null;
    const span = (calm.at(-1)[0] - calm[0][0]) / 1000;
    return { rms: Math.sqrt(calm.reduce((s, p) => s + p[1] ** 2 + p[2] ** 2, 0) / calm.length), span };
  }

  // ---------- Start, switch, stop ----------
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
    push = null; calm.length = 0; started = Date.now();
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
  // Nozzle motion: SWEEP CIRCLE / CORNERS back to back (each about 3 s; the Nano says SWEEP,DONE)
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
    setNote(msg || 'Stopped.', warn);
    render();
  }
  function setNote(t, warn) { note = t; noteWarn = !!warn; }
  const goLabel = () => (opt.prog === 'tvc' ? 'Start motion' : opt.prog === 'pid' ? 'Arm & fly' : 'Arm & run');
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
  function setMode(m) {
    if (!MODES[m]) return;
    opt.mode = m; store(KEY_OPT, opt);
    const g = gainsOf(m);
    if (busy() && opt.prog === 'pid' && gainsOk(g)) send(pidCmd(g));
    render();
  }
  function setThr(v) {
    v = clampThr(v);
    if (v > THR_SAFE && !killOk) { setNote(`Above ${THR_SAFE} %: tick "Kill switch wired" first.`, true); render(); return; }
    opt.thr = v; store(KEY_OPT, opt);
    if (phase === 'flying' && armed) send(`THR ${opt.thr}`, true);
    render();
  }

  // ---------- The tab: open while Showcase is the tab on screen ----------
  function show() {
    if (open) return;
    open = true;
    if (link().port) { if (calOn && opt.prog === 'pid') send('RUN'); send('PID'); if (!cfg) send('GET'); }
    view?.borrow($('sw3d'));
    if (!raf) raf = requestAnimationFrame(loop);
    render();
  }
  function hide() {
    if (!open) return;
    if (busy()) abort('Stopped: you left the Showcase tab.');
    setClean(false);
    view?.give();
    open = false;
  }
  function setClean(on) {
    clean = !!on && open;
    document.body.classList.toggle('sw-clean', clean);
    render();
  }
  document.addEventListener('tvc:tab', ({ detail }) => (detail === 'show' ? show() : hide()));
  $('swKill').onclick = () => abort('Stopped by you.', false);
  $('swStop').onclick = () => abort('Stopped by you.', false);
  $('swStageStop').onclick = () => abort('Stopped by you.', false);
  $('swGo').onclick = start;
  $('swClean').onclick = () => setClean(true);
  $('swStageExit').onclick = () => setClean(false);
  $('swProgs').innerHTML = PROG_KEYS.map(k => `<button data-prog="${k}" role="tab"><b>${PROGS[k].name}</b><small>${PROGS[k].motor ? 'motor on' : 'motor off'}</small></button>`).join('');
  $('swProgs').querySelectorAll('[data-prog]').forEach(b => { b.onclick = () => setProg(b.dataset.prog); });
  $('swPattern').innerHTML = Object.entries(PATTERNS).map(([k, n]) => `<button data-pat="${k}">${n}</button>`).join('');
  $('swPattern').querySelectorAll('[data-pat]').forEach(b => { b.onclick = () => setPattern(b.dataset.pat); });
  document.addEventListener('keydown', e => {
    if (!open) return;
    const typing = e.target.matches?.('input[type=text], input[type=number], textarea');
    if (e.key === 'Escape') { if (busy()) abort('Stopped by you (Esc).', false); else if (clean) setClean(false); return; }
    if (e.code === 'Space' && busy() && !typing) { e.preventDefault(); abort('Stopped by you (Space).', false); return; }
    if (typing || e.ctrlKey || e.metaKey || e.altKey) return;
    const onRange = e.target.matches?.('input[type=range]');
    if (/^[1-5]$/.test(e.key) && opt.prog === 'pid') { setMode(MODE_KEYS[+e.key - 1]); return; }
    if ((e.key === 'ArrowLeft' || e.key === 'ArrowRight') && !onRange) {
      e.preventDefault();
      const i = PROG_KEYS.indexOf(opt.prog) + (e.key === 'ArrowRight' ? 1 : -1);
      if (i >= 0 && i < PROG_KEYS.length) setProg(PROG_KEYS[i]);
      return;
    }
    if (P().motor && (e.key === 'ArrowUp' || e.key === 'ArrowDown') && !onRange) { e.preventDefault(); setThr(opt.thr + (e.key === 'ArrowUp' ? 5 : -5)); return; }
    if (e.key === 'f' || e.key === 'F') setClean(!clean);
  });
  document.addEventListener('visibilitychange', () => { if (document.hidden && busy()) abort('Stopped: the page was hidden.'); });

  main.querySelectorAll('#swCheck input').forEach((c, i) => { c.onchange = () => { checks[i] = c.checked; if (checks.every(Boolean)) $('swCheckBox').open = false; render(); }; });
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
      clearTimeout(t); t = setTimeout(() => { if (busy() && opt.prog === 'pid') send(pidCmd(opt.custom)); }, 120);   // not every slider step
      render();
    };
  }
  $('swCopyTuned').onclick = () => { opt.custom = { ...TUNED }; for (const k of ['kp', 'kd', 'ki']) $('sw' + k[0].toUpperCase() + k[1]).value = String(TUNED[k]); setMode('custom'); };
  $('swCopy').onclick = async () => {
    try { await navigator.clipboard.writeText(summary()); copied = Date.now(); render(); setTimeout(render, 1600); } catch {}
  };
  function summary() {
    const S = P(), g = gainsOf(opt.mode), h = holdRms();
    const lines = [`Showcase · ${S.name}${link().fw ? ` · firmware v${link().fw}` : ''}${started ? ` · started ${new Date(started).toLocaleTimeString()}` : ''}`];
    if (S.motor) lines.push(`Throttle ${opt.thr} %`);
    if (S.sweep) lines.push(`Motion: ${PATTERNS[opt.pattern]}, full ±10°${moves ? ` · ${moves} moves` : ''}`);
    if (opt.prog === 'pid') {
      lines.push(`Loop ${MODES[opt.mode].name} · Kp ${f(g.kp, 2)} · Kd ${f(g.kd, 2)} · Ki ${f(g.ki, 2)}`);
      lines.push(h ? `Hold: ±${f(h.rms, 2)}° RMS over the last ${f(h.span, 0)} s of calm flight (need ±${HOLD_REQ}°)` : 'Hold: not enough calm flight yet');
    }
    return lines.join('\n') + '\n';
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
  const ready = () => link().port && cfg && (!P().motor || checks.every(Boolean)) && !busy() && !(opt.prog === 'pid' && (fwOld(link().fw) || !gainsOk(gainsOf(opt.mode))));
  const sg = v => (v >= 0 ? '+' : '−') + Math.abs(v).toFixed(1);
  // A control group the show doesn't use stays in place, dimmed, with its inputs disabled (nothing moves on a switch)
  function group(id, on) {
    const el = $(id);
    el.classList.toggle('sw-off', !on);
    el.querySelectorAll('button, input').forEach(i => { i.disabled = !on; });
  }
  let soon = 0;
  function renderSoon() { if (!soon) soon = setTimeout(() => { soon = 0; render(); }, 100); }

  function render() {
    if (!open) return;
    const L = link(), b = busy(), S = P(), pid = opt.prog === 'pid';
    let msg = '';
    if (!L.port) msg = L.demo ? '' : 'Connect the Arduino to run a show. Demo mode moves the 3D rocket and the charts.';
    else if (pid && fwOld(L.fw)) msg = `Firmware v${L.fw} can't run the motor in flight mode. Upload firmware v1.15.0 or newer (firmware/nano_tvc).`;
    else if (!cfg) msg = 'Waiting for the Nano. It restarts when the port opens and takes about 5 s to boot (keep the rocket still).';
    setText('swMsg', msg); $('swMsg').hidden = !msg;

    const md = MODES[opt.mode], g = gainsOf(opt.mode);
    setText('swState', phase === 'arming' ? 'Starting…' : phase === 'flying' ? (S.motor ? `Running · ${f(fwAct ?? opt.thr, 0)} %` : 'Running') : phase === 'stopped' ? 'Stopped' : L.demo ? 'Demo' : 'Ready');
    $('swState').className = 'sw-state' + (b ? ' bad' : '');
    $('swKill').disabled = !b;
    // Show tabs and the groups each show uses
    $('swProgs').querySelectorAll('[data-prog]').forEach(x => { const on = x.dataset.prog === opt.prog; x.classList.toggle('on', on); x.setAttribute('aria-selected', on); });
    $('swPattern').querySelectorAll('[data-pat]').forEach(x => x.classList.toggle('on', x.dataset.pat === opt.pattern));
    setText('swProgNote', S.what);
    group('swSweepBox', S.sweep);
    group('swThrBox', S.motor);
    group('swPidBox', pid);
    group('swCheckBox', S.motor && !b);
    main.querySelectorAll('#swCheck input').forEach((c, i) => { c.checked = checks[i]; });
    setText('swCheckN', `${checks.filter(Boolean).length}/4`);
    $('swCheckN').classList.toggle('ok', checks.every(Boolean));
    $('swKillOk').checked = killOk;

    // Throttle
    if (S.motor) $('swThr').querySelectorAll('[data-thr]').forEach(x => { x.disabled = +x.dataset.thr > THR_SAFE && !killOk; });
    $('swThr').querySelectorAll('[data-thr]').forEach(x => x.classList.toggle('on', +x.dataset.thr === opt.thr));
    const r = $('swThrRange'); r.max = String(killOk ? THR_MAX : THR_SAFE); if (+r.value !== opt.thr) r.value = String(opt.thr);
    setText('swThrVal', `${opt.thr}`);
    // Loop and gains
    $('swModes').querySelectorAll('[data-mode]').forEach(x => x.classList.toggle('on', x.dataset.mode === opt.mode));
    $('swModes').querySelector('[data-mode="off"]').classList.add('warn');
    for (const k of ['kp', 'kd', 'ki']) setText('sw' + k[0].toUpperCase() + k[1] + 'V', f(opt.custom[k], 2));
    const sc = gainScale(opt.thr);
    setText('swGainNote', `${md.what} Kp ${f(g.kp, 2)} · Kd ${f(g.kd, 2)} · Ki ${f(g.ki, 2)}` +
      (g.kp > 0 ? ` (×${sc.toFixed(2)} at ${opt.thr} %: a ${(10 / (g.kp * sc)).toFixed(1)}° lean is full nozzle).` : '.') +
      (flying && b && pid ? ` On the Nano: ${flying.kp} · ${flying.kd} · ${flying.ki}.` : ''));
    $('swGo').disabled = !ready();
    setText('swGo', phase === 'arming' ? 'Starting…' : phase === 'flying' ? 'Running…' : goLabel());
    $('swStop').disabled = !b;
    setText('swNote', note);
    $('swNote').classList.toggle('cal-warn', noteWarn && !!note);
    setText('swCopy', Date.now() - copied < 1500 ? 'Copied ✓' : 'Copy summary');

    // Stage
    setText('swMode', pid ? md.short : S.short);
    $('swMode').className = 'sw-mode' + (pid && opt.mode === 'off' ? ' off' : '');
    setText('swStageThr', !S.motor ? 'Motor off' : b || armed ? `${f(fwAct ?? opt.thr, 0)} %` : `${opt.thr} % set`);
    setText('swStageGains', pid ? `Kp ${f(g.kp, 2)} · Kd ${f(g.kd, 2)} · Ki ${f(g.ki, 2)}` : S.sweep ? `${sweepNow && phase === 'flying' ? (sweepNow === 'circle' ? 'Circle' : 'Corners') + ' now · ' : ''}${PATTERNS[opt.pattern]} · ±10°` : 'Nozzle straight');
    setText('swKeys', pid ? 'Space stop · ← → show · 1–5 loop · ↑ ↓ throttle · F view' : S.motor ? 'Space stop · ← → show · ↑ ↓ throttle · F view' : 'Space stop · ← → show · F view');
    const fresh = live.tx != null && performance.now() - lastSample < 1000;
    setText('swTiltX', fresh ? sg(live.tx) : DASH); setText('swTiltY', fresh ? sg(live.ty) : DASH);
    setText('swGimX', fresh ? sg(live.gx) : DASH); setText('swGimY', fresh ? sg(live.gy) : DASH);
    const h = pid || L.demo ? holdRms() : null;
    setText('swHold', h ? `±${f(h.rms, 2)}°` : DASH);
    setText('swHoldSub', !pid && !L.demo ? 'Live PID only' : h ? `RMS · last ${f(h.span, 0)} s calm · need ±${HOLD_REQ}°` : `RMS between pushes · need ±${HOLD_REQ}°`);
    $('swHold').className = 'sw-big' + (h ? (h.rms <= HOLD_REQ ? ' ok' : ' bad') : '');
    $('swStageStop').hidden = !b || !clean;
    $('swStageExit').hidden = !clean;
  }

  const level = () => (!open ? null : armed && fwAct != null && performance.now() - lastThr < 1000 ? fwAct / 85 : 0);
  return { handle, onLink, isOpen: () => open, close: hide, level, refresh: () => open && render() };
}
