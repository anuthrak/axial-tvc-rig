// Tests → Laser: the CT-1 laser gimbal-accuracy test (firmware v1.14.0+, GIM command).
// A laser on the motor tube marks each commanded angle on a wall, or on the floor under the rig (nozzle down: both
// axes on one sheet of paper). Each dot's signed distance from the zero mark becomes atan(mm / pivot distance).
// Two sequences per axis:
//   Full   −10 → +10 (up) then +10 → −10 (down) in 2° steps, 22 points, then a 0° check dot (approached from below,
//          like the first 0°: if the two differ, the rocket or the paper moved). Backlash = max up/down difference.
//          Runs saved before v1.14.0 have 18 points (±8°) and still read correctly.
//   Quick  0, +6, 0, −6, 0: 5 points. Backlash = the two returns to 0 (from above vs from below).
// Two ways to take the marks:
//   Mark first (default)  the gimbal steps through and you only dot the paper (Space = next); the distances are typed
//                         into a table afterwards. Faster, so the rocket and the servos are held for less time.
//   Type as you go        type each distance before the gimbal moves on.
// Pass (both): max |measured − commanded| ≤ 1° and backlash ≤ 1° per axis. Results also give the gain on each side,
// the centre offset, the linkage ratio for gain 1.0, and what to fix.
// If the link drops or the Nano restarts (a power dip) mid-axis, the axis pauses and resumes from that point.
// Runs are kept in this browser and download as CSV (axis,cmd_deg,meas_deg,dir, as tests/ct1_laser_gimbal/laser_log.py).

const $ = id => document.getElementById(id);
const MIN_FW = [1, 14, 0];                    // ±10° travel (the full run steps to ±10°)
const SEQS = {
  full: [-10, -8, -6, -4, -2, 0, 2, 4, 6, 8, 10, 10, 8, 6, 4, 2, 0, -2, -4, -6, -8, -10],   // first 11 up, last 11 down
  quick: [0, 6, 0, -6, 0],
};
const SEQ8 = [-8, -6, -4, -2, 0, 2, 4, 6, 8, 8, 6, 4, 2, 0, -2, -4, -6, -8];               // full runs before v1.14.0
const QUICK_DIRS = ['start', 'up', 'down', 'down', 'up'];   // the way the gimbal came to each point
const SETTLE_MS = 600, REPLY_MS = 4000;
const LIMIT_ERR = 1.0, LIMIT_BACKLASH = 1.0, LEAN_MOVE = 0.3, DRIFT_MAX = 0.3, TYPO_DEG = 3;
const KEY_CUR = 'tvc-laser-current', KEY_HIST = 'tvc-laser-history', KEY_OPT = 'tvc-laser-options', KEY_PEND = 'tvc-laser-pending', HIST_MAX = 20;
const modeOf = run => (run?.mode === 'quick' ? 'quick' : 'full');
const legacy = run => modeOf(run) === 'full' && ['X', 'Y'].some(a => run?.meas?.[a]?.length === SEQ8.length);
const seqOf = run => (modeOf(run) === 'quick' ? SEQS.quick : legacy(run) ? SEQ8 : SEQS.full);
const dirsOf = run => (modeOf(run) === 'quick' ? QUICK_DIRS : seqOf(run).map((_, i, s) => (i < s.length / 2 ? 'up' : 'down')));
const hasCheck = run => modeOf(run) === 'full';          // full runs end with a 0° check dot

// ---------- Storage (this browser only; a download is the real record) ----------
function load(key, fallback) { try { return JSON.parse(localStorage.getItem(key)) ?? fallback; } catch { return fallback; } }
function store(key, v) { try { localStorage.setItem(key, JSON.stringify(v)); } catch {} }

// ---------- Formatting ----------
const DASH = '—';
const sdeg = v => (v == null || !Number.isFinite(v) ? DASH : (v >= 0 ? '+' : '−') + Math.abs(v).toFixed(2) + '°');
const cmdLabel = c => `${c > 0 ? '+' : c < 0 ? '−' : ''}${Math.abs(c)}°`;

// ---------- Results ----------
function axisStats(meas, seq, dirs, mode, check) {
  const n = seq.length;
  if (!meas || meas.length !== n || meas.some(v => v == null)) return null;
  let err = 0, errAt = 0, back = 0;
  for (let i = 0; i < n; i++) { const e = Math.abs(meas[i] - seq[i]); if (e > err) { err = e; errAt = i; } }
  const at = (c, d) => meas[seq.findIndex((s, i) => s === c && dirs[i] === d)];
  let gp, gm, zero, drift = null;
  if (mode === 'quick') {
    back = Math.abs(meas[2] - meas[4]);                     // 0 from above vs 0 from below
    zero = (meas[0] + meas[2] + meas[4]) / 3;
    gp = (meas[1] - meas[0]) / 6; gm = (meas[3] - meas[2]) / -6;
  } else {
    for (let i = 0; i < n / 2; i++) back = Math.max(back, Math.abs(meas[i] - meas[n - 1 - i]));   // same command, up vs down
    zero = (at(0, 'up') + at(0, 'down')) / 2;
    gp = ((at(6, 'up') + at(6, 'down')) / 2 - zero) / 6; gm = ((at(-6, 'up') + at(-6, 'down')) / 2 - zero) / -6;   // ±6, from the zero
    if (check != null) drift = Math.abs(check - at(0, 'up'));   // both 0° dots approached from below
  }
  return { err, errAt, back, gp, gm, zero, drift, gain: (gp + gm) / 2, pass: err <= LIMIT_ERR + 1e-9 && back <= LIMIT_BACKLASH + 1e-9 };
}
const runStats = (run, a) => axisStats(run.meas[a], seqOf(run), dirsOf(run), modeOf(run), run.check?.[a]);
function verdict(run) {
  const s = ['X', 'Y'].map(a => runStats(run, a));
  if (s.every(v => !v)) return null;
  return s.every(v => v && v.pass) ? 'PASS' : s.some(v => v && !v.pass) ? 'FAIL' : 'PART';
}
// The calibration each axis was measured with (it can change between axes: Calibrate → Save in between)
const cfgFor = (run, a) => run.cfgs?.[a] ?? run.cfg;
// Linkage ratio that would make the gain 1.0 (servo ° per gimbal °): current ÷ gain
const ratioFor = (run, a, s) => {
  const c = cfgFor(run, a), cur = a === 'X' ? c?.spg : (c?.spgy ?? c?.spg);
  return cur && s && s.gain > 0.2 ? cur / s.gain : null;
};
// Firmware servo limit either side of centre: 62° from v1.14.1, 45° before
const servoRange = fw => {
  const v = /^(\d+)\.(\d+)\.(\d+)$/.exec(fw || '')?.slice(1).map(Number);
  return v && (v[0] > 1 || (v[0] === 1 && (v[1] > 14 || (v[1] === 14 && v[2] >= 1)))) ? 62 : 45;
};
// What to do about it, most useful first
function advice(run) {
  const out = [];
  const seq = seqOf(run), dirs = dirsOf(run);
  for (const a of ['X', 'Y']) {
    const s = runStats(run, a);
    if (!s) continue;
    const r = ratioFor(run, a, s), before = out.length;
    // The firmware's servo limit caps the gimbal at range ÷ ratio: points past it all land at the same place
    const ca = cfgFor(run, a), spg = a === 'X' ? ca?.spg : (ca?.spgy || ca?.spg), cen = a === 'X' ? ca?.xc : ca?.yc;
    const range = servoRange(run.fw), reach = spg ? Math.min(range, 180 - (cen ?? 90), cen ?? 90) / spg : null;
    const capped = reach != null && Math.max(...seq.map(Math.abs)) > reach + 0.3;
    if (capped) out.push(`${a}: past about ±${reach.toFixed(1)}° the servo is at the firmware's ±${range}° servo limit (÷ ratio ${spg}), so the larger commands all land in the same place. That is the servo limit, not the mount.` +
      (range < 62 ? ' Firmware v1.14.1 raises the limit to ±62°.' : ` To reach ±10°, the ratio must be ${(range / 10).toFixed(1)} or less: move the pushrod to an outer hole on the servo horn.`));
    if (s.drift != null && s.drift > DRIFT_MAX)
      out.push(`${a}: the 0° check dot landed ${s.drift.toFixed(2)}° from the first 0° dot, so the rocket or the paper moved during the axis and every point is off by up to that much. Tape both down and run ${a} again.`);
    if (Math.abs(s.zero) > 0.5)
      out.push(`${a}: the centre sits ${sdeg(s.zero)} from the zero mark. Re-do the ${a} servo centre in Calibrate (or re-mark zero if the paper moved).`);
    if (Math.abs(s.gp - s.gm) > 0.1 && !(reach != null && reach < 6.3)) {
      const weak = s.gp < s.gm ? '+' : '−', offSq = cen != null && Math.abs(cen - 90) >= 15;
      out.push(`${a}: the ${weak}${a} side travels less (gain + ${s.gp.toFixed(2)}, − ${s.gm.toFixed(2)}). ` +
        (offSq ? `The servo centre is ${cen}° (${Math.abs(cen - 90)}° from square), and a horn that isn't square to the pushrod at centre moves one side less: re-seat the horn square on its spline to even it out, or accept it (the controller corrects the rest). If it flattens out near the end instead, look for binding.`
          : `If it is a straight line, it's the linkage geometry. If it flattens near the end, something limits that side: the gimbal touching the mount${a === 'X' ? ' (X clears only +10°)' : ''}, the linkage binding, or a horn slipping on its spline. Move it there by hand with the 12 V off and feel for it.`));
    }
    if (Math.abs(s.gain - 1) > 0.08 && r)
      out.push(`${a}: it moves ${s.gain.toFixed(2)}× the command on average. Set Linkage ratio ${a} to ${r.toFixed(1)} in Calibrate → Review, save, then run Quick to confirm.`);
    if (s.back > LIMIT_BACKLASH)
      out.push(`${a}: ${s.back.toFixed(2)}° of backlash (the same command lands differently going up and coming down). That is slop in the linkage: tighten the horn screw, check the ball links or clevis holes for play, and check the gimbal pivot screws.`);
    if (s.err > LIMIT_ERR && out.length === before && !capped)
      out.push(`${a}: the worst point is ${cmdLabel(seq[s.errAt])} coming ${dirs[s.errAt]} (${sdeg(run.meas[a][s.errAt] - seq[s.errAt])} off). Check that dot's measurement, then move the gimbal there by hand and feel for binding.`);
  }
  if (!out.length && verdict(run) === 'PASS') out.push('Nothing to fix. Download the CSV for the run sheet.');
  return out;
}
function csv(run) {
  const rows = ['axis,cmd_deg,meas_deg,dir'], seq = seqOf(run), dirs = dirsOf(run);
  for (const a of ['X', 'Y']) {
    const m = run.meas[a];
    if (!m || m.length !== seq.length || m.some(v => v == null)) continue;
    m.forEach((v, i) => rows.push(`${a},${seq[i]},${v.toFixed(2)},${dirs[i]}`));
  }
  return rows.join('\n') + '\n';
}
const stamp = t => {
  const d = new Date(t), p = n => String(n).padStart(2, '0');
  return `${d.getFullYear()}-${p(d.getMonth() + 1)}-${p(d.getDate())} ${p(d.getHours())}:${p(d.getMinutes())}`;
};
const surfName = run => (run.surface === 'floor' ? 'floor' : 'wall');
function summary(run) {
  const c = run.cfg, n = seqOf(run).length;
  const lines = [
    `CT-1 laser gimbal test (${modeOf(run) === 'quick' ? 'quick, 5 points' : `full, ${n} points`}), ${stamp(run.t)}`,
    `Firmware v${run.fw} · ${surfName(run)} ${run.dist} mm from the gimbal pivot`,
    c ? `Calibration: XC ${c.xc} YC ${c.yc} · XD ${c.xd > 0 ? '+1' : '-1'} YD ${c.yd > 0 ? '+1' : '-1'} · SPG X ${c.spg} Y ${c.spgy ?? c.spg} · SWAP ${c.swap} (${c.state})` : null,
  ];
  // An axis measured after the calibration changed: say what it was measured with
  for (const a of ['X', 'Y']) {
    const ca = run.cfgs?.[a];
    if (ca && c && JSON.stringify(ca) !== JSON.stringify(c)) lines.push(`Axis ${a} measured with: XC ${ca.xc} YC ${ca.yc} · SPG X ${ca.spg} Y ${ca.spgy ?? ca.spg} (${ca.state})`);
  }
  for (const a of ['X', 'Y']) {
    const s = runStats(run, a), r = ratioFor(run, a, s);
    lines.push(s ? `Axis ${a}: max error ${s.err.toFixed(2)}° (≤ ${LIMIT_ERR}) · backlash ${s.back.toFixed(2)}° (≤ ${LIMIT_BACKLASH}) · gain + ${s.gp.toFixed(2)} − ${s.gm.toFixed(2)}${r ? ` (ratio for 1.0: ${r.toFixed(1)})` : ''} · centre ${sdeg(s.zero)}${s.drift != null ? ` · 0° check ${s.drift.toFixed(2)}°` : ''} · ${s.pass ? 'PASS' : 'FAIL'}`
                 : `Axis ${a}: not tested`);
  }
  const v = verdict(run);
  lines.push(`Overall: ${v === 'PART' ? 'incomplete (one axis)' : v ?? 'not tested'}`);
  const adv = advice(run);
  if (adv.length) lines.push('', 'To do:', ...adv.map(t => `- ${t}`));
  return lines.filter(l => l != null).join('\n');
}
function download(run) {
  const a = document.createElement('a');
  a.href = URL.createObjectURL(new Blob([csv(run)], { type: 'text/csv' }));
  a.download = `t2_gimbal_${modeOf(run) === 'quick' ? 'quick_' : ''}${stamp(run.t).replace(' ', '_').replace(':', '')}.csv`;
  document.body.appendChild(a); a.click(); a.remove();
  setTimeout(() => URL.revokeObjectURL(a.href), 1000);
}

export function initLaser({ send, link, calib }) {
  const panel = $('lzPanel');
  let open = false, tab = 0;
  let cfg = null, calOn = false;
  let lean = null, lean0 = null;          // IMU lean now {x, y} (after the level trim), and at the start of the axis
  let opt = { mode: 'quick', surface: 'floor', entry: 'later', ...load(KEY_OPT, {}) };
  // The test being run. meas[axis] = the measured angles (deg) or null; check[axis] = the 0° check dot (full).
  const newRun = () => ({ id: Date.now(), t: Date.now(), dist: run?.dist || 1000, fw: '', cfg: null, mode: opt.mode, surface: opt.surface, meas: { X: null, Y: null }, check: {} });
  let run = null;
  run = load(KEY_CUR, null);
  if (!run?.meas) run = newRun();
  if (!run.mode) run.mode = 'full';       // runs saved before Quick existed
  if (!run.check) run.check = {};
  let history = load(KEY_HIST, []);
  // Live state of a running axis
  let axis = 'X';
  // idle | pre (moving to the point before the next one) | moving | settling | ready | measure (typing the marks in)
  // | paused (link lost / Nano restarted) | done | error
  let phase = 'idle';
  let idx = 0, redo = false, note = '', copied = 0, preNext = 0, sure = false;
  let work = null;         // the axis being measured (deg, check dot last); replaces run.meas[axis] once all are in
  let laterMm = null;      // Mark first: the typed distances, one per dot
  let entry = opt.entry === 'now' ? 'now' : 'later';   // fixed while an axis runs
  let settleTimer = 0, replyTimer = 0;
  let mmText = '';
  let distMsg = null;      // { text, warn } after the distance field is edited
  const SEQ = () => seqOf(run), N = () => SEQ().length, DIR = i => dirsOf(run)[i];
  const P = () => N() + (hasCheck(run) ? 1 : 0);          // points to visit, check dot included
  const cmdAt = i => (i < N() ? SEQ()[i] : 0);
  const isCheck = i => hasCheck(run) && i === N();
  const dirAt = i => (isCheck(i) ? 'up' : DIR(i));

  // Mark first: the dots already made survive a reload or closing the panel
  const pend = load(KEY_PEND, null);
  if (pend && pend.id === run.id && Array.isArray(pend.mm) && pend.mm.length === P()) {
    axis = pend.axis; entry = 'later'; laterMm = pend.mm; phase = 'measure';
  }
  const savePend = () => store(KEY_PEND, phase === 'measure' ? { id: run.id, axis, mm: laterMm } : null);

  $('lzDist').value = run.dist;

  // ---------- Firmware lines ----------
  function handle(line) {
    const p = line.split(',');
    if (p[0] === 'CFG' && p.length >= 10) {
      // CFG arrives at boot (or on GET, which this panel only sends on opening). Mid-axis it means the Nano restarted.
      if (running()) pause('The Nano restarted mid-axis (usually a power dip when the servos pull hard). Check the servo plugs and the 5 V, then Resume.');
      cfg = { xc: +p[1], yc: +p[2], xd: +p[3], yd: +p[4], tx: +p[5], ty: +p[6], spg: +p[7], swap: +p[8], state: p[9],
              spgy: p.length >= 13 ? +p[12] : +p[7] };   // Y linkage ratio, v1.11.0+
      if (open && !calOn) send('CAL');
    } else if (p[0] === 'CAL' && p[1] === 'ON') calOn = true;
    else if (p[0] === 'CAL' && p[1] === 'OFF') { calOn = false; if (open) send('CAL'); }   // e.g. Calibrate just closed
    else if (p[0] === 'CAL' && p.length >= 5) { calOn = true; if (cfg) lean = { x: +p[3] - cfg.tx, y: +p[4] - cfg.ty }; }
    else if (p[0] === 'GIM') arrived();
    else if (p[0] === 'ERR' && ['pre', 'moving'].includes(phase)) fail(`The Nano said "${line}". This test needs firmware v1.14.0 or newer.`);
    if (open) render();
  }
  function onLink() {
    cfg = null; calOn = false; lean = null;
    if (running()) pause('Link lost. Reconnect, then Resume: it carries on from this point.');
    if (open) render();
  }
  function pause(msg) {
    stopTimers(); calOn = false; redo = false; mmText = '';
    phase = 'paused'; note = msg;
  }

  // ---------- Moving the gimbal ----------
  function stopTimers() { clearTimeout(settleTimer); clearTimeout(replyTimer); }
  function gim(x, y) {
    send(`GIM ${x} ${y}`);
    clearTimeout(replyTimer);
    replyTimer = setTimeout(() => fail('No reply from the Nano. This test needs firmware v1.14.0 or newer (firmware/nano_tvc).'), REPLY_MS);
  }
  const gimAxis = c => (axis === 'X' ? gim(c, 0) : gim(0, c));
  function fail(msg) { stopTimers(); phase = 'error'; note = msg; render(); }
  function goPoint(i) {
    idx = i; phase = 'moving'; redo = false; mmText = ''; sure = false;
    gimAxis(cmdAt(i));
    render();
  }
  // Reach point i the way the sequence does: from the point before it (or from the centre for the first)
  function goFrom(i) {
    preNext = i; phase = 'pre'; redo = false; mmText = ''; sure = false;
    gimAxis(i === 0 ? 0 : cmdAt(i - 1));
    render();
  }
  function arrived() {
    clearTimeout(replyTimer);
    if (phase === 'pre') { goPoint(preNext); return; }
    if (phase !== 'moving') return;
    phase = 'settling';
    settleTimer = setTimeout(() => { phase = 'ready'; render(); focusInput(); }, SETTLE_MS);
  }
  function focusInput() {
    if (!open || tab !== 1) return;
    setTimeout(() => {
      if (phase === 'ready' && entry === 'now') $('lzMm').focus();
      else if (phase === 'ready') $('lzRec').focus();
      else if (phase === 'measure') panel.querySelector('#lzLaterRows input:placeholder-shown')?.focus();
    }, 0);
  }

  function start(a) {
    if (!calOn) return;
    axis = a;
    if (run.meas.X == null && run.meas.Y == null) { run.t = Date.now(); run.fw = link().fw; run.cfg = cfg && { ...cfg }; run.mode = opt.mode; run.surface = opt.surface; }
    run.cfgs = { ...run.cfgs, [a]: cfg && { ...cfg } };   // this axis's own calibration
    commitDist();
    entry = opt.entry === 'now' ? 'now' : 'later';
    work = Array(P()).fill(null);
    lean0 = lean && { ...lean };
    note = '';
    goFrom(0);   // from the centre (full: then out to −10, as the limit stops us approaching −10 from below)
  }
  function resume() {
    if (!calOn) return;
    note = '';
    goFrom(idx);
  }
  function stop() {
    stopTimers();
    if (running()) send('GIM 0 0');
    phase = 'idle'; note = 'Stopped. Nothing from that axis was kept.'; redo = false; work = null; laterMm = null;
    savePend();
    render();
  }

  const degFromMm = mm => Math.round(Math.atan(mm / run.dist) * 180 / Math.PI * 100) / 100;
  const parseText = text => {
    const t = String(text ?? '').trim().replace('−', '-').replace(',', '.');
    if (!/^[+-]?(\d+\.?\d*|\.\d+)$/.test(t)) return null;
    return Number(t);
  };
  const parseMm = () => parseText(mmText);
  const typo = (deg, i) => deg != null && Math.abs(deg - cmdAt(i)) > TYPO_DEG;

  // Type as you go: one value, then the gimbal moves on
  function record() {
    const mm = parseMm();
    if (phase !== 'ready' || mm == null) return;
    const deg = degFromMm(mm), at = redo ? idx - 1 : idx;
    if (typo(deg, at) && !sure) { sure = true; render(); return; }   // second Enter keeps it
    sure = false;
    if (redo) { work[at] = deg; redo = false; mmText = ''; render(); focusInput(); return; }
    work[idx] = deg;
    if (idx + 1 < P()) { goPoint(idx + 1); return; }
    finishAxis();
  }
  // Mark first: just the dot, then the next point
  function markNext() {
    if (phase !== 'ready' || entry !== 'later') return;
    note = '';
    if (idx + 1 < P()) { goPoint(idx + 1); return; }
    send('GIM 0 0');
    phase = 'measure'; laterMm = Array(P()).fill(''); sure = false; note = '';
    savePend();
    render(); focusInput();
  }
  function saveLater() {
    if (phase !== 'measure') return;
    const degs = laterMm.map(t => { const mm = parseText(t); return mm == null ? null : degFromMm(mm); });
    if (degs.some(v => v == null)) return;
    if (degs.some((d, i) => typo(d, i)) && !sure) { sure = true; render(); return; }
    work = degs;
    laterMm = null;
    finishAxis();
  }
  function finishAxis() {
    if (phase !== 'measure') send('GIM 0 0');
    run.meas[axis] = work.slice(0, N());
    if (hasCheck(run)) run.check[axis] = work[N()]; else delete run.check[axis];
    work = null; sure = false;
    phase = 'done'; note = '';
    savePend();
    archive();
    render();
  }
  function startRedo() {
    if (phase !== 'ready' || idx === 0) return;
    if (entry === 'later') { note = 'Cross out the last dot; the gimbal goes back to make it again.'; goFrom(idx - 1); return; }
    redo = !redo; mmText = ''; sure = false; render(); focusInput();
  }

  function save() { store(KEY_CUR, run); }
  // Every finished axis also updates this test's entry in the history
  function archive() {
    history = history.filter(h => h.id !== run.id);
    history.unshift(JSON.parse(JSON.stringify(run)));
    history = history.slice(0, HIST_MAX);
    store(KEY_HIST, history);
    save();
  }
  function newTest() {
    stopTimers(); phase = 'idle'; note = ''; redo = false; work = null; laterMm = null;
    run = newRun(); distMsg = null; save(); savePend();
    tab = 0; render();
  }

  // ---------- Open / close ----------
  function show() {
    if (calib.isOpen()) { calib.close(); if (calib.isOpen()) return; }   // unsaved calibration: let that panel ask first
    open = true;
    panel.hidden = false;
    $('lzBtn').classList.add('on');
    if (cfg && !calOn) send('CAL');
    else if (link().port && !cfg) send('GET');
    if (phase === 'measure') tab = 1;
    render();
  }
  function hide() {
    if (running() || phase === 'paused') stop();      // the marks typed in (measure) are kept
    stopTimers();
    open = false;
    panel.hidden = true;
    $('lzBtn').classList.remove('on');
    if (calOn) send('RUN');   // back to flight mode; RUN also centres and ends GIM
    calOn = false;
    if (phase !== 'idle' && phase !== 'measure') phase = 'idle';
  }
  $('lzBtn').onclick = () => (open ? hide() : show());
  $('lzClose').onclick = hide;
  document.addEventListener('keydown', e => {
    if (!open) return;
    if (e.key === 'Escape') { hide(); return; }
    // Space marks the dot (Mark first), unless typing in a field
    if (e.key === ' ' && tab === 1 && phase === 'ready' && entry === 'later' && !e.target.closest?.('input, select, textarea')) { e.preventDefault(); markNext(); }
  });

  function go(t) { tab = Math.max(0, Math.min(2, t)); render(); focusInput(); }
  panel.querySelectorAll('#lzTabs button').forEach(b => { b.onclick = () => go(+b.dataset.tab); });
  $('lzBack').onclick = () => go(tab - 1);
  $('lzNext').onclick = () => (tab === 2 ? hide() : go(tab + 1));

  // Setup
  // Mode and surface: fixed for a test once an axis has been measured (like the distance)
  panel.querySelectorAll('[data-lzmode]').forEach(b => { b.onclick = () => {
    if (distLocked()) return;
    opt.mode = run.mode = b.dataset.lzmode; store(KEY_OPT, opt); save(); render();
  }; });
  panel.querySelectorAll('[data-lzsurf]').forEach(b => { b.onclick = () => {
    if (distLocked()) return;
    opt.surface = run.surface = b.dataset.lzsurf; store(KEY_OPT, opt); save(); render();
  }; });
  panel.querySelectorAll('[data-lzentry]').forEach(b => { b.onclick = () => {
    if (busy()) return;
    opt.entry = entry = b.dataset.lzentry; store(KEY_OPT, opt); render();
  }; });
  // Pivot distance. It is fixed for a test once an axis has been measured with it (the angles depend on it),
  // and the field never quietly rewrites what was typed: a bad entry is explained and the old value kept.
  const DIST_MIN = 200, DIST_MAX = 5000;
  const distLocked = () => busy() || !!(run.meas.X || run.meas.Y);
  function checkDist(text) {
    const t = String(text).trim().replace(',', '.');
    if (!t) return { err: 'Type the distance in mm.' };
    if (!/^\d+(\.\d*)?$/.test(t)) return { err: 'Numbers only, in mm.' };
    const v = Number(t);
    if (v > 0 && v < 20) return { err: `That looks like metres. Type it in mm: ${t} m = ${Math.round(v * 1000)} mm.` };
    if (v < DIST_MIN || v > DIST_MAX) return { err: `Use ${DIST_MIN}–${DIST_MAX} mm (500–1000 mm is ideal).` };
    return { v: Math.round(v) };
  }
  function commitDist() {
    if (distLocked()) return;
    const c = checkDist($('lzDist').value);
    if (c.err) { distMsg = { text: `${c.err} Still using ${run.dist} mm.`, warn: true }; $('lzDist').value = run.dist; }
    else { run.dist = c.v; save(); distMsg = { text: `✓ Saved: ${run.dist} mm. Used for every point in this test.`, warn: false }; }
    render();
  }
  $('lzDist').oninput = () => {
    const c = checkDist($('lzDist').value);
    distMsg = c.err ? { text: c.err, warn: true } : { text: `Press Enter or click away to use ${c.v} mm.`, warn: false };
    render();
  };
  $('lzDist').onchange = commitDist;
  $('lzDist').onkeydown = e => { if (e.key === 'Enter') { e.preventDefault(); $('lzDist').blur(); } };
  const freeToShow = () => phase === 'idle' || phase === 'done' || phase === 'error';
  $('lzCentre').onclick = () => { if (freeToShow()) { phase = 'idle'; send('GIM 0 0'); } };
  $('lzShowX').onclick = () => { if (freeToShow()) { phase = 'idle'; send('GIM 6 0'); } };
  $('lzShowY').onclick = () => { if (freeToShow()) { phase = 'idle'; send('GIM 0 6'); } };
  // Measure
  panel.querySelectorAll('[data-lzaxis]').forEach(b => {
    b.onclick = () => { if (freeToShow()) { axis = b.dataset.lzaxis; phase = 'idle'; note = ''; render(); } };
  });
  $('lzStart').onclick = () => (phase === 'paused' ? resume() : busy() ? stop() : start(axis));
  $('lzMm').oninput = e => { mmText = e.target.value; sure = false; render(); };
  $('lzMm').onkeydown = e => { if (e.key === 'Enter') { e.preventDefault(); record(); } };
  $('lzRec').onclick = () => (phase === 'measure' ? saveLater() : entry === 'later' ? markNext() : record());
  $('lzRedo').onclick = () => (phase === 'paused' ? stop() : startRedo());
  // Mark first: the table of dots
  $('lzLaterRows').addEventListener('input', e => {
    const i = +e.target.dataset.i;
    if (!laterMm || !Number.isInteger(i)) return;
    laterMm[i] = e.target.value; sure = false;
    savePend(); render();
  });
  $('lzLaterRows').addEventListener('keydown', e => {
    if (e.key !== 'Enter' || !e.target.matches('input')) return;
    e.preventDefault();
    const next = panel.querySelector(`#lzLaterRows input[data-i="${+e.target.dataset.i + 1}"]`);
    if (next) next.focus(); else saveLater();
  });
  // Results
  $('lzCsv').onclick = () => download(run);
  $('lzCopy').onclick = async () => {
    try { await navigator.clipboard.writeText(summary(run) + '\n\n' + csv(run)); copied = Date.now(); render(); setTimeout(render, 1600); } catch {}
  };
  $('lzNew').onclick = newTest;
  $('lzHist').onclick = e => {
    const b = e.target.closest('[data-hist]');
    if (!b) return;
    const h = history.find(r => r.id === +b.dataset.hist);
    if (h) download(h);
  };

  // ---------- Render ----------
  const fwOld = fw => {
    const m = /^(\d+)\.(\d+)\.(\d+)$/.exec(fw || '');
    if (!m) return false;
    const v = m.slice(1).map(Number);
    for (let i = 0; i < 3; i++) if (v[i] !== MIN_FW[i]) return v[i] < MIN_FW[i];
    return false;
  };
  function setText(id, t) { const el = $(id); if (el.textContent !== t) el.textContent = t; }
  function setHtml(id, h) { const el = $(id); if (el.innerHTML !== h) el.innerHTML = h; }
  const esc = t => String(t).replace(/[&<>"]/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]));
  const running = () => ['pre', 'moving', 'settling', 'ready'].includes(phase);
  const busy = () => running() || phase === 'paused' || phase === 'measure';
  const leanMoved = () => (lean && lean0 ? Math.max(Math.abs(lean.x - lean0.x), Math.abs(lean.y - lean0.y)) : 0);
  const pointName = i => (isCheck(i) ? '0° check' : `${axis} ${cmdLabel(cmdAt(i))}`);
  // Live values of the axis in progress (deg), for the dots and the charts
  const liveWork = () => {
    if (phase === 'measure' && laterMm) return laterMm.map(t => { const mm = parseText(t); return mm == null ? null : degFromMm(mm); });
    return work;
  };

  function renderLater() {
    const box = $('lzLater'), on = phase === 'measure' && !!laterMm;
    box.hidden = !on;
    if (!on) { box.dataset.key = ''; return; }
    const key = `${run.id}-${axis}-${laterMm.length}-${run.dist}`;
    if (box.dataset.key !== key) {        // build once per axis, so typing keeps focus
      box.dataset.key = key;
      $('lzLaterRows').innerHTML = laterMm.map((t, i) =>
        `<tr><td>${i + 1}</td><td>${esc(pointName(i))} <small>${isCheck(i) ? 'from below' : dirAt(i)}</small></td>` +
        `<td><input data-i="${i}" type="text" inputmode="decimal" autocomplete="off" placeholder="mm" value="${esc(t)}"></td>` +
        `<td data-deg="${i}">${DASH}</td><td data-err="${i}"></td></tr>`).join('');
    }
    laterMm.forEach((t, i) => {
      const mm = parseText(t), deg = mm == null ? null : degFromMm(mm);
      const d = box.querySelector(`[data-deg="${i}"]`), e = box.querySelector(`[data-err="${i}"]`);
      const dt = deg == null ? DASH : sdeg(deg), et = deg == null ? '' : isCheck(i) ? '' : sdeg(deg - cmdAt(i));
      if (d.textContent !== dt) d.textContent = dt;
      if (e.textContent !== et) e.textContent = et;
      const cls = deg == null || isCheck(i) ? '' : typo(deg, i) ? 'warn' : Math.abs(deg - cmdAt(i)) <= LIMIT_ERR ? 'ok' : 'bad';
      e.className = d.className = cls;
      const inp = box.querySelector(`input[data-i="${i}"]`);
      if (document.activeElement !== inp && inp.value !== t) inp.value = t;
    });
  }

  function render() {
    if (!open) return;
    const L = link();
    let msg = '';
    if (!L.port) msg = L.demo ? 'The laser test needs the real Arduino. Stop the demo and connect it.' : 'Connect the Arduino to run the laser test.';
    else if (fwOld(L.fw)) msg = `Firmware v${L.fw} can't run the laser test. Upload firmware v1.14.0 or newer (firmware/nano_tvc): it moves the gimbal to ±10°.`;
    else if (!cfg) msg = 'Waiting for the Nano. It restarts when the port opens and takes about 5 s to boot (keep the rocket still).';
    // Results, and typing in marks already made, work offline. A paused axis shows why it paused.
    const offline = tab === 2 || phase === 'measure' || (phase === 'paused' && tab === 1);
    $('lzMsg').textContent = msg;
    $('lzMsg').hidden = !msg || tab === 2 || phase === 'measure';
    $('lzBody').hidden = !!msg && !offline;

    const mode = modeOf(run), quick = mode === 'quick', floor = run.surface === 'floor', surf = floor ? 'floor' : 'wall';
    const seq = SEQ(), n = seq.length, later = entry === 'later';
    const v = verdict(run);
    setText('lzState', v === 'PASS' ? 'Pass' : v === 'FAIL' ? 'Fail' : v === 'PART' ? '1 of 2 axes' : 'CT-1');
    $('lzState').className = v === 'PASS' ? 'ok' : v === 'FAIL' ? 'bad' : '';
    panel.querySelectorAll('#lzTabs button').forEach(b => b.classList.toggle('active', +b.dataset.tab === tab));
    $('lzTabs').querySelector('[data-tab="1"]').classList.toggle('done', v === 'PASS' || v === 'FAIL');
    panel.querySelectorAll('.lz-step').forEach(s => { s.hidden = +s.dataset.tab !== tab; });
    $('lzBack').disabled = tab === 0;
    setText('lzNext', tab === 2 ? 'Close' : 'Next');

    // Setup
    const idle = !busy();
    const locked = distLocked();
    panel.querySelectorAll('[data-lzmode]').forEach(b => { b.classList.toggle('on', b.dataset.lzmode === mode); b.disabled = locked; });
    panel.querySelectorAll('[data-lzsurf]').forEach(b => { b.classList.toggle('on', b.dataset.lzsurf === surf); b.disabled = locked; });
    panel.querySelectorAll('[data-lzentry]').forEach(b => { b.classList.toggle('on', b.dataset.lzentry === entry); b.disabled = !idle; });
    setHtml('lzAim', floor
      ? 'Rocket on the rig, nozzle down, hanging straight (Lean below near 0°). <b>Tape it so it can\'t swing</b> on the pivot. Tape a sheet of paper to the floor under the nozzle. Measure from the <b>gimbal pivot</b> (where the pivot screw axes cross) down to the floor, <b>not from the laser tip</b>.'
      : 'Square the rocket to a flat wall and tape the paper to it. Measure from the <b>gimbal pivot</b> (where the pivot screw axes cross) to the wall, <b>not from the laser tip</b>.');
    setText('lzDistLbl', `Gimbal pivot to ${surf}`);
    setText('lzPlan', (quick ? 'Quick: 0, +6°, 0, −6°, 0 per axis. 10 dots in all, about 3 minutes. Gives error, backlash (the two returns to 0) and the gain on each side.'
      : `Full: −10° → +10° and back in 2° steps, then a 0° check dot. ${2 * (n + 1)} dots in all. Gives the whole curve, and the check dot shows whether anything moved.`) +
      (later ? ' Mark first: you only dot the paper as it steps (Space = next) and measure the dots afterwards, so number each dot as you make it.'
        : ' Type as you go: measure each dot before the gimbal moves on.'));
    $('lzDist').disabled = locked;
    if (document.activeElement !== $('lzDist') && $('lzDist').value !== String(run.dist)) $('lzDist').value = run.dist;
    const ds = locked ? { text: `Locked at ${run.dist} mm: this test was measured with it. To change it, press New test on the Results tab.`, warn: false }
      : distMsg || { text: `Using ${run.dist} mm.`, warn: false };
    setText('lzDistSt', ds.text);
    $('lzDistSt').classList.toggle('cal-warn', ds.warn);
    setText('lzLean', lean ? `X ${sdeg(lean.x)} · Y ${sdeg(lean.y)}` : DASH);
    ['lzCentre', 'lzShowX', 'lzShowY'].forEach(id => { $(id).disabled = !idle || !calOn; });
    if (cfg) {
      setText('lzCfg', `SPG ${cfg.spg}/${cfg.spgy} · centres ${cfg.xc}°/${cfg.yc}°`);
      setText('lzCfgWarn', cfg.state === 'UNSAVED' ? 'The calibration has unsaved changes. The test measures what is on the Nano now. Save it in Calibrate first so the result matches flight.'
        : cfg.state === 'DEFAULT' ? 'Nothing is saved on the Nano yet, so this tests the default calibration. Run Calibrate and save first.' : '');
    }

    // Measure: axis picker
    panel.querySelectorAll('[data-lzaxis]').forEach(b => {
      const a = b.dataset.lzaxis, s = runStats(run, a);
      b.classList.toggle('active', a === axis);
      b.disabled = !idle;
      b.querySelector('small').textContent = s ? (s.pass ? '✓ Pass' : '✗ Fail') : 'Not run';
      b.querySelector('small').className = s ? (s.pass ? 'ok' : 'bad') : '';
    });
    setText('lzStart', phase === 'paused' ? `Resume ${axis}` : phase === 'measure' ? 'Discard' : running() ? 'Stop' : runStats(run, axis) ? `Run ${axis} again` : `Start ${axis}`);
    $('lzStart').classList.toggle('primary', !running() && phase !== 'measure');
    $('lzStart').disabled = (phase === 'paused' || idle) && !calOn;

    // Progress dots: one row up, one down (full; the check dot ends the down row), or one row (quick)
    const pts = P(), half = quick ? pts : n / 2;
    const dkey = `${mode}-${n}`;
    if ($('lzDots').dataset.key !== dkey) {
      $('lzDots').dataset.key = dkey;
      $('lzDots').innerHTML = quick ? '<span>Quick</span>' + '<i></i>'.repeat(n)
        : '<span>Up</span>' + '<i></i>'.repeat(half) + '<b></b><span>Down</span>' + '<i></i>'.repeat(half) + '<i class="chk"></i>';
      $('lzDots').style.gridTemplateColumns = `38px repeat(${quick ? n : half + 1}, minmax(0, 1fr))`;
    }
    $('lzDots').classList.toggle('quick', quick);
    const lw = liveWork();
    const m = busy() ? lw : run.meas[axis]?.length === n ? [...run.meas[axis], run.check?.[axis]] : null;
    const marked = busy() && later && phase !== 'measure';
    $('lzDots').querySelectorAll('i').forEach((d, i) => {
      const val = m?.[i];
      const chk = isCheck(i);
      d.className = (chk ? 'chk ' : '') + (marked ? (i < idx ? 'ok' : '') : val == null ? '' : chk ? 'ok' : Math.abs(val - cmdAt(i)) <= LIMIT_ERR ? 'ok' : 'bad');
      if (running() && i === (redo ? idx - 1 : idx)) d.classList.add('cur');
      if (phase === 'paused' && i === idx) d.classList.add('cur');
      d.title = `${chk ? '0° check' : `${cmdLabel(cmdAt(i))} ${dirAt(i)}`}` + (val == null ? '' : ` → ${sdeg(val)}`);
    });

    // Prompt
    const shown = redo ? idx - 1 : idx;
    const cmdTxt = pointName(shown), k = shown + 1;
    const filled = laterMm ? laterMm.filter(t => parseText(t) != null).length : 0;
    const prompts = {
      idle: runStats(run, axis) ? `Axis ${axis} done` : `Ready for axis ${axis}`,
      pre: 'Moving…', moving: `Moving to ${cmdTxt}…`, settling: `${cmdTxt} · settling…`,
      ready: redo ? `Re-measure ${cmdTxt}` : later ? `Dot ${k} · ${cmdTxt}` : `Mark the dot · ${cmdTxt}`,
      measure: `Measure the ${pts} dots · ${filled} of ${pts}`,
      paused: `Paused at dot ${idx + 1} · ${pointName(idx)}`,
      done: `Axis ${axis} done`, error: 'Stopped',
    };
    setText('lzPrompt', prompts[phase]);
    $('lzPrompt').classList.toggle('dim', phase === 'moving' || phase === 'settling' || phase === 'pre');
    const other = axis === 'X' ? 'Y' : 'X';
    const subs = {
      idle: runStats(run, axis) ? '' : `Pivot to ${surf}: ${run.dist} mm. Centre the gimbal, check the zero mark, then press Start ${axis}. ` +
        (quick ? 'It goes 0, +6°, 0, −6°, 0: 5 dots.' : `It steps −10° → +10° (up), back down to −10°, then a 0° check dot: ${pts} dots.`),
      pre: '', moving: '', settling: '',
      ready: redo ? `Type the distance for the mark you made at dot ${k} (the gimbal has moved on).`
        : later ? `Make dot ${k} and write ${k} next to it${isCheck(idx) ? ' (it should land on the first 0° dot)' : DIR(idx) === 'start' ? '' : ` · came ${DIR(idx)}`}. Then press Space or ${idx + 1 < pts ? 'Next dot' : 'Done marking'}.`
        : `Dot ${k} of ${pts}${isCheck(idx) ? ' · it should land on the first 0° dot' : DIR(idx) === 'start' ? '' : ` · came ${DIR(idx)}`} · ${surf} ${run.dist} mm. Mark the dot, measure from the zero mark along ${axis} (+ is the side the dot went for +${axis}), type mm, press Enter.`,
      measure: `The gimbal is back at centre and the Nano isn't needed now. Measure each numbered dot from the zero mark along ${axis} (+ is the side the dot went for +${axis}) and type the mm. Enter moves to the next row.`,
      paused: '',
      done: runStats(run, other) ? 'Both axes done. See Results.' : `Now axis ${other}: pick it above and press Start ${other}.`,
      error: '',
    };
    setText('lzSub', note || subs[phase]);
    $('lzSub').classList.toggle('cal-warn', phase === 'error' || phase === 'paused' || (!!note && phase !== 'done' && phase !== 'pre' && phase !== 'moving'));

    // Entry: Type as you go only
    const ready = phase === 'ready';
    $('lzEntry').hidden = later && !redo;
    $('lzEntry').classList.toggle('off', !ready);
    $('lzMm').disabled = !ready;
    if ($('lzMm').value !== mmText) $('lzMm').value = mmText;
    const mm = parseMm(), deg = mm == null ? null : degFromMm(mm), c = cmdAt(shown);
    setText('lzDeg', deg == null ? DASH : sdeg(deg));
    setText('lzErr', deg == null || isCheck(shown) ? '' : `error ${sdeg(deg - c)}`);
    $('lzErr').className = deg == null ? '' : Math.abs(deg - c) <= LIMIT_ERR ? 'ok' : 'bad';
    renderLater();

    // Warnings under the entry
    // Sign check: a negative command puts the dot on the − side. Warn (don't block) when the typed sign disagrees.
    // Lean check: the rocket moved on the pivot since the axis started, so the zero mark no longer holds.
    // Typo check: more than TYPO_DEG from the command needs a second Enter / Save.
    const wrongSign = ready && !later && mm != null && c !== 0 && Math.abs(deg) >= 0.3 && Math.sign(deg) !== Math.sign(c);
    const moved = running() && leanMoved() > LEAN_MOVE;
    const typoNow = ready && !later ? typo(deg, shown) : false;
    const laterTypos = phase === 'measure' && laterMm ? laterMm.map((t, i) => { const v2 = parseText(t); return v2 != null && typo(degFromMm(v2), i) ? i + 1 : 0; }).filter(Boolean) : [];
    setText('lzSign', [
      typoNow ? `That is ${Math.abs(deg - c).toFixed(1)}° from the command. ${sure ? 'Press Enter again to keep it.' : 'Check the number (mm, signed).'}` : '',
      wrongSign && !typoNow ? `${c < 0 ? 'Negative' : 'Positive'} command, so the dot should be on the ${c < 0 ? '−' : '+'} side. Forgot the ${c < 0 ? 'minus' : 'sign'}? Check, then Enter anyway if it really is.` : '',
      laterTypos.length ? `Dot${laterTypos.length > 1 ? 's' : ''} ${laterTypos.join(', ')} ${laterTypos.length > 1 ? 'are' : 'is'} more than ${TYPO_DEG}° from the command (amber). Check ${laterTypos.length > 1 ? 'them' : 'it'}${sure ? ', then press Save again to keep them.' : ': a missing minus or a misread ruler?'}` : '',
      moved ? `The rocket has moved ${leanMoved().toFixed(1)}° on the pivot since this axis started, so the dots are off by about that much. Tape it still, then Stop and start the axis again.` : '',
    ].filter(Boolean).join(' '));

    // Buttons
    const allIn = phase === 'measure' && laterMm && laterMm.every(t => parseText(t) != null);
    $('lzRec').disabled = phase === 'measure' ? !allIn : !ready || (!later || redo ? mm == null : false);
    setText('lzRec', phase === 'measure' ? (sure && laterTypos.length ? 'Save anyway' : 'Save axis')
      : later && !redo ? (idx + 1 < pts ? 'Next dot' : 'Done marking')
      : redo ? 'Replace' : idx === pts - 1 ? 'Record & finish' : 'Record & next');
    $('lzRedo').disabled = phase === 'paused' ? false : !ready || idx === 0;
    setText('lzRedo', phase === 'paused' ? 'Discard axis' : redo ? 'Cancel redo' : 'Redo last point');

    // Results tables
    const cls = (v2, cmd) => (v2 == null ? '' : Math.abs(v2 - cmd) <= LIMIT_ERR ? '' : ' class="bad"');
    let head, rows = [];
    if (quick) {
      head = '<tr><th>Point</th><th class="x">X</th><th class="x">X error</th><th class="y">Y</th><th class="y">Y error</th></tr>';
      for (let i = 0; i < n; i++) {
        const cmd = seq[i], cells = [`<td>${cmdLabel(cmd)} <small>${DIR(i)}</small></td>`];
        for (const a of ['X', 'Y']) {
          const mv = run.meas[a]?.length === n ? run.meas[a][i] : null;
          cells.push(`<td${cls(mv, cmd)}>${mv == null ? DASH : sdeg(mv)}</td><td${cls(mv, cmd)}>${mv == null ? DASH : sdeg(mv - cmd)}</td>`);
        }
        rows.push(`<tr>${cells.join('')}</tr>`);
      }
    } else {
      head = '<tr><th>Cmd</th><th class="x">X up</th><th class="x">X down</th><th class="y">Y up</th><th class="y">Y down</th></tr>';
      for (let i = 0; i < n / 2; i++) {
        const cmd = seq[i], cells = [`<td>${cmdLabel(cmd)}</td>`];
        for (const a of ['X', 'Y']) {
          const mm2 = run.meas[a]?.length === n ? run.meas[a] : null, up = mm2?.[i], dn = mm2?.[n - 1 - i];
          cells.push(`<td${cls(up, cmd)}>${up == null ? DASH : sdeg(up)}</td><td${cls(dn, cmd)}>${dn == null ? DASH : sdeg(dn)}</td>`);
        }
        rows.push(`<tr>${cells.join('')}</tr>`);
      }
      const ck = a => (run.check?.[a] == null ? DASH : sdeg(run.check[a]));
      if (run.check?.X != null || run.check?.Y != null) rows.push(`<tr><td>0° check</td><td>${ck('X')}</td><td></td><td>${ck('Y')}</td><td></td></tr>`);
    }
    setHtml('lzHead', head);
    setHtml('lzRows', rows.join(''));
    setText('lzAllSum', quick ? 'All 5 points per axis' : `All ${n} points per axis`);
    for (const a of ['X', 'Y']) {
      const s = runStats(run, a), r = ratioFor(run, a, s);
      setText(`lzE${a}`, s ? sdeg(s.err).replace('+', '') : DASH);
      setText(`lzB${a}`, s ? sdeg(s.back).replace('+', '') : DASH);
      setText(`lzG${a}`, s ? `+ ${s.gp.toFixed(2)} · − ${s.gm.toFixed(2)}` : DASH);
      setText(`lzR${a}`, r ? r.toFixed(1) : DASH);
      setText(`lzV${a}`, s ? (s.pass ? 'Pass' : 'Fail') : 'Not run');
      $(`lzE${a}`).className = s && s.err > LIMIT_ERR ? 'bad' : '';
      $(`lzB${a}`).className = s && s.back > LIMIT_BACKLASH ? 'bad' : '';
      $(`lzG${a}`).className = s && (Math.abs(s.gp - 1) > 0.1 || Math.abs(s.gm - 1) > 0.1) ? 'bad' : '';
      $(`lzV${a}`).className = 'cal-res ' + (s ? (s.pass ? 'ok' : 'bad') : '');
    }
    setText('lzOverall', v === 'PASS' ? 'PASS: both axes within 1°' : v === 'FAIL' ? 'FAIL: see what to fix' : v === 'PART' ? 'One axis done. Run the other one too.' : 'No axis measured yet.');
    $('lzOverall').className = 'lz-overall ' + (v === 'PASS' ? 'ok' : v === 'FAIL' ? 'bad' : '');
    const adv = advice(run);
    $('lzAdvBox').hidden = !adv.length;
    setHtml('lzAdv', adv.map(t => `<li>${esc(t)}</li>`).join(''));
    setText('lzAdvLbl', v === 'PASS' && adv.length === 1 ? 'Next' : 'What to fix');
    setText('lzMeta', run.fw ? `${stamp(run.t)} · ${quick ? 'quick' : 'full'} · firmware v${run.fw} · ${surf} ${run.dist} mm` : '');
    $('lzCsv').disabled = $('lzCopy').disabled = !v;
    setText('lzCopy', Date.now() - copied < 1500 ? 'Copied ✓' : 'Copy summary');
    $('lzNew').disabled = busy();

    const hist = history.map(h => {
      const hv = verdict(h);
      const ax = ['X', 'Y'].map(a => { const s = runStats(h, a); return `${a} ${s ? (s.pass ? '✓' : '✗') : '–'}`; }).join(' ');
      return `<li><span>${stamp(h.t)}${modeOf(h) === 'quick' ? ' · quick' : ''}</span><span class="${hv === 'PASS' ? 'ok' : hv === 'FAIL' ? 'bad' : ''}">${ax}</span><button data-hist="${h.id}">CSV</button></li>`;
    }).join('');
    setHtml('lzHist', hist || '<li class="empty">No finished runs yet.</li>');
  }

  // For the Tests charts: the sequence, the approach direction of each point, the runs (check dot left out)
  const data = () => ({ seq: SEQ(), dirs: dirsOf(run), run, work: liveWork()?.slice(0, N()) ?? null, axis, running: busy() });
  return { handle, onLink, isOpen: () => open, close: hide, data, refresh: () => open && render() };
}
