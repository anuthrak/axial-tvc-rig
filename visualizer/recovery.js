// Tests → Recovery: ST-2, the controller flying with the motor on (firmware v1.15.0: ARM / THR / PID in flight mode).
// "Tip it to 10°, let go: is it back within ±2° in under 2 s, with under 30 % overshoot?" (docs/design-notes.md)
//   arm       RUN (flight mode), FREE OFF, PID <kp kd ki>, ARM, then THR <pct> every HEARTBEAT_MS as the heartbeat.
//             The Nano's PID steers the gimbal; its gains scale with the real throttle (THRUST_REF_G / thrust).
//   hold      the person tips the rocket past HOLD_MIN and holds it still (within HOLD_BAND for HOLD_MS).
//   release   the tilt along the held direction drops RELEASE_DROP below the hold: the release is back-dated to the last
//             sample still at the hold, and the next WINDOW_MS are recorded from the flight telemetry (50 Hz while armed).
//   analyse   recover = time until |tilt| stays within BAND for the rest of the window; overshoot = how far past upright
//             along the held direction, as a share of the start; settles at = mean tilt along it over the last second.
// Gains can be changed while flying (Apply now): each release keeps the gains it flew with.
// Safety: the Nano cuts the motor past 40° of tilt (35° before v1.16.3), 0.5 s without a line from this page, on CAL / RUN / FREE ON, and
// here on Stop motor / Space / Esc, closing the panel, leaving the tab, hiding the page, a lost link or stale telemetry.

const $ = id => document.getElementById(id);
const MIN_FW = [1, 15, 0];
const HEARTBEAT_MS = 150, REPLY_MS = 2500, STALE_MS = 600;
const HOLD_MIN = 6, HOLD_BAND = 1.5, HOLD_MS = 400, RELEASE_DROP = 1.0, WINDOW_MS = 3000, PRE_MS = 300;
const BAND = 2, REQ_T = 2, REQ_OS = 30, SAT_DEG = 9.5;
const DEF_GAINS = { kp: 2.5, kd: 0.9, ki: 0.3 };             // firmware KP_G / KD_G / KI_G (v1.16.0: tuned in ST-2)
const THRUST_MAX_G = 220, THRUST_REF_G = 150;               // firmware gain scaling (linear in throttle, as on the Nano)
const KEY_CUR = 'tvc-recovery-current', KEY_HIST = 'tvc-recovery-history', KEY_OPT = 'tvc-recovery-options', HIST_MAX = 20;
const ABORT = Symbol('abort');

function load(key, fallback) { try { return JSON.parse(localStorage.getItem(key)) ?? fallback; } catch { return fallback; } }
function store(key, v) { try { localStorage.setItem(key, JSON.stringify(v)); return true; } catch { return false; } }
const stamp = t => {
  const d = new Date(t), p = n => String(n).padStart(2, '0');
  return `${d.getFullYear()}-${p(d.getMonth() + 1)}-${p(d.getDate())} ${p(d.getHours())}:${p(d.getMinutes())}`;
};
const mean = a => a.reduce((s, v) => s + v, 0) / (a.length || 1);
const median = a => { const s = a.filter(v => v != null && Number.isFinite(v)).sort((x, y) => x - y), n = s.length; return n ? (n % 2 ? s[(n - 1) / 2] : (s[n / 2 - 1] + s[n / 2]) / 2) : null; };
const f = (v, d = 1) => (v == null || !Number.isFinite(v) ? '' : v.toFixed(d));
const sideOf = u => (Math.abs(u.x) >= Math.abs(u.y) ? (u.x >= 0 ? '+X' : '−X') : (u.y >= 0 ? '+Y' : '−Y'));
const gainScale = pct => THRUST_REF_G / Math.max(THRUST_MAX_G * pct / 100, 50);

// ---------- One release ----------
// samples: [{ t (ms from the release), p (tilt along the held direction), c (across it), m (|tilt|), g (gimbal along it) }]
export function analyse(r) {
  const s = r.samples.filter(x => x.t >= 0);
  if (s.length < 10) return { ...r, tr: null, os: null, steady: null, pass: false };
  const last = s.at(-1).t;
  let k = s.length - 1;
  while (k >= 0 && s[k].m <= BAND) k--;
  const tr = k === s.length - 1 ? null : (k < 0 ? 0 : s[k + 1].t) / 1000;   // stays within BAND from here on
  const minP = Math.min(...s.map(x => x.p));
  const os = Math.max(0, -minP) / r.start * 100;
  const tail = s.filter(x => x.t >= last - 1000);
  const steady = mean(tail.map(x => x.p)), across = mean(tail.map(x => x.c));
  let cross = 0;
  for (let i = 1; i < s.length; i++) if (Math.sign(s[i].p) !== Math.sign(s[i - 1].p) && Math.abs(s[i].p - s[i - 1].p) > 0.2) cross++;
  const sat = s.filter(x => Math.abs(x.g) >= SAT_DEG).length / s.length * 100;
  const half = s.find(x => x.p <= r.start / 2);
  return { ...r, tr, os, steady, across, cross, sat, t50: half ? half.t / 1000 : null,
           pass: tr != null && tr <= REQ_T && os <= REQ_OS };
}
function sides(run) {
  const out = [];
  for (const side of ['+X', '−X', '+Y', '−Y']) {
    const rs = run.releases.filter(r => r.side === side);
    if (!rs.length) continue;
    // A release that never recovered counts as slower than any that did (99 s), so the median stays honest
    out.push({ side, n: rs.length, tr: median(rs.map(r => r.tr ?? 99)), os: median(rs.map(r => r.os)), steady: median(rs.map(r => r.steady)),
               pass: rs.filter(r => r.pass).length, slow: rs.some(r => r.tr == null) });
  }
  return out;
}
// What to change, most useful first
function advice(run) {
  const rs = run.releases;
  if (!rs.length) return [];
  const out = [], n = rs.length;
  const slow = rs.filter(r => r.tr == null || r.tr > REQ_T), overs = rs.filter(r => r.os > REQ_OS), osc = rs.filter(r => r.cross >= 3);
  const sat = median(rs.map(r => r.sat)), off = rs.filter(r => Math.abs(r.steady) > 1);
  const g = rs.at(-1).gains;
  if (osc.length > n / 3) out.push(`It swings back and forth (${osc.length} of ${n} releases cross upright 3+ times): the loop is too lively. Lower Kp by about a third (to ${f(g.kp * 0.67, 2)}) or raise Kd by half (to ${f(g.kd * 1.5, 2)}).`);
  else if (overs.length > n / 3) out.push(`Overshoot is over ${REQ_OS} % in ${overs.length} of ${n} releases: more damping. Raise Kd by about 30 % (to ${f(g.kd * 1.3, 2)}).`);
  if (slow.length > n / 3 && !(osc.length > n / 3)) {
    if (sat != null && sat > 50) out.push(`Too slow, and the gimbal sits at its ±10° limit for ${f(sat, 0)} % of each recovery: higher gains can't help, it needs more thrust. Try the next throttle up.`);
    else if (!(overs.length > n / 3)) out.push(`Too slow in ${slow.length} of ${n} releases: raise Kp by about 30 % (to ${f(g.kp * 1.3, 2)}). If it starts to overshoot, raise Kd with it.`);
  }
  if (off.length > n / 3) {
    const sd = median(off.map(r => r.steady));
    out.push(`It settles ${f(Math.abs(sd), 1)}° off upright: ${sd > 0 ? 'short of' : 'past'} upright on the side it started. Rebalance on the rig (Stability), or raise Ki a little (to ${f(Math.max(0.1, g.ki * 1.5), 2)}) so the controller trims it out.`);
  }
  const sd = sides(run), bad = sd.filter(x => x.pass < x.n);
  if (bad.length && bad.length < sd.length) out.push(`Only ${bad.map(x => x.side).join(', ')} ${bad.length > 1 ? 'fail' : 'fails'}: one side is weaker. Check the balance toward that side and the gimbal travel there (the Laser test showed the + ends fall short).`);
  if (!out.length && rs.every(r => r.pass)) out.push('Meets the requirement on every release. Save these gains in the firmware defaults (KP_G, KD_G, KI_G) so the next power-up starts with them.');
  return out;
}
function csv(run) {
  const rows = ['release,side,start_deg,kp,kd,ki,throttle_pct,recover_s,overshoot_pct,settles_deg,across_deg,crossings,gimbal_at_limit_pct,pass'];
  run.releases.forEach((r, i) => rows.push([i + 1, r.side, f(r.start, 2), r.gains.kp, r.gains.kd, r.gains.ki, f(r.thr, 1), r.tr == null ? 'none' : f(r.tr, 2), f(r.os, 1), f(r.steady, 2), f(r.across, 2), r.cross, f(r.sat, 0), r.pass ? 1 : 0].join(',')));
  return rows.join('\n') + '\n';
}
function samplesCsv(run) {
  const rows = ['release,side,t_ms,along_deg,across_deg,tilt_deg,gimbal_along_deg'];
  run.releases.forEach((r, i) => (r.samples || []).forEach(s => rows.push([i + 1, r.side, Math.round(s.t), f(s.p, 2), f(s.c, 2), f(s.m, 2), f(s.g, 2)].join(','))));
  return rows.join('\n') + '\n';
}
function summary(run) {
  const lines = [`ST-2 recovery, ${stamp(run.t)}`, `Firmware v${run.fw} · throttle ${run.thr} % · requirement: within ±${BAND}° in ≤ ${REQ_T} s, overshoot ≤ ${REQ_OS} %`];
  for (const x of sides(run)) lines.push(`${x.side}: ${x.n} release${x.n > 1 ? 's' : ''} · recover ${x.tr > WINDOW_MS / 1000 ? 'not within 3 s' : f(x.tr, 2) + ' s'} · overshoot ${f(x.os, 0)} % · settles ${f(x.steady, 1)}° · ${x.pass}/${x.n} pass`);
  run.releases.forEach((r, i) => lines.push(`  ${i + 1}. ${r.side} from ${f(r.start, 1)}° · Kp ${r.gains.kp} Kd ${r.gains.kd} Ki ${r.gains.ki} · recover ${r.tr == null ? '—' : f(r.tr, 2) + ' s'} · overshoot ${f(r.os, 0)} % · settles ${f(r.steady, 1)}° · ${r.pass ? 'pass' : 'fail'}`));
  const adv = advice(run);
  if (adv.length) lines.push('', 'To change:', ...adv.map(t => `- ${t}`));
  return lines.join('\n');
}
function download(name, text) {
  const a = document.createElement('a');
  a.href = URL.createObjectURL(new Blob([text], { type: 'text/csv' }));
  a.download = name;
  document.body.appendChild(a); a.click(); a.remove();
  setTimeout(() => URL.revokeObjectURL(a.href), 1000);
}
const fileStamp = run => stamp(run.t).replace(' ', '_').replace(':', '');
const noSamples = r => ({ ...r, releases: r.releases.map(x => ({ ...x, samples: [] })) });

export function initRecovery({ send, link }) {
  const panel = $('rcPanel');
  let open = false, tab = 0;
  let cfg = null, calOn = null, fwGains = null, pidReply = null;
  let armed = false, fwAct = null, lastThr = 0, lastSample = 0, lastErr = null;
  let checks = [false, false, false, false, false];
  let opt = { thr: 25, ...DEF_GAINS, ...load(KEY_OPT, {}) };
  let phase = 'idle';                       // idle | arming | flying | done | error
  let note = '', noteWarn = false, copied = 0;
  let beat = 0, staleIv = 0, cancelers = [], aborted = false;
  let live = { tx: null, ty: null, gx: null, gy: null };
  let buf = [];                             // last ~1.5 s of samples { t, tx, ty, gx, gy }
  let det = { st: 'wait' };                 // wait | hold | capture
  let flying = null;                        // gains the Nano is flying with now
  let run = load(KEY_CUR, null);
  if (!Array.isArray(run?.releases)) run = null;
  let history = load(KEY_HIST, []).filter(h => Array.isArray(h?.releases));
  let work = null;

  // ---------- Firmware lines ----------
  function handle(line) {
    const p = line.split(',');
    if (p[0] === 'CFG') cfg = { xc: +p[1], yc: +p[2], xd: +p[3], yd: +p[4], spg: +p[7], spgy: p.length >= 13 ? +p[12] : +p[7] };
    else if (p[0] === 'CAL' && p[1] === 'ON') { calOn = true; if (open) send('RUN'); }
    else if (p[0] === 'CAL' && p[1] === 'OFF') calOn = false;
    else if (p[0] === 'CAL' && p.length >= 5) { if (calOn !== true) { calOn = true; if (open && phase !== 'arming') send('RUN'); } }
    else if (p[0] === 'PID' && p.length >= 4) { pidReply = { kp: +p[1], kd: +p[2], ki: +p[3] }; fwGains = fwGains ?? pidReply; flying = pidReply; }
    else if (p[0] === 'THR' && p[1] === 'CUT') {
      const why = { LINK: 'the Nano stopped hearing this page (0.5 s)', TILT: 'the rocket leaned past the tilt cut (40°; 35° before firmware v1.16.3)', MODE: 'the Nano changed mode' }[p[2]] || p[2];
      armed = false;
      if (phase === 'flying' || phase === 'arming') abort(`Motor cut by the Nano: ${why}.`, true);
    } else if (p[0] === 'THR' && p.length >= 5) {
      armed = p[1] === 'ARMED'; fwAct = +p[3]; lastThr = performance.now();
      if (!armed && phase === 'flying') abort('Stopped: the motor was disarmed.', true);
    } else if (p[0] === 'ERR') {
      lastErr = line;
      if (phase === 'arming' || phase === 'flying') abort(`The Nano said "${line}".` + (/unknown command|ARM needs CAL/.test(line) ? ' This test needs firmware v1.15.0 (firmware/nano_tvc).' : ''), true);
    }
    if (open) render();
  }
  // Flight telemetry (firmware v1.15.0+: roll,xServo,yServo,tiltX,tiltY,rateX,rateY), from bench.js's line event
  document.addEventListener('tvc:line', ({ detail: line }) => {
    if (/^[A-Z]+,/.test(line)) return;
    const v = line.split(',').map(Number);
    if (v.length < 7 || v.slice(0, 7).some(x => !Number.isFinite(x))) return;
    calOn = false;
    const sx = v[1] - (cfg?.xc ?? 90), sy = v[2] - (cfg?.yc ?? 90);   // deflection from the servo centres
    const s = { t: performance.now(), tx: v[3], ty: v[4], gx: sx * (cfg?.xd || 1) / (cfg?.spg || 4), gy: sy * (cfg?.yd || 1) / (cfg?.spgy || 4) };
    live = s; lastSample = s.t;
    if (phase === 'flying') detect(s);
    if (open) render();
  });
  function onLink() {
    cfg = null; calOn = null; armed = false; fwAct = null; fwGains = null; flying = null;
    if (phase === 'flying' || phase === 'arming') abort('Link lost. The Nano cuts the motor by itself within 0.5 s.', true);
    if (open) render();
  }

  // ---------- Release detection ----------
  function detect(s) {
    buf.push(s);
    while (buf.length && s.t - buf[0].t > 1500) buf.shift();
    if (det.st === 'wait') {
      const w = buf.filter(x => s.t - x.t <= HOLD_MS);
      if (w.length < 8 || buf[0].t > s.t - HOLD_MS) return;
      const mags = w.map(x => Math.hypot(x.tx, x.ty));
      if (Math.min(...mags) < HOLD_MIN) return;
      const xs = w.map(x => x.tx), ys = w.map(x => x.ty);
      if (Math.max(...xs) - Math.min(...xs) > HOLD_BAND || Math.max(...ys) - Math.min(...ys) > HOLD_BAND) return;
      det = { st: 'hold' };
      holdUpdate(s);
    } else if (det.st === 'hold') {
      const p = s.tx * det.u.x + s.ty * det.u.y;
      if (p < det.p - RELEASE_DROP) {
        // Released: back-date to the last sample still at the hold
        let k = buf.length - 1;
        while (k > 0 && (buf[k].tx * det.u.x + buf[k].ty * det.u.y) < det.p - 0.3) k--;
        const u = det.u, t0 = buf[k].t;
        // The capture outlives the 1.5 s buffer, so it keeps its own copy of the samples
        det = { st: 'capture', u, start: det.p, t0, gains: { ...(flying || opt) }, thr: fwAct ?? opt.thr,
                keep: buf.filter(x => x.t >= t0 - PRE_MS).map(x => along(x, u, t0)) };
      } else if (p > det.p + 3 || Math.hypot(s.tx, s.ty) < HOLD_MIN - 2) det = { st: 'wait' };
      else holdUpdate(s);
    } else if (det.st === 'capture') {
      det.keep.push(along(s, det.u, det.t0));
      if (s.t - det.t0 >= WINDOW_MS) finishRelease();
    }
  }
  // A sample in the release's frame: time from the release, tilt along / across the held direction, gimbal along it
  const along = (x, u, t0) => ({ t: x.t - t0, p: x.tx * u.x + x.ty * u.y, c: -x.tx * u.y + x.ty * u.x, m: Math.hypot(x.tx, x.ty), g: x.gx * u.x + x.gy * u.y });
  function holdUpdate(s) {
    const w = buf.filter(x => s.t - x.t <= HOLD_MS);
    const mx = mean(w.map(x => x.tx)), my = mean(w.map(x => x.ty)), m = Math.hypot(mx, my);
    det.u = { x: mx / m, y: my / m }; det.p = m;
  }
  function finishRelease() {
    const d = det, u = d.u;
    work.releases.push(analyse({ side: sideOf(u), dir: Math.atan2(u.y, u.x) * 180 / Math.PI, start: d.start, gains: d.gains, thr: d.thr, samples: d.keep }));
    det = { st: 'wait' };
    render();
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
  const gainsOk = g => [g.kp, g.kd, g.ki].every(v => Number.isFinite(v) && v >= 0) && g.kp <= 10 && g.kd <= 3 && g.ki <= 3;
  const pidCmd = g => `PID ${g.kp} ${g.kd} ${g.ki}`;
  async function arm() {
    phase = 'arming'; setNote('', false); render();
    if (calOn) { send('RUN'); await until(() => calOn === false, REPLY_MS, 'The Nano did not leave calibration mode.'); }
    send('FREE OFF');
    pidReply = null; send(pidCmd(opt));
    await until(() => pidReply, REPLY_MS, 'No reply to PID. Upload firmware v1.15.0 (firmware/nano_tvc).');
    flying = pidReply;
    send('ARM');
    await until(() => armed, REPLY_MS, 'No reply to ARM.');
    work = work ?? { id: Date.now(), t: Date.now(), fw: link().fw, thr: opt.thr, releases: [] };
    buf = []; det = { st: 'wait' };
    beat = setInterval(() => { if (armed) send(`THR ${opt.thr}`, true); }, HEARTBEAT_MS);
    staleIv = setInterval(() => { if (phase === 'flying' && performance.now() - lastSample > STALE_MS) abort('Stopped: no telemetry from the Nano for 0.6 s.', true); }, 200);
    send(`THR ${opt.thr}`, true);
    phase = 'flying'; render();
  }
  function start() {
    if (!ready()) return;
    aborted = false; cancelers = [];
    arm().catch(e => { if (e !== ABORT) abort(e.message || String(e), true); });
  }
  function stopMotor() {
    clearInterval(beat); clearInterval(staleIv); beat = staleIv = 0;
    if (link().port) { send('THR 0'); send('DISARM'); }
    armed = false;
  }
  function abort(msg, warn = true) {
    if (phase !== 'flying' && phase !== 'arming') { if (msg) setNote(msg, warn); render(); return; }
    aborted = true;
    cancelers.forEach(c => c()); cancelers = [];
    stopMotor();
    det = { st: 'wait' };
    phase = work?.releases.length ? 'paused' : 'error';
    setNote(msg || 'Motor stopped.', warn);
    render();
  }
  function finish() {
    if (phase === 'flying' || phase === 'arming') { aborted = true; cancelers.forEach(c => c()); cancelers = []; stopMotor(); }
    if (work?.releases.length) {
      run = work;
      if (!store(KEY_CUR, run)) store(KEY_CUR, noSamples(run));
      history = [noSamples(run), ...history.filter(h => h.id !== run.id)].slice(0, HIST_MAX);
      store(KEY_HIST, history);
    }
    work = null; phase = 'done'; det = { st: 'wait' };
    setNote(run ? 'Motor off. See Results.' : '', false);
    tab = 2; render();
  }
  function setNote(t, warn) { note = t; noteWarn = !!warn; }

  // ---------- Open / close (tests.js closes the other tests first) ----------
  function show() {
    open = true; panel.hidden = false;
    $('rcBtn').classList.add('on');
    if (link().port) { if (calOn) send('RUN'); send('PID'); if (!cfg) send('GET'); }
    render();
  }
  function hide() {
    if (phase === 'flying' || phase === 'arming') abort('Stopped: the test was closed.');
    open = false; panel.hidden = true;
    $('rcBtn').classList.remove('on');
  }
  $('rcBtn').onclick = () => (open ? hide() : show());
  $('rcClose').onclick = hide;
  $('rcKill').onclick = () => abort('Stopped by you.', false);
  $('rcStop').onclick = () => abort('Stopped by you.', false);
  $('rcDone').onclick = finish;
  document.addEventListener('keydown', e => {
    if (!open) return;
    if (e.key === 'Escape') { hide(); return; }
    if (e.code === 'Space' && (phase === 'flying' || phase === 'arming') && !e.target.matches?.('input[type=text], textarea')) { e.preventDefault(); abort('Stopped by you (Space).', false); }
  });
  document.addEventListener('visibilitychange', () => { if (document.hidden && (phase === 'flying' || phase === 'arming')) abort('Stopped: the page was hidden.'); });
  document.querySelectorAll('.tab').forEach(b => b.addEventListener('click', () => { if (open && b.dataset.tab !== 'tests') hide(); }));

  function go(t) { tab = Math.max(0, Math.min(2, t)); render(); }
  panel.querySelectorAll('#rcTabs button').forEach(b => { b.onclick = () => go(+b.dataset.tab); });
  $('rcBack').onclick = () => go(tab - 1);
  $('rcNext').onclick = () => (tab === 2 ? hide() : go(tab + 1));
  panel.querySelectorAll('#rcCheck input').forEach((c, i) => { c.onchange = () => { checks[i] = c.checked; render(); }; });
  const busy = () => phase === 'flying' || phase === 'arming';
  panel.querySelectorAll('[data-thr]').forEach(b => { b.onclick = () => { if (!busy()) { opt.thr = +b.dataset.thr; store(KEY_OPT, opt); render(); } }; });
  // Gains: typed text is kept as typed; a valid number is stored
  const gainText = { kp: String(opt.kp), kd: String(opt.kd), ki: String(opt.ki) };
  for (const k of ['kp', 'kd', 'ki']) {
    const el = $('rc' + k[0].toUpperCase() + k[1]);
    el.value = gainText[k];
    el.oninput = () => { gainText[k] = el.value; const v = Number(el.value.trim().replace(',', '.')); if (el.value.trim() !== '' && Number.isFinite(v)) { opt[k] = v; store(KEY_OPT, opt); } render(); };
  }
  $('rcDefaults').onclick = () => {
    Object.assign(opt, DEF_GAINS); store(KEY_OPT, opt);
    for (const k of ['kp', 'kd', 'ki']) { gainText[k] = String(opt[k]); $('rc' + k[0].toUpperCase() + k[1]).value = gainText[k]; }
    render();
  };
  $('rcApply').onclick = () => { if (gainsOk(opt) && link().port) { send(pidCmd(opt)); setNote(`Gains sent: Kp ${opt.kp}, Kd ${opt.kd}, Ki ${opt.ki}.`, false); render(); } };
  $('rcGo').onclick = start;
  $('rcCsv').onclick = () => { if (run) download(`st2_recovery_${fileStamp(run)}.csv`, csv(run)); };
  $('rcCopy').onclick = async () => {
    try { await navigator.clipboard.writeText(summary(run) + '\n\n' + csv(run)); copied = Date.now(); render(); setTimeout(render, 1600); } catch {}
  };
  $('rcNew').onclick = () => { if (busy()) return; work = null; phase = 'idle'; setNote('', false); tab = 0; render(); };
  $('rcHist').onclick = e => {
    const b = e.target.closest('[data-hist]');
    const h = b && history.find(r => r.id === +b.dataset.hist);
    if (h) download(`st2_recovery_${fileStamp(h)}.csv`, csv(h));
    const s = e.target.closest('[data-raw]');
    if (s && run) download(`st2_recovery_samples_${fileStamp(run)}.csv`, samplesCsv(run));
  };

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
  const ready = () => link().port && cfg && checks.every(Boolean) && !busy() && !fwOld(link().fw) && gainsOk(opt);
  const sg = v => (v >= 0 ? '+' : '−') + Math.abs(v).toFixed(1);
  const trTxt = r => (r.tr == null ? '> 3' : r.tr.toFixed(2));

  function render() {
    if (!open) return;
    const L = link();
    let msg = '';
    if (!L.port) msg = L.demo ? 'The recovery test needs the real Arduino. Stop the demo and connect it.' : 'Connect the Arduino to run the recovery test.';
    else if (fwOld(L.fw)) msg = `Firmware v${L.fw} can't run the motor in flight mode. Upload firmware v1.15.0 or newer (firmware/nano_tvc).`;
    else if (!cfg) msg = 'Waiting for the Nano. It restarts when the port opens and takes about 5 s to boot (keep the rocket still).';
    $('rcMsg').textContent = msg;
    $('rcMsg').hidden = !msg || tab === 2;
    $('rcBody').hidden = !!msg && tab !== 2;

    const b = busy(), cur = work || run;
    setText('rcState', phase === 'arming' ? 'Arming…' : phase === 'flying' ? 'Flying' : phase === 'error' || phase === 'paused' ? 'Stopped' : 'ST-2');
    $('rcState').className = b ? 'bad' : '';
    $('rcKill').hidden = !b;
    panel.querySelectorAll('#rcTabs button').forEach(x => x.classList.toggle('active', +x.dataset.tab === tab));
    $('rcTabs').querySelector('[data-tab="0"]').classList.toggle('done', checks.every(Boolean));
    $('rcTabs').querySelector('[data-tab="1"]').classList.toggle('done', !!run);
    panel.querySelectorAll('.rc-step').forEach(s => { s.hidden = +s.dataset.tab !== tab; });
    $('rcBack').disabled = tab === 0;
    setText('rcNext', tab === 2 ? 'Close' : 'Next');

    // Setup
    panel.querySelectorAll('[data-thr]').forEach(x => { x.classList.toggle('on', +x.dataset.thr === opt.thr); x.disabled = b; });
    const sc = gainScale(opt.thr);
    setText('rcGainNote', !gainsOk(opt) ? 'Gains must be numbers: Kp 0–10, Kd 0–3, Ki 0–3.'
      : `At ${opt.thr} % the Nano scales them by ${sc.toFixed(2)} (thrust-matched), so it flies with Kp ${(opt.kp * sc).toFixed(2)}, Kd ${(opt.kd * sc).toFixed(2)}, Ki ${(opt.ki * sc).toFixed(2)}: ` +
        `a ${(10 / (opt.kp * sc)).toFixed(1)}° lean already puts the gimbal at its 10° limit.` +
        (fwGains ? ` On the Nano now: Kp ${flying?.kp ?? fwGains.kp}, Kd ${flying?.kd ?? fwGains.kd}, Ki ${flying?.ki ?? fwGains.ki}.` : '') +
        (opt.thr > 25 ? ' Above 25 %: only with the kill switch wired and the 12 V path checked.' : ''));
    $('rcApply').disabled = !gainsOk(opt) || !L.port;
    panel.querySelectorAll('#rcCheck input').forEach((c, i) => { c.checked = checks[i]; c.disabled = b; });

    // Fly
    setText('rcAct', armed && fwAct != null ? fwAct.toFixed(1) : DASH);
    const m = live.tx != null ? Math.hypot(live.tx, live.ty) : null;
    setText('rcTilt', m != null ? `${m.toFixed(1)}${m >= 1 ? ` toward ${sideOf({ x: live.tx, y: live.ty })}` : ''}` : DASH);
    setText('rcGim', live.gx != null ? `${sg(live.gx)}, ${sg(live.gy)}` : DASH);
    setText('rcGains', flying ? `${flying.kp} · ${flying.kd} · ${flying.ki}` : DASH);
    const rs = cur?.releases || [];
    const cnt = ['+X', '−X', '+Y', '−Y'].map(s => `${s} ${rs.filter(r => r.side === s).length}`).join(' · ');
    setText('rcCount', rs.length ? cnt : DASH);
    const prompt = phase === 'arming' ? 'Arming…'
      : phase === 'flying' ? (det.st === 'hold' ? `Holding ${det.p.toFixed(1)}° toward ${sideOf(det.u)}: let go` : det.st === 'capture' ? 'Recording…' : 'Tip it to about 10° and hold still')
      : phase === 'done' ? 'Done' : phase === 'error' || phase === 'paused' ? 'Stopped' : 'Ready';
    setText('rcPrompt', prompt);
    setText('rcSub', b ? 'Hold the nose, tip it to about 10° on one side, keep it still for half a second, then let go cleanly. Space or Stop motor ends it at once.'
      : !checks.every(Boolean) ? 'Tick the checklist on the Setup tab first.'
      : phase === 'paused' ? 'The releases so far are kept. Arm & fly carries on with the same run, or Finish to see the results.'
      : `Arm & fly spins up to ${opt.thr} % with the controller flying. Keep a hand near the 12 V plug.`);
    $('rcGo').disabled = !ready();
    setText('rcGo', b ? 'Flying…' : phase === 'paused' ? 'Arm & carry on' : 'Arm & fly');
    $('rcStop').disabled = !b;
    $('rcDone').disabled = !(work?.releases.length);
    setText('rcNote', note);
    $('rcNote').classList.toggle('cal-warn', noteWarn && !!note);
    const cls = ok => (ok ? 'ok' : 'bad');
    const liveRows = rs.slice(-6).map((r, i) => `<tr><td>${rs.length - Math.min(6, rs.length) + i + 1}</td><td>${r.side} ${f(r.start, 1)}°</td>` +
      `<td class="${cls(r.tr != null && r.tr <= REQ_T)}">${trTxt(r)}</td><td class="${cls(r.os <= REQ_OS)}">${f(r.os, 0)}</td><td>${f(r.steady, 1)}</td><td class="${cls(r.pass)}">${r.pass ? '✓' : '✗'}</td></tr>`).reverse().join('');
    setHtml('rcLive', liveRows || `<tr><td colspan="6">${DASH}</td></tr>`);

    // Results
    const r = run;
    const sd = r ? sides(r) : [];
    const all = r?.releases || [], passN = all.filter(x => x.pass).length;
    setText('rcHead', !r ? 'No run yet' : passN === all.length ? 'Meets the requirement' : passN === 0 ? 'Does not meet the requirement' : `${passN} of ${all.length} releases pass`);
    $('rcHead').className = 'lz-overall' + (!r ? '' : passN === all.length ? ' ok' : ' bad');
    setText('rcHeadS', r ? `Recover within ±${BAND}° in ≤ ${REQ_T} s with ≤ ${REQ_OS} % overshoot · ${all.length} release${all.length === 1 ? '' : 's'} at ${r.thr} % throttle` +
      (sd.length < 4 ? ` · not yet tried: ${['+X', '−X', '+Y', '−Y'].filter(s => !sd.some(x => x.side === s)).join(', ')}` : '') : '');
    const adv = r ? advice(r) : [];
    $('rcDoBox').hidden = !adv.length;
    setHtml('rcDo', adv.map(t => `<li>${t}</li>`).join(''));
    setHtml('rcRows', sd.map(x => `<tr><td>${x.side}</td><td>${x.n}</td><td class="${cls(x.tr <= REQ_T)}">${x.tr > WINDOW_MS / 1000 ? '> 3' : f(x.tr, 2)}</td>` +
      `<td class="${cls(x.os <= REQ_OS)}">${f(x.os, 0)}</td><td>${f(x.steady, 1)}</td><td class="${cls(x.pass === x.n)}">${x.pass}/${x.n}</td></tr>`).join('') || `<tr><td colspan="6">${DASH}</td></tr>`);
    setHtml('rcAll', all.map((x, i) => `<tr><td>${i + 1}</td><td>${x.side} ${f(x.start, 1)}°</td><td>${x.gains.kp} · ${x.gains.kd} · ${x.gains.ki}</td>` +
      `<td class="${cls(x.tr != null && x.tr <= REQ_T)}">${trTxt(x)}</td><td class="${cls(x.os <= REQ_OS)}">${f(x.os, 0)}</td><td>${f(x.steady, 1)}</td><td>${f(x.sat, 0)}</td></tr>`).join('') || `<tr><td colspan="7">${DASH}</td></tr>`);
    setText('rcMeta', r ? `${stamp(r.t)} · firmware v${r.fw} · throttle ${r.thr} %` : '');
    $('rcCsv').disabled = $('rcCopy').disabled = !r;
    setText('rcCopy', Date.now() - copied < 1500 ? 'Copied ✓' : 'Copy summary');
    $('rcNew').disabled = b;
    const hist = history.map(h => {
      const p = h.releases.filter(x => x.pass).length;
      return `<li><span>${stamp(h.t)} · ${h.thr} %</span><span class="${p === h.releases.length ? 'ok' : 'bad'}">${p}/${h.releases.length} pass</span><button data-hist="${h.id}">CSV</button></li>`;
    }).join('') + (run?.releases.some(x => x.samples?.length) ? '<li><span>This run, every sample</span><span></span><button data-raw="1">CSV</button></li>' : '');
    setHtml('rcHist', hist || '<li class="empty">No finished runs yet.</li>');
  }

  // For the charts (tests.js): every release of the run in progress, or the last finished run
  const data = () => ({ releases: (work || run)?.releases || [], busy: busy(), BAND, REQ_T });
  const level = () => (!open ? null : armed && fwAct != null && performance.now() - lastThr < 1000 ? fwAct / 85 : 0);
  return { handle, onLink, isOpen: () => open, close: hide, data, level, refresh: () => open && render() };
}
