// Tests → Showcase: the controller flying with the motor on, for filming and live demos (firmware v1.15.0+:
// ARM / THR / PID in flight mode; v1.16.0 for the tuned defaults and the bigger integrator).
//   arm       RUN (flight mode), FREE OFF, PID <gains of the mode>, ARM, then THR <pct> every HEARTBEAT_MS as the
//             heartbeat. Throttle and gains change live while it flies.
//   modes     TVC OFF (motor on, gains 0: the nozzle stays straight), P only, PD, PID (the tuned gains), Custom.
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

export function initShowcase({ send, link }) {
  const panel = $('swPanel'), stage = $('swStage');
  let open = false, clean = false;
  let cfg = null, calOn = null, pidReply = null, flying = null;
  let armed = false, fwAct = null, lastThr = 0, lastSample = 0;
  let checks = [false, false, false, false];
  let killOk = false;                                   // kill switch box: throttle above THR_SAFE
  let opt = { thr: 50, mode: 'pid', custom: { ...TUNED }, ...load(KEY_OPT, {}) };
  opt.thr = clampThr(opt.thr); if (opt.thr > THR_SAFE) opt.thr = THR_SAFE;
  if (!MODES[opt.mode]) opt.mode = 'pid';
  let phase = 'idle';                                   // idle | arming | flying | stopped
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
  const watching = () => phase === 'flying' || (open && link().demo);

  // ---------- Stage: the two rocket views, the last push, hold, the tilt chart ----------
  const X = getComputedStyle(document.documentElement).getPropertyValue('--pitch').trim();
  const Y = getComputedStyle(document.documentElement).getPropertyValue('--yaw').trim();
  const chart = new Chart($('swChart'), { title: 'Tilt', sub: '10 s · dashed: ±2° band', unit: '°', symmetric: true, minRange: 6,
    series: [{ id: 'x', label: 'X', color: X }, { id: 'y', label: 'Y', color: Y }], refs: [{ y: BAND }, { y: -BAND }], empty: 'Waiting for the Nano' });
  function rocketSvg(id, color, axis) {
    // 0,0 = rig pivot. Body 34 wide from 120 above to 160 below; the nozzle hangs off the tail.
    $(id).innerHTML = `<svg viewBox="-150 -150 300 330" aria-hidden="true">
      <path class="sw-wedge" d="M0 0 L${-170 * Math.sin(BAND * Math.PI / 180)} ${-170 * Math.cos(BAND * Math.PI / 180)} A170 170 0 0 1 ${170 * Math.sin(BAND * Math.PI / 180)} ${-170 * Math.cos(BAND * Math.PI / 180)} Z"/>
      <line class="sw-up" x1="0" y1="-150" x2="0" y2="175"/>
      <g class="sw-body">
        <rect x="-17" y="-120" width="34" height="250" rx="3"/>
        <path class="sw-nose" d="M-17 -120 L0 -148 L17 -120 Z"/>
        <g class="sw-noz" transform="translate(0 130)">
          <path class="sw-plume" d="M-9 18 L0 18 L9 18 L0 18 Z"/>
          <rect x="-9" y="0" width="18" height="18" rx="2" style="fill:${color}"/>
        </g>
      </g>
      <circle class="sw-pivot" r="5"/>
      <text class="sw-ax" x="-140" y="168">${axis === 'x' ? '−X' : '−Y'}</text><text class="sw-ax" x="140" y="168" text-anchor="end">${axis === 'x' ? '+X' : '+Y'}</text>
    </svg>`;
    const svg = $(id).querySelector('svg');
    return { body: svg.querySelector('.sw-body'), noz: svg.querySelector('.sw-noz'), plume: svg.querySelector('.sw-plume') };
  }
  const views = { x: rocketSvg('swViewX', X, 'x'), y: rocketSvg('swViewY', Y, 'y') };
  function drawViews() {
    const thr = armed && fwAct != null ? fwAct / 100 : 0;
    for (const [ax, v] of Object.entries(views)) {
      const t = live['t' + ax] ?? 0, g = live['g' + ax] ?? 0;
      v.body.setAttribute('transform', `rotate(${t.toFixed(2)})`);
      // Nozzle tilts the same way as the lean (the thrust pushes the tail back under the rocket); drawn ×1 (real angle)
      v.noz.setAttribute('transform', `translate(0 130) rotate(${g.toFixed(2)} 0 0)`);
      const L = 18 + 90 * thr;
      v.plume.setAttribute('d', thr > 0.02 ? `M-8 18 L0 ${18 + L} L8 18 Z` : 'M0 18 Z');
    }
  }
  let raf = 0;
  function loop(now) {
    raf = open ? requestAnimationFrame(loop) : 0;
    if (!open) return;
    drawViews();
    chart.draw(now);
  }

  // ---------- Firmware lines ----------
  function handle(line) {
    const p = line.split(',');
    if (p[0] === 'CFG') cfg = { xd: +p[3], yd: +p[4], spg: +p[7], spgy: p.length >= 13 ? +p[12] : +p[7] };
    else if (p[0] === 'CAL' && p[1] === 'ON') { calOn = true; if (open) send('RUN'); }
    else if (p[0] === 'CAL' && p[1] === 'OFF') calOn = false;
    else if (p[0] === 'CAL' && p.length >= 5) { if (calOn !== true) { calOn = true; if (open && phase !== 'arming') send('RUN'); } }
    else if (p[0] === 'PID' && p.length >= 4) { pidReply = { kp: +p[1], kd: +p[2], ki: +p[3] }; flying = pidReply; }
    else if (p[0] === 'THR' && p[1] === 'CUT') {
      const why = { LINK: 'the Nano stopped hearing this page (0.5 s)', TILT: 'the rocket leaned past the tilt cut (40°; 35° before firmware v1.16.3)', MODE: 'the Nano changed mode' }[p[2]] || p[2];
      armed = false;
      if (busy()) abort(`Motor cut by the Nano: ${why}.`, true);
    } else if (p[0] === 'THR' && p.length >= 5) {
      armed = p[1] === 'ARMED'; fwAct = +p[3]; lastThr = performance.now();
      if (!armed && phase === 'flying') abort('Stopped: the motor was disarmed.', true);
    } else if (p[0] === 'ERR') {
      if (busy()) abort(`The Nano said "${line}".` + (/unknown command|ARM needs CAL/.test(line) ? ' This needs firmware v1.15.0 or newer (firmware/nano_tvc).' : ''), true);
    }
    if (open) render();
  }
  // Flight telemetry: roll,xServo,yServo,tiltX,tiltY[,rateX,rateY] (5 fields in Demo)
  document.addEventListener('tvc:line', ({ detail: line }) => {
    if (/^[A-Z]+,/.test(line)) return;
    const v = line.split(',').map(Number);
    if (v.length < 5 || v.slice(0, 5).some(x => !Number.isFinite(x))) return;
    calOn = false;
    const sx = v[1] - 90, sy = v[2] - 90, now = performance.now();
    live = { tx: v[3], ty: v[4], gx: sx * (cfg?.xd || 1) / (cfg?.spg || 4), gy: sy * (cfg?.yd || 1) / (cfg?.spgy || 4) };
    lastSample = now;
    if (!open) return;
    chart.push(now, { x: live.tx, y: live.ty });
    if (watching()) sample(now);
    renderSoon();
  });
  function onLink() {
    cfg = null; calOn = null; armed = false; fwAct = null; flying = null;
    if (busy()) abort('Link lost. The Nano cuts the motor by itself within 0.5 s.', true);
    if (open) render();
  }

  // ---------- Pushes and hold ----------
  function sample(now) {
    const m = Math.hypot(live.tx, live.ty);
    if (session && phase === 'flying' && session.samples.length < 60000)
      session.samples.push([Math.round(now - session.t0), +live.tx.toFixed(2), +live.ty.toFixed(2), +live.gx.toFixed(2), +live.gy.toFixed(2), fwAct ?? 0, opt.mode]);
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
  async function arm() {
    phase = 'arming'; setNote('', false); render();
    if (calOn) { send('RUN'); await until(() => calOn === false, REPLY_MS, 'The Nano did not leave calibration mode.'); }
    send('FREE OFF');
    pidReply = null; send(pidCmd(gainsOf(opt.mode)));
    await until(() => pidReply, REPLY_MS, 'No reply to PID. Upload firmware v1.15.0 or newer (firmware/nano_tvc).');
    send('ARM');
    await until(() => armed, REPLY_MS, 'No reply to ARM.');
    if (!session) { session = { t: Date.now(), t0: performance.now(), fw: link().fw, pushes: [], samples: [] }; }
    push = null; calm.length = 0;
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
    if (!busy()) { if (msg) setNote(msg, warn); render(); return; }
    aborted = true;
    cancelers.forEach(c => c()); cancelers = [];
    stopMotor();
    push = null;
    phase = 'stopped';
    saveLast();
    setNote(msg || 'Motor stopped.', warn);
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
  function setThr(v) {
    v = clampThr(v);
    if (v > THR_SAFE && !killOk) { setNote(`Above ${THR_SAFE} %: tick "Kill switch wired" first.`, true); render(); return; }
    opt.thr = v; store(KEY_OPT, opt);
    if (phase === 'flying' && armed) send(`THR ${opt.thr}`, true);
    render();
  }

  // ---------- Open / close (tests.js closes the other tests first) ----------
  function show() {
    open = true; panel.hidden = false;
    $('swBtn').classList.add('on');
    if (link().port) { if (calOn) send('RUN'); send('PID'); if (!cfg) send('GET'); }
    if (!raf) raf = requestAnimationFrame(loop);
    render();
  }
  function hide() {
    if (busy()) abort('Stopped: the test was closed.');
    setClean(false);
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
    if (/^[1-5]$/.test(e.key)) { setMode(MODE_KEYS[+e.key - 1]); return; }
    if ((e.key === 'ArrowUp' || e.key === 'ArrowDown') && !e.target.matches?.('input[type=range]')) { e.preventDefault(); setThr(opt.thr + (e.key === 'ArrowUp' ? 5 : -5)); return; }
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
  const ready = () => link().port && cfg && checks.every(Boolean) && !busy() && !fwOld(link().fw) && gainsOk(gainsOf(opt.mode));
  const sg = v => (v >= 0 ? '+' : '−') + Math.abs(v).toFixed(1);
  let soon = 0;
  function renderSoon() { if (!soon) soon = setTimeout(() => { soon = 0; render(); }, 100); }

  function render() {
    if (!open) return;
    const L = link(), b = busy();
    let msg = '';
    if (!L.port) msg = L.demo ? '' : 'Connect the Arduino to fly. Demo mode shows the views and scores the simulated gusts.';
    else if (fwOld(L.fw)) msg = `Firmware v${L.fw} can't run the motor in flight mode. Upload firmware v1.15.0 or newer (firmware/nano_tvc).`;
    else if (!cfg) msg = 'Waiting for the Nano. It restarts when the port opens and takes about 5 s to boot (keep the rocket still).';
    setText('swMsg', msg); $('swMsg').hidden = !msg;

    const md = MODES[opt.mode], g = gainsOf(opt.mode);
    setText('swState', phase === 'arming' ? 'Arming…' : phase === 'flying' ? `Flying ${f(fwAct ?? opt.thr, 0)} %` : phase === 'stopped' ? 'Stopped' : L.demo ? 'Demo' : 'Live PID');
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
    setText('swGo', phase === 'arming' ? 'Arming…' : phase === 'flying' ? 'Flying…' : phase === 'stopped' ? 'Re-arm & fly' : 'Arm & fly');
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
    setText('swMode', md.short);
    $('swMode').className = 'sw-mode' + (opt.mode === 'off' ? ' off' : '');
    setText('swStageThr', b || armed ? `${f(fwAct ?? opt.thr, 0)} %` : `${opt.thr} % set`);
    setText('swStageGains', `Kp ${f(g.kp, 2)} · Kd ${f(g.kd, 2)} · Ki ${f(g.ki, 2)}`);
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
    setHtml('swLog', ps.slice(-8).reverse().map((p, i) => `<li><span>#${ps.length - i}</span><span class="sw-tag${p.mode === 'off' ? ' off' : ''}">${MODES[p.mode]?.short || p.mode}</span><span>${p.side} ${f(p.peak, 1)}°</span><b class="${p.pass ? 'ok' : 'bad'}">${p.tr == null ? 'not back' : f(p.tr, 2) + ' s'}</b><span>${f(p.os, 0)} %</span></li>`).join('') || '<li class="empty">No pushes yet</li>');
    const bm = byMode(ps);
    setHtml('swByMode', bm.map(x => `<tr><td><span class="sw-tag${x.k === 'off' ? ' off' : ''}">${MODES[x.k].short}</span></td><td>${x.n}</td><td class="${x.tr <= REQ_T ? 'ok' : 'bad'}">${x.tr > PUSH_MAX_MS / 1000 ? '> 5' : f(x.tr, 2)}</td><td class="${x.os <= REQ_OS ? 'ok' : 'bad'}">${f(x.os, 0)}</td><td>${x.pass}/${x.n}</td></tr>`).join('') || `<tr><td colspan="5">${DASH}</td></tr>`);
    $('swStageStop').hidden = !b;
    $('swStageExit').hidden = !clean;
  }

  const level = () => (!open ? null : armed && fwAct != null && performance.now() - lastThr < 1000 ? fwAct / 85 : 0);
  return { handle, onLink, isOpen: () => open, close: hide, level, refresh: () => open && render() };
}
