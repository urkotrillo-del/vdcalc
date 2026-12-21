// Glue: state, navigation, files, calls to the Python worker.
const S = {
  reg: null, vehicle: null, env: { environment: {} }, circuit: null, circuitName: '', preview: null,
  res: null, reference: null, dirty: true, view: 'car-data', ggIdx: 0, whatif: null, seq: 0, busy: false,
};
const $ = id => document.getElementById(id);

// ---------------------------------------------------------------- worker
let worker = null, bootExtra = null;
const pending = new Map();
let nextId = 1;
function startWorker() {
  worker = new Worker('worker.js?v=' + Date.now(), { type: 'module' });
  worker.onmessage = e => {
    const m = e.data;
    if (m.type === 'status') { $('start-btn').textContent = m.text; return; }
    const p = pending.get(m.id);
    if (!p) return;
    if (m.type === 'progress') { if (p.onProgress) p.onProgress(m.done, m.total); return; }
    pending.delete(m.id);
    m.ok ? p.resolve(m.result) : p.reject(new Error(m.error));
  };
}
startWorker();
let ready = Promise.resolve();                 // set while a new worker is booting: other calls wait for it
async function call(fn, args = [], onProgress = null, extra = {}) {
  if (fn !== '__boot__') await ready;
  return new Promise((resolve, reject) => {
    const id = nextId++;
    pending.set(id, { resolve, reject, onProgress });
    worker.postMessage({ id, fn, args, ...extra });
  });
}
// The only way to stop a running calculation is to end the worker and start a new one (it keeps no state of its own).
async function restartWorker() {
  worker.terminate();
  for (const p of pending.values()) p.reject(new Error('cancelled'));
  pending.clear();
  startWorker();
  ready = call('__boot__', [], null, bootExtra);
  await ready;
}
const callJson = async (fn, args, onProgress) => JSON.parse(await call(fn, args, onProgress));

// While calculating, the header buttons are switched off so nobody clicks them half-way.
let whatifRunning = false, whatifToken = 0;
async function cancelWhatIf() {
  whatifToken++; whatifRunning = false;
  $('wi-bar').hidden = true; $('btn-whatif').disabled = false; $('card-whatif').hidden = true; S.whatif = null;
  await restartWorker();
}
const setToolsBusy = on => { for (const id of ['env-toggle', 'btn-ref']) $(id).disabled = on || whatifRunning; };
function showBusy(text) { $('busy-text').textContent = text; $('busy').classList.toggle('dim', S.view.endsWith('-res')); $('busy').hidden = false; setToolsBusy(true); }
function hideBusy() { $('busy').hidden = true; setToolsBusy(false); }

// ---------------------------------------------------------------- helpers
const envForCalc = () => Object.fromEntries(Object.entries(S.env.environment).filter(([, v]) => v !== null && v !== '' && !Number.isNaN(v)));
const circuitForCalc = () => S.circuit;
let validateTimer = null;

let envChanged = false;
function markDirty() { refreshRefForm(); S.dirty = true; S.whatif = null; $('card-whatif').hidden = true; scheduleValidate(); }

function scheduleValidate() {
  clearTimeout(validateTimer);
  validateTimer = setTimeout(() => runValidate().catch(e => { if (e.message === 'cancelled') scheduleValidate(); else throw e; }), 250);
}

async function runValidate() {
  const r = await callJson('validate', [JSON.stringify(S.vehicle), JSON.stringify(envForCalc())]);
  const loose = showIssues($('form-car'), r.issues).filter(i => !i.key.startsWith('environment.') && i.key !== 'powertrain.torque_curve');
  $('issues-car').innerHTML = issueHtml(loose);
  showIssues($('env-body'), r.issues.filter(i => i.key.startsWith('environment.')));
  const curve = r.issues.filter(i => i.key === 'powertrain.torque_curve');
  $('curve-msg').innerHTML = issueHtml(curve);
}

function download(name, text, type = 'application/json') {
  const a = document.createElement('a');
  a.href = URL.createObjectURL(new Blob([text], { type }));
  a.download = name; document.body.append(a); a.click(); a.remove();
  setTimeout(() => URL.revokeObjectURL(a.href), 2000);
}
const readFile = file => new Promise((res, rej) => { const f = new FileReader(); f.onload = () => res(f.result); f.onerror = rej; f.readAsText(file); });

// ---------------------------------------------------------------- car data
function onFormChange(key) {
  if (key === 'general.drive' || key === 'tires.mode') updateVisibility($('form-car'), S.vehicle);
  markDirty();
}

function buildCarForm() {
  buildForm($('form-car'), S.reg.groups, S.vehicle, onFormChange, ['environment']);
  refreshRefForm();
  showCurve();
}

function showCurve() {
  const c = S.vehicle.powertrain.torque_curve;
  if (!c || !c.rpm || !c.rpm.length) { $('curve-info').textContent = 'No curve loaded.'; return; }
  const peak = Math.max(...c.torque_nm);
  $('curve-info').textContent = `${c.rpm.length} points · ${Math.min(...c.rpm).toFixed(0)} to ${Math.max(...c.rpm).toFixed(0)} rpm · peak ${peak.toFixed(0)} N·m. CSV format: two columns, rpm and torque in N·m.`;
  if (S.view === 'car-data') chart('ch-curve', alignCurve(curveChart(c)));
}

async function importCurve(file) {
  const r = await callJson('parse_torque_curve', [await readFile(file)]);
  if (!r.ok) { $('curve-msg').innerHTML = issueHtml(r.issues); return; }
  S.vehicle.powertrain.torque_curve = r.curve;
  showCurve(); $('curve-msg').innerHTML = issueHtml(r.issues); markDirty();
}

async function loadCar(file) {
  const r = await callJson('parse_vehicle', [await readFile(file)]);
  if (!r.ok) { $('issues-car').innerHTML = issueHtml(r.issues); return; }
  S.vehicle = r.data; buildCarForm(); markDirty();
}

function saveCar() {
  const name = (S.vehicle.name || 'car').replace(/[^\w\- ]+/g, '').trim().replace(/\s+/g, '_') || 'car';
  download(name + '.json', JSON.stringify({ format_version: 1, ...S.vehicle }, null, 2));
}

// ---------------------------------------------------------------- circuit data
async function refreshCircuit() {
  const c = S.circuit;
  const r = await callJson('circuit_preview', [JSON.stringify(c)]);
  S.preview = r;
  $('issues-circuit').innerHTML = issueHtml(r.issues || []);
  $('circ-name').textContent = S.circuitName;
  if (r.ok) {
    const f = r.figures, sg = v => (v < 0 ? '−' : '+') + Math.abs(v).toFixed(1);
    const row = (label, value, unit = '') => `<tr><td>${label}</td><td>${value}${unit ? ` <span class="u">${unit}</span>` : ''}</td></tr>`;
    $('circ-length').innerHTML = `${(r.length_m / 1000).toFixed(3)}<span class="bu"> km</span>`;
    $('circ-sub').textContent = `${f.points} points · one every ${f.spacing_m.toFixed(1)} m · direction ${c.reverse ? 'reversed' : 'as in the file'}`;
    $('circ-figs').innerHTML = '<table class="fig">' +
      (r.has_height ? row('Height', `${f.height_min_m.toFixed(1)} to ${f.height_max_m.toFixed(1)}`, 'm') + row('Total climb', f.climb_m.toFixed(0), 'm') +
        row('Steepest climb / descent', `${sg(f.slope_max_pct)} / ${sg(f.slope_min_pct)}`, '%') : row('Height', 'flat')) +
      (r.has_bank ? row('Largest bank', f.bank_max_deg.toFixed(1), '°') : row('Bank', 'none')) +
      row('Tightest radius', f.radius_min_m ? f.radius_min_m.toFixed(0) : '—', f.radius_min_m ? 'm' : '') + '</table>';
  } else {
    $('circ-length').textContent = ''; $('circ-sub').textContent = 'This circuit cannot be used.'; $('circ-figs').innerHTML = '';
  }
  showSmoothing();
  drawCircuitData();
}

// Curvature smoothing: a slider over the windows the core offers; the default one is marked.
const smoothLabel = (m, isDefault) => (m < 3 ? 'None' : `${Math.round(m)} m`) + (isDefault ? ' · default' : '');
function smoothIndex(options, m) {
  let best = 0;
  options.forEach((o, i) => { if (Math.abs(o - m) < Math.abs(options[best] - m)) best = i; });
  return best;
}
function showSmoothing() {
  const r = S.preview, sl = $('smooth');
  if (!r || !r.ok) { sl.disabled = true; $('smooth-out').textContent = ''; return; }
  const o = r.smoothing.options_m, def = smoothIndex(o, r.smoothing.default_m), i = smoothIndex(o, r.smoothing.used_m);
  sl.disabled = false; sl.max = o.length - 1; sl.value = i;
  $('smooth-out').textContent = smoothLabel(o[i], i === def);
}

function drawCircuitData() {
  if (S.view !== 'circuit-data' || !S.circuit) return;
  const c = S.circuit, p = S.preview;
  S.mapPick = drawMap($('map-data'), c.x, c.y, { start: c.start, dir: c.reverse ? -1 : 1 });
  const ok = !!(p && p.ok);
  $('cd-charts').hidden = !ok;
  if (!ok) return;
  if (S.mapPick) drawKmMarks($('map-data'), S.mapPick, p);
  $('cc-z').hidden = !p.has_height; $('cc-bank').hidden = !p.has_bank; $('flat-note').hidden = p.has_height || p.has_bank;
  const ids = ['ch-curv'].concat(p.has_height ? ['ch-z'] : [], p.has_bank ? ['ch-bank'] : []);
  $('cd-charts').style.setProperty('--n', Math.max(ids.length, 2));     // alone, the curvature takes half the height
  const make = { 'ch-curv': curvatureChart, 'ch-z': q => circuitProfileChart(q, 'z_m', 'Height (m)'), 'ch-bank': q => circuitProfileChart(q, 'bank_deg', 'Bank (°)') };
  ids.forEach((id, k) => chart(id, circuitAlong(make[id](p), p, k === ids.length - 1)));
  circuitLink.set(ids, p);
}

// The charts of the circuit page move together, and the point under the cursor is shown on the map with its values.
// Hovering the map does the same the other way round.
const circuitLink = (() => {
  let ids = [], p = null, last = -1, installed = false;
  const over = () => $('map-data-hover');
  function clear() { const cv = over(); cv.getContext('2d').clearRect(0, 0, cv.width, cv.height); last = -1; }
  function ring(i) {
    if (i === last || !S.mapPick) return;
    last = i;
    const cv = over(), m = $('map-data'), W = m.clientWidth, H = m.clientHeight, dpr = window.devicePixelRatio || 1;
    cv.width = Math.round(W * dpr); cv.height = Math.round(H * dpr);
    const g = cv.getContext('2d'); g.setTransform(dpr, 0, 0, dpr, 0, 0);
    const [x, y] = S.mapPick.xy(p.x_m[i], p.y_m[i]);
    g.lineWidth = 4; g.strokeStyle = '#000'; g.beginPath(); g.arc(x, y, 6.5, 0, 7); g.stroke();
    g.lineWidth = 1.3; g.strokeStyle = '#f2f2f2'; g.beginPath(); g.arc(x, y, 6.5, 0, 7); g.stroke();
    const d = p.position_m[i], k = Math.abs(p.curvature[i]), sg = v => (v < -0.05 ? '−' : v > 0.05 ? '+' : '') + Math.abs(v).toFixed(1);
    const lines = [[d >= 1000 ? (d / 1000).toFixed(2) + ' km' : Math.round(d) + ' m', ''], ['Radius', k < 1e-3 ? 'straight' : (1 / k).toFixed(0) + ' m']];
    if (p.has_height) lines.push(['Height', p.z_m[i].toFixed(1) + ' m'], ['Slope', sg(p.slope_pct[i]) + ' %']);
    if (p.has_bank) lines.push(['Bank', sg(p.bank_deg[i]) + '°']);
    g.font = '500 13px ' + FONT;
    const w = Math.max(...lines.map(([a, b]) => g.measureText(a).width + (b ? g.measureText(b).width + 20 : 0))) + 20, h = 12 + 18 * lines.length;
    let bx = x + 14, by = y - h - 8; if (bx + w > W - 4) bx = x - 14 - w; if (by < 4) by = y + 12; if (by + h > H - 4) by = H - 4 - h;
    g.fillStyle = 'rgba(0,0,0,.82)'; g.fillRect(bx, by, w, h);
    lines.forEach(([a, b], n) => {
      const ty = by + 21 + 18 * n;
      g.textAlign = 'left'; g.fillStyle = n === 0 ? '#f2f2f2' : '#8a8a8a'; g.fillText(a, bx + 10, ty);
      if (b) { g.textAlign = 'right'; g.fillStyle = '#f2f2f2'; g.fillText(b, bx + w - 10, ty); }
    });
    g.textAlign = 'left';
  }
  function nearest(cx, cy) {             // the point of the lap table nearest to the cursor, or -1 if it is far from the track
    let best = -1, bd = 26 * 26;
    for (let i = 0; i < p.x_m.length; i++) { const [a, b] = S.mapPick.xy(p.x_m[i], p.y_m[i]), d = (a - cx) ** 2 + (b - cy) ** 2; if (d < bd) { bd = d; best = i; } }
    return best;
  }
  const hideTip = () => { const c = charts[ids[0]]; if (c) c.dispatchAction({ type: 'hideTip' }); };
  return {
    set(newIds, newP) {
      ids = newIds; p = newP; last = -1; clear();
      const step = p.position_m[1] - p.position_m[0];
      for (const id of ids) {
        const c = charts[id]; if (!c) continue;
        c.group = 'circuit-data';
        c.off('updateAxisPointer'); c.off('globalout');
        c.on('updateAxisPointer', e => { const a = e.axesInfo && e.axesInfo.find(x => x.axisDim === 'x'); if (a) ring(Math.min(p.x_m.length - 1, Math.max(0, Math.round(a.value / step)))); });
        c.on('globalout', clear);
      }
      echarts.connect('circuit-data');
      if (installed) return;
      installed = true;
      $('map-data').addEventListener('mousemove', e => {
        if (!S.mapPick || !p) return;
        const r = $('map-data').getBoundingClientRect(), i = nearest(e.clientX - r.left, e.clientY - r.top), c = charts[ids[0]];
        if (i < 0) { clear(); hideTip(); return; }
        if (c) c.dispatchAction({ type: 'showTip', seriesIndex: c.getOption().series.length - 1, dataIndex: i });
        ring(i);
      });
      $('map-data').addEventListener('mouseleave', () => { clear(); hideTip(); });
    },
  };
})();

async function importCircuit(file) {
  const r = await callJson('parse_circuit', [await readFile(file)]);
  if (!r.ok) { $('issues-circuit').innerHTML = issueHtml(r.issues); return; }
  S.circuit = { ...r.circuit, reverse: false, start: 0 }; S.circuitName = file.name;
  await refreshCircuit(); markDirty();
}

// ---------------------------------------------------------------- results
async function ensureResults() {
  if (!S.dirty && S.res) return;
  showBusy('Calculating…');
  if (whatifRunning) await cancelWhatIf();      // the data changed: the What if in progress no longer applies
  try {
    S.res = await callJson('calculate_all', [JSON.stringify(S.vehicle), JSON.stringify(envForCalc()), JSON.stringify(circuitForCalc())]);
    S.dirty = false;
  } catch (e) {
    S.res = { ok: false, issues: [{ level: 'error', key: '', message: 'Unexpected error: ' + e.message }] };
  }
  hideBusy();
}

function renderView(view) {
  const ref = S.reference;
  if (view === 'car-data') { showCurve(); }
  else if (view === 'circuit-data') drawCircuitData();
  else if (S.res) {
    if (view === 'car-res') renderCarRes(S.res, ref);
    if (view === 'perf-res') renderPerfRes(S.res, ref);
    if (view === 'circuit-res') renderCircuitRes(S.res, ref);
  }
}

// Narrow screens: the menu is a full-screen layer opened by the button in the header.
function closeMenu() {
  document.querySelector('header').classList.remove('menu-open'); document.body.classList.remove('menu-lock');
  $('menu-btn').setAttribute('aria-expanded', 'false');
}
function updateHere() {
  const b = document.querySelector('nav button.active');
  $('here').textContent = b ? b.closest('.group').querySelector('.glabel').textContent + ' · ' + b.textContent : '';
}
async function go(view) {
  S.view = view;
  document.querySelectorAll('nav button').forEach(b => b.classList.toggle('active', b.dataset.view === view));
  document.querySelectorAll('.view').forEach(s => { s.hidden = s.id !== 'view-' + view; });
  window.scrollTo(0, 0);
  closeMenu(); updateHere();
  if (view.endsWith('-res')) await ensureResults();
  if (S.view === view) renderView(view);
}

// ---------------------------------------------------------------- tools
async function toggleReference() {
  if (S.reference) { S.reference = null; updateRefUi(); renderView(S.view); return; }
  await ensureResults();
  if (!S.res.ok) { $('ref-state').textContent = 'Correct the data errors first.'; $('ref-state').classList.add('open'); return; }
  S.reference = JSON.parse(JSON.stringify(S.res));
  S.reference.name = S.vehicle.name || 'car';
  S.reference.input = JSON.parse(JSON.stringify(S.vehicle));
  updateRefUi(); renderView(S.view);
}
function refreshRefForm() {
  const rv = S.reference && S.reference.input ? S.reference.input : null;
  showReferenceValues($('form-car'), rv, S.vehicle);
  $('ref-car-tag').textContent = rv ? 'Reference: ' + S.reference.name : '';
}
function updateRefUi() {
  // While the button slides away from the pointer, the hover look is held back.
  const tools = document.querySelector('.tools'); tools.classList.add('settling'); clearTimeout(updateRefUi.t); updateRefUi.t = setTimeout(() => tools.classList.remove('settling'), 700);
  $('btn-ref').textContent = S.reference ? 'Clear reference' : 'Fix reference';
  $('btn-ref').classList.toggle('on', !!S.reference);
  refreshRefForm();
  if (S.reference) $('ref-state').textContent = 'Reference: ' + S.reference.name;   // the text stays while it fades out
  $('ref-state').classList.toggle('open', !!S.reference);
}

async function runWhatIf() {
  if (!S.res || !S.res.circuit) return;
  const bar = $('wi-bar'), fill = bar.firstElementChild;
  $('card-whatif').hidden = false; $('wi-body').innerHTML = ''; bar.hidden = false; fill.style.width = '0';
  $('card-whatif').scrollIntoView({ behavior: 'smooth', block: 'start' });
  const token = ++whatifToken;
  $('btn-whatif').disabled = true; whatifRunning = true; setToolsBusy(true);
  let r;
  try {
    r = await callJson('whatif', [JSON.stringify(S.vehicle), JSON.stringify(envForCalc()), JSON.stringify(circuitForCalc()), 0.05],
      (d, t) => { fill.style.width = (100 * d / t).toFixed(0) + '%'; });
  } catch (e) {
    if (token !== whatifToken) return;          // cancelled: the cancelling code has already tidied up
    r = { ok: false, issues: [{ message: 'Unexpected error: ' + e.message }] };
  }
  if (token !== whatifToken) return;
  bar.hidden = true; $('btn-whatif').disabled = false; whatifRunning = false; setToolsBusy(false);
  if (S.dirty) { S.whatif = null; $('card-whatif').hidden = true; return; }   // the data changed while it was running: the result no longer applies
  S.whatif = r;
  renderWhatif(S.whatif);
}

// ---------------------------------------------------------------- start
async function boot() {
  const q = new URLSearchParams(location.search).get('pyodide');
  const indexURL = new URL(q || 'https://cdn.jsdelivr.net/pyodide/v314.0.7/full/', location.href).href.replace(/\/?$/, '/');
  bootExtra = { indexURL, zipURL: new URL('vdcalc.zip', location.href).href };
  await call('__boot__', [], null, bootExtra);
  S.reg = await callJson('registry', []);
  const [carText, circText] = await Promise.all([fetch('examples/mx5_nd2.json', { cache: 'no-store' }).then(r => r.text()), fetch('examples/example_circuit.csv', { cache: 'no-store' }).then(r => r.text())]);
  S.vehicle = (await callJson('parse_vehicle', [carText])).data;
  const c = await callJson('parse_circuit', [circText]);
  S.circuit = { ...c.circuit, reverse: false, start: 0 }; S.circuitName = 'Example circuit (invented)';
  buildCarForm();
  const envGroup = S.reg.groups.find(g => g.group === 'environment');
  for (const p of envGroup.params) setPath(S.env, p.key, p.default);       // the defaults come from the registry
  const envBody = $('env-body'); envBody.innerHTML = '';
  for (const p of envGroup.params) envBody.append(makeField(p, S.env, () => { envChanged = true; markDirty(); }));
  await refreshCircuit();
  await runValidate();
  $('start-btn').disabled = false; $('start-btn').textContent = 'Start'; $('start-note').hidden = true;
}

function wire() {
  document.querySelectorAll('nav button').forEach(b => b.addEventListener('click', () => go(b.dataset.view)));
  $('start-btn').addEventListener('click', () => { $('start').classList.add('gone'); go('car-data'); });
  $('btn-load-car').addEventListener('click', () => $('file-car').click());
  $('file-car').addEventListener('change', e => { if (e.target.files[0]) loadCar(e.target.files[0]); e.target.value = ''; });
  $('btn-save-car').addEventListener('click', saveCar);
  $('btn-curve').addEventListener('click', () => $('file-curve').click());
  $('file-curve').addEventListener('change', e => { if (e.target.files[0]) importCurve(e.target.files[0]); e.target.value = ''; });
  $('btn-load-circuit').addEventListener('click', () => $('file-circuit').click());
  $('file-circuit').addEventListener('change', e => { if (e.target.files[0]) importCircuit(e.target.files[0]); e.target.value = ''; });
  $('btn-reverse').addEventListener('click', async () => { S.circuit.reverse = !S.circuit.reverse; await refreshCircuit(); markDirty(); });
  $('smooth').addEventListener('input', () => {
    const s = S.preview.smoothing, i = +$('smooth').value;
    $('smooth-out').textContent = smoothLabel(s.options_m[i], i === smoothIndex(s.options_m, s.default_m));
  });
  $('smooth').addEventListener('change', async () => {
    const s = S.preview.smoothing, i = +$('smooth').value;
    S.circuit.smooth_m = i === smoothIndex(s.options_m, s.default_m) ? null : s.options_m[i];   // null: the default
    await refreshCircuit(); markDirty();
  });
  $('map-data').addEventListener('click', async e => {
    if (!S.mapPick) return;
    const r = e.target.getBoundingClientRect();
    S.circuit.start = S.mapPick(e.clientX - r.left, e.clientY - r.top);
    await refreshCircuit(); markDirty();
  });
  $('btn-ref').addEventListener('click', () => { closeMenu(); toggleReference(); });
  $('menu-btn').addEventListener('click', () => {
    const open = document.querySelector('header').classList.toggle('menu-open');
    document.body.classList.toggle('menu-lock', open); $('menu-btn').setAttribute('aria-expanded', String(open));
  });
  document.addEventListener('click', e => {
    if (document.querySelector('header').classList.contains('menu-open') && !$('menu').contains(e.target) && !$('menu-btn').contains(e.target)) closeMenu();
  });
  window.matchMedia('(max-width:1420px)').addEventListener('change', e => { if (!e.matches) closeMenu(); });
  $('btn-whatif').addEventListener('click', runWhatIf);
  $('map-color').addEventListener('change', () => renderView('circuit-res'));
  $('gg-speed').addEventListener('input', e => { S.ggIdx = +e.target.value; drawGG(); });
  document.addEventListener('click', e => { if (!$('env').contains(e.target) && !$('env').classList.contains('closed')) $('env-toggle').click(); });
  $('env-toggle').addEventListener('click', async () => {
    const c = $('env').classList.toggle('closed'); $('env-toggle').textContent = c ? 'Environment ▸' : 'Environment ▾';
    if (c) closeMenu();
    // Leaving the panel after changing a value: recalculate the page that is showing.
    if (c && envChanged) { envChanged = false; if (S.view.endsWith('-res')) { await ensureResults(); renderView(S.view); } }
  });
  let t = null;
  window.addEventListener('resize', () => { clearTimeout(t); t = setTimeout(() => renderView(S.view), 200); });
}

wire();
boot().catch(e => { $('start-btn').textContent = 'Could not load the engine'; $('start-note').hidden = false; $('start-note').textContent = String(e.message || e); console.error(e); });
