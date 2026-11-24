import * as M from './model.js';

const COLORS = { main: '#1f6fd1', zn: '#c0392b', tl: '#8a96a6', ref: '#555', grid: '#e6e9ee', axis: '#9aa3b2' };
const DEFAULT_CTRL = { Kp: 1075, Ki: 955.9, Kd: 87.2 };
const clone = o => JSON.parse(JSON.stringify(o));
let state;
function resetState() {
  state = {
    plant: clone(M.DEFAULTS.plant),
    ctrl: clone(DEFAULT_CTRL),
    sim: { ...clone(M.DEFAULTS.sim), tOL: 10, uMax: 100 },
  };
}
resetState();

// ---------- entrada ----------
const $ = s => document.querySelector(s);
const inputs = [...document.querySelectorAll('input[data-k]')];
const get = path => path.split('.').reduce((o, k) => o[k], state);
const set = (path, v) => { const ks = path.split('.'); ks.slice(0, -1).reduce((o, k) => o[k], state)[ks.at(-1)] = v; };
const parse = s => Number(String(s).trim().replace(',', '.'));
const show = v => String(Number(v.toPrecision(6))).replace('.', ',');

function fillInputs() {
  inputs.forEach(el => { el.value = show(get(el.dataset.k)); el.classList.remove('invalid'); });
  $('#satOn').checked = state.sim.satOn;
}
const RULES = {
  'plant.Kpot': v => v > 0, 'plant.Kg': v => v > 0, 'plant.K1': v => v > 0, 'plant.a': v => v > 0,
  'plant.Km': v => v > 0, 'plant.am': v => v > 0,
  'ctrl.Kp': v => v >= 0, 'ctrl.Ki': v => v >= 0, 'ctrl.Kd': v => v >= 0, 'sim.N': v => v >= 1,
  'sim.ref': v => v !== 0, 'sim.tEnd': v => v > 0 && v <= 60, 'sim.tOL': v => v > 0 && v <= 120,
  'sim.relayD': v => v > 0, 'sim.uMax': v => v > 0,
};
inputs.forEach(el => el.addEventListener('input', () => {
  const v = parse(el.value), ok = Number.isFinite(v) && (RULES[el.dataset.k] || (() => true))(v);
  el.classList.toggle('invalid', !ok);
  if (ok) { set(el.dataset.k, v); schedule(); }
}));
$('#satOn').addEventListener('change', e => { state.sim.satOn = e.target.checked; schedule(); });
$('#compare').addEventListener('change', schedule);
$('#mode').addEventListener('change', () => {
  document.querySelectorAll('.pid-only').forEach(el => { el.style.display = $('#mode').value === 'pid' ? '' : 'none'; });
  schedule();
});
$('#btn-reset').addEventListener('click', () => { resetState(); $('#mode').value = 'pid'; $('#mode').dispatchEvent(new Event('change')); fillInputs(); schedule(); });
$('#btn-zn').addEventListener('click', () => applyTuning('zn'));
$('#btn-tl').addEventListener('click', () => applyTuning('tl'));

let cache = {};
function applyTuning(kind) {
  const c = kind === 'zn' ? cache.zn : cache.tl;
  if (!c) return;
  Object.assign(state.ctrl, { Kp: c.Kp, Ki: c.Ki, Kd: c.Kd });
  fillInputs(); schedule();
}

let timer;
function schedule() { clearTimeout(timer); timer = setTimeout(run, 120); }

// ---------- gráficos SVG ----------
function niceTicks(lo, hi, n = 5) {
  if (!(hi > lo)) { hi = lo + 1; }
  const span = hi - lo, step0 = span / n, mag = 10 ** Math.floor(Math.log10(step0));
  const step = [1, 2, 2.5, 5, 10].map(m => m * mag).find(s => span / s <= n) || mag * 10;
  const out = []; for (let v = Math.ceil(lo / step) * step; v <= hi + step * 1e-9; v += step) out.push(+v.toFixed(10));
  return out;
}
const esc = s => String(s).replace(/&/g, '&amp;').replace(/</g, '&lt;');
const num = v => String(+v.toPrecision(4)).replace('.', ',');

function lineChart(el, { series, xLabel, yLabel, title, refY, yClip, legend = true }) {
  const W = 560, H = 310, l = 62, r = 16, t = 48, b = 44;
  const xs = series.flatMap(s => s.x), ys = series.flatMap(s => s.y).filter(Number.isFinite);
  let x0 = Math.min(...xs), x1 = Math.max(...xs);
  let y0 = Math.min(...ys, refY ?? Infinity), y1 = Math.max(...ys, refY ?? -Infinity);
  if (yClip) { y0 = Math.max(y0, yClip[0]); y1 = Math.min(y1, yClip[1]); }
  if (y1 - y0 < 1e-12) { y0 -= 1; y1 += 1; }
  const pad = (y1 - y0) * 0.06; y0 -= pad; y1 += pad;
  const yt = niceTicks(y0, y1), xt = niceTicks(x0, x1, 6);
  y0 = Math.min(y0, yt[0]); y1 = Math.max(y1, yt.at(-1));
  const X = v => l + (v - x0) / (x1 - x0) * (W - l - r), Y = v => t + (1 - (v - y0) / (y1 - y0)) * (H - t - b);
  let svg = `<svg viewBox="0 0 ${W} ${H}" role="img" aria-label="${esc(title)}"><defs><clipPath id="c-${el.id}"><rect x="${l}" y="${t}" width="${W - l - r}" height="${H - t - b}"/></clipPath></defs>`;
  svg += `<text x="${l}" y="18" font-size="13" font-weight="600" fill="#1d2433">${esc(title)}</text>`;
  yt.forEach(v => { svg += `<line x1="${l}" x2="${W - r}" y1="${Y(v)}" y2="${Y(v)}" stroke="${COLORS.grid}"/><text x="${l - 6}" y="${Y(v) + 4}" font-size="11" text-anchor="end" fill="#5b6475">${num(v)}</text>`; });
  xt.forEach(v => { svg += `<text x="${X(v)}" y="${H - b + 16}" font-size="11" text-anchor="middle" fill="#5b6475">${num(v)}</text>`; });
  svg += `<line x1="${l}" x2="${W - r}" y1="${H - b}" y2="${H - b}" stroke="${COLORS.axis}"/><line x1="${l}" x2="${l}" y1="${t}" y2="${H - b}" stroke="${COLORS.axis}"/>`;
  if (y0 < 0 && y1 > 0) svg += `<line x1="${l}" x2="${W - r}" y1="${Y(0)}" y2="${Y(0)}" stroke="${COLORS.axis}"/>`;
  if (refY !== undefined) svg += `<line x1="${l}" x2="${W - r}" y1="${Y(refY)}" y2="${Y(refY)}" stroke="${COLORS.ref}" stroke-dasharray="5 4"/>`;
  svg += `<g clip-path="url(#c-${el.id})">`;
  series.forEach(s => {
    const d = s.x.map((xv, i) => Number.isFinite(s.y[i]) ? `${i ? 'L' : 'M'}${X(xv).toFixed(1)} ${Y(Math.max(y0 - (y1 - y0), Math.min(y1 + (y1 - y0), s.y[i]))).toFixed(1)}` : '').join('');
    svg += `<path d="${d}" fill="none" stroke="${s.color}" stroke-width="${s.width || 2}" ${s.dash ? `stroke-dasharray="${s.dash}"` : ''}/>`;
  });
  svg += `</g>`;
  svg += `<text x="${(l + W - r) / 2}" y="${H - 8}" font-size="12" text-anchor="middle" fill="#5b6475">${esc(xLabel)}</text>`;
  svg += `<text transform="translate(14 ${(t + H - b) / 2}) rotate(-90)" font-size="12" text-anchor="middle" fill="#5b6475">${esc(yLabel)}</text>`;
  if (legend) {
    let lx = W - r - 8; const ly = 36;
    [...series].reverse().filter(s => s.label).forEach(s => {
      const w = s.label.length * 6.4 + 26; lx -= w;
      svg += `<line x1="${lx}" x2="${lx + 18}" y1="${ly - 4}" y2="${ly - 4}" stroke="${s.color}" stroke-width="2.5" ${s.dash ? `stroke-dasharray="${s.dash}"` : ''}/><text x="${lx + 22}" y="${ly}" font-size="11" fill="#1d2433">${esc(s.label)}</text>`;
    });
  }
  el.innerHTML = svg + '</svg>';
}

function poleChart(el, groups, title) {
  const W = 560, H = 260, l = 56, r = 16, t = 34, b = 40;
  const all = groups.flatMap(g => g.poles);
  const slowest = Math.min(...all.map(q => Math.abs(q.re)).filter(v => v > 1e-9), 1);
  const limit = Math.max(20, 12 * slowest);
  const shown = all.filter(q => Math.abs(q.re) <= limit), hidden = all.filter(q => Math.abs(q.re) > limit);
  const reMin = Math.min(...shown.map(q => q.re), -1) * 1.15, reMax = Math.max(1, ...shown.map(q => q.re) .map(v => v * 1.15 + 0.5));
  const imMax = Math.max(1, ...shown.map(q => Math.abs(q.im))) * 1.2;
  const X = v => l + (v - reMin) / (reMax - reMin) * (W - l - r), Y = v => t + (1 - (v + imMax) / (2 * imMax)) * (H - t - b);
  let svg = `<svg viewBox="0 0 ${W} ${H}" role="img" aria-label="${esc(title)}"><text x="${l}" y="18" font-size="13" font-weight="600" fill="#1d2433">${esc(title)}</text>`;
  niceTicks(reMin, reMax, 6).forEach(v => { svg += `<line x1="${X(v)}" x2="${X(v)}" y1="${t}" y2="${H - b}" stroke="${COLORS.grid}"/><text x="${X(v)}" y="${H - b + 15}" font-size="11" text-anchor="middle" fill="#5b6475">${num(v)}</text>`; });
  niceTicks(-imMax, imMax, 4).forEach(v => { svg += `<text x="${l - 6}" y="${Y(v) + 4}" font-size="11" text-anchor="end" fill="#5b6475">${num(v)}</text>`; });
  svg += `<rect x="${X(0)}" y="${t}" width="${W - r - X(0)}" height="${H - t - b}" fill="#fbe5e3" opacity="0.5"/>`;
  svg += `<line x1="${l}" x2="${W - r}" y1="${Y(0)}" y2="${Y(0)}" stroke="${COLORS.axis}"/><line x1="${X(0)}" x2="${X(0)}" y1="${t}" y2="${H - b}" stroke="${COLORS.axis}"/>`;
  groups.forEach(g => g.poles.filter(q => Math.abs(q.re) <= limit).forEach(q => {
    [q.im, -q.im].filter((v, i) => i === 0 || q.im !== 0).forEach(im => {
      const x = X(q.re), y = Y(im);
      svg += g.marker === 'o' ? `<circle cx="${x}" cy="${y}" r="6" fill="none" stroke="${g.color}" stroke-width="2"/>` : `<path d="M${x - 6} ${y - 6}L${x + 6} ${y + 6}M${x - 6} ${y + 6}L${x + 6} ${y - 6}" stroke="${g.color}" stroke-width="2.4"/>`;
    });
  }));
  svg += `<text x="${(l + W - r) / 2}" y="${H - 6}" font-size="12" text-anchor="middle" fill="#5b6475">Real${hidden.length ? ` · fora da janela: ${[...new Set(hidden.map(q => num(q.re)))].join('; ')}` : ''}</text>`;
  let lx = W - r - 8;
  [...groups].reverse().forEach(g => { const w = g.label.length * 6.4 + 22; lx -= w; svg += (g.marker === 'o' ? `<circle cx="${lx + 6}" cy="14" r="5" fill="none" stroke="${g.color}" stroke-width="2"/>` : `<path d="M${lx + 1} 9L${lx + 11} 19M${lx + 1} 19L${lx + 11} 9" stroke="${g.color}" stroke-width="2"/>`) + `<text x="${lx + 16}" y="18" font-size="11" fill="#1d2433">${esc(g.label)}</text>`; });
  el.innerHTML = svg + '</svg>';
}

// ---------- cálculo e renderização ----------
const f = M.fmt;
function run() {
  const p = state.plant, sim = state.sim, mode = $('#mode').value;
  const ctrl = mode === 'p' ? { Kp: state.ctrl.Kp, Ki: 0, Kd: 0 } : state.ctrl;
  $('#msg').textContent = '';

  // 1. planta
  const pl = M.plantInfo(p);
  $('#tf-p').innerHTML = `P(s) = θ<sub>o</sub>/U = ${f(pl.kP)} / [s(s + ${f(p.am)})(s + ${f(p.a)})]`;
  $('#tf-g').innerHTML = `G(s) = K<sub>pot</sub>·P(s) = ${f(pl.kG)} / [s(s + ${f(p.am)})(s + ${f(p.a)})]`;
  $('#ol-poles').textContent = pl.poles.map(M.fmtPole).join('; ');
  const slope = pl.kP / (p.a * p.am), lag = (p.a + p.am) / (p.a * p.am);
  $('#ol-note').textContent = `Planta do tipo 1 (polo na origem): para U = 1 V, θo vira uma rampa de ${f(slope)} rad/s após ~${f(lag, 3)} s de atraso e não tem valor final. A planta é marginalmente estável em malha aberta.`;
  const ol = M.simulate(p, null, { ...sim, tEnd: sim.tOL, uOL: 1, dt: Math.min(1e-3, 0.1 / p.a) }, 'ol');
  lineChart($('#chart-ol'), { title: 'Resposta em malha aberta (U = 1 V)', xLabel: 'Tempo (s)', yLabel: 'θo (rad)', series: [{ x: ol.t, y: ol.y, color: COLORS.main, label: 'θo(t)' }], legend: false });

  // 2. Routh
  const R = M.routh(p);
  $('#routh').innerHTML = '<tr><th>Linha</th><th>Coluna 1</th><th>Coluna 2</th></tr>' + R.rows.map(r => `<tr>${r.map(c => `<td>${c}</td>`).join('')}</tr>`).join('');
  const Kuse = ctrl.Kp;
  const pOnlyStable = Kuse > 0 && Kuse < R.Kcr;
  $('#routh-res').innerHTML = `<p>Estável em malha fechada para <strong>0 &lt; K &lt; ${f(R.Kcr)}</strong>.</p>
    <p>No limite, a equação auxiliar ${f(R.c2, 6)}s² + ${f(R.c2 * R.c1, 7)} = 0 dá s = ±j${f(R.wcr)} rad/s, com período P<sub>cr</sub> = ${f(R.Pcr)} s.</p>
    ${mode === 'p' ? `<p>Com K = ${f(Kuse)}: <span class="badge ${pOnlyStable ? 'ok' : 'bad'}">${pOnlyStable ? 'estável' : 'instável ou marginal'}</span></p>` : ''}`;

  // 3. Sintonia
  const zn = M.tuneZN(R.Kcr, R.Pcr);
  let rel = cache.relKey === JSON.stringify([p, sim.relayD]) ? cache.rel : null;
  if (!rel) { rel = M.relayTest(p, sim); cache.rel = rel; cache.relKey = JSON.stringify([p, sim.relayD]); }
  const tl = M.tuneTL(rel.Ku, rel.Pu);
  cache.zn = zn; cache.tl = tl;
  $('#tuning').innerHTML = `<tr><th></th><th>Ziegler-Nichols (Routh)</th><th>Relé + Tyreus-Luyben</th></tr>
    <tr><td>Ganho / período críticos</td><td>K<sub>cr</sub> = ${f(R.Kcr)}; P<sub>cr</sub> = ${f(R.Pcr)} s</td><td>K<sub>u</sub> = ${f(rel.Ku)}; P<sub>u</sub> = ${f(rel.Pu)} s</td></tr>
    <tr><td>Regra</td><td>0,6K<sub>cr</sub>; 0,5P<sub>cr</sub>; 0,125P<sub>cr</sub></td><td>K<sub>u</sub>/2,2; 2,2P<sub>u</sub>; P<sub>u</sub>/6,3</td></tr>
    <tr><td>Kp</td><td>${f(zn.Kp)}</td><td>${f(tl.Kp)}</td></tr>
    <tr><td>Ti (s) / Td (s)</td><td>${f(zn.Ti)} / ${f(zn.Td)}</td><td>${f(tl.Ti)} / ${f(tl.Td)}</td></tr>
    <tr><td>Ki (s⁻¹)</td><td>${f(zn.Ki)}</td><td>${f(tl.Ki)}</td></tr>
    <tr><td>Kd (s)</td><td>${f(zn.Kd)}</td><td>${f(tl.Kd)}</td></tr>`;
  const rm = rel.t.map((tt, i) => [tt, rel.ym[i]]).filter(([tt]) => tt <= 3);
  lineChart($('#chart-relay'), { title: `Ensaio do relé (d = ${f(sim.relayD)} V)`, xLabel: 'Tempo (s)', yLabel: 'Kpot·θo (V)', series: [{ x: rm.map(v => v[0]), y: rm.map(v => v[1]), color: COLORS.main, width: 1.5 }], legend: false });

  // 4. Malha fechada
  const simCL = { ...sim, dt: Math.min(1e-4, 0.05 / Math.max(p.a, p.am)) };
  const main = M.simulate(p, ctrl, simCL, 'cl');
  
  const cmp = $('#compare').checked && mode === 'pid';
  const ys = [], us = [];
  if (cmp) {
    const sz = M.simulate(p, zn, simCL, 'cl'), st = M.simulate(p, tl, simCL, 'cl');
    ys.push({ x: sz.t, y: sz.y, color: COLORS.zn, width: 1.3, label: 'ZN' }, { x: st.t, y: st.y, color: COLORS.tl, width: 1.3, dash: '6 4', label: 'Relé + TL' });
    us.push({ x: sz.t, y: sz.u, color: COLORS.zn, width: 1.3, label: 'ZN' }, { x: st.t, y: st.u, color: COLORS.tl, width: 1.3, dash: '6 4', label: 'Relé + TL' });
  }
  ys.push({ x: main.t, y: main.y, color: COLORS.main, width: 2.4, label: 'Controlador atual' });
  us.push({ x: main.t, y: main.u, color: COLORS.main, width: 2.4, label: 'Controlador atual' });
  lineChart($('#chart-y'), { title: 'Saída θo(t)', xLabel: 'Tempo (s)', yLabel: 'θo (rad)', refY: sim.ref, series: ys, yClip: [-3 * Math.abs(sim.ref), 3 * Math.abs(sim.ref)] });
  const uPeak = Math.max(...main.u.map(Math.abs));
  const uAfter = main.u.filter((_, i) => main.t[i] > 0.05).map(Math.abs);
  const uClip = sim.satOn ? sim.uMax * 1.1 : Math.max(1e-6, Math.max(...uAfter, 0)) * 1.3;
  lineChart($('#chart-u'), { title: `Sinal de controle u(t) · pico ${f(uPeak)} V`, xLabel: 'Tempo (s)', yLabel: 'u (V)', series: us, yClip: [-uClip, uClip] });

  const m = M.stepMetrics(main.t, main.y, sim.ref);
  const poles = mode === 'p' ? M.roots(M.polyAdd(pl.den, [pl.kG * ctrl.Kp])) : M.closedLoopPoles(p, ctrl);
  const dom = M.dominant(poles);
  $('#metrics').innerHTML = `<tr><th>Resposta ao degrau</th><th>Valor</th></tr>
    <tr><td>Sobressinal</td><td>${main.diverged ? '—' : f(m.Mp, 3) + '%'}</td></tr>
    <tr><td>Tempo de subida (10–90%)</td><td>${main.diverged ? '—' : f(m.tr, 3) + ' s'}</td></tr>
    <tr><td>Tempo de pico</td><td>${main.diverged ? '—' : f(m.tp, 3) + ' s'}</td></tr>
    <tr><td>Tempo de acomodação (2%)</td><td>${main.diverged ? '—' : Number.isNaN(m.ts) ? `> ${f(sim.tEnd)} s` : f(m.ts, 3) + ' s'}</td></tr>
    <tr><td>Erro ao final da simulação</td><td>${main.diverged ? '—' : f(m.ess, 3) + ' rad'}</td></tr>
    <tr><td>Pico de |u(t)|</td><td>${f(uPeak)} V</td></tr>`;
  $('#poles').innerHTML = `<tr><th>Polos em MF${mode === 'p' ? ' (controle P)' : ' (PID ideal)'}</th><th>Valor</th></tr>
    <tr><td>Raízes</td><td>${poles.map(M.fmtPole).filter((v, i, a) => a.indexOf(v) === i).join('; ')}</td></tr>
    <tr><td>ζ (par dominante)</td><td>${dom && dom.zeta !== null ? f(dom.zeta, 3) : '—'}</td></tr>
    <tr><td>ωn (rad/s)</td><td>${dom && dom.wn !== null ? f(dom.wn) : '—'}</td></tr>
    <tr><td>ωd (rad/s)</td><td>${dom && dom.wd !== null ? f(dom.wd) : '—'}</td></tr>
    <tr><td>Amortecimento</td><td><span class="badge ${dom.kind.startsWith('Inst') ? 'bad' : 'ok'}">${dom.kind}</span></td></tr>`;
  if (dom.kind.startsWith('Inst') || dom.kind.startsWith('Não') || main.diverged) $('#msg').textContent = 'Atenção: com esses valores o sistema em malha fechada não é estável (há polos sobre ou à direita do eixo imaginário).';
  const groups = [{ poles, color: COLORS.main, marker: 'x', label: 'Atual' }];
  if (cmp) groups.unshift({ poles: M.closedLoopPoles(p, zn), color: COLORS.zn, marker: 'o', label: 'ZN' });
  poleChart($('#chart-poles'), groups, 'Polos em malha fechada');

  $('#times').textContent = mode === 'pid' && ctrl.Kp > 0 ? `Ti = Kp/Ki = ${ctrl.Ki > 0 ? f(ctrl.Kp / ctrl.Ki) + ' s' : '∞'} · Td = Kd/Kp = ${f(ctrl.Kd / ctrl.Kp)} s` : '';
}

fillInputs();
run();
