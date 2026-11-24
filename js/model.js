// Motor de cálculo do simulador PID de posição de azimute de antena.
// Planta (Nise, Configuração 1): amplificador K1/(s+a) -> motor e carga Km/[s(s+am)] -> engrenagem Kg.
// Potenciômetros Kpot na entrada e na realimentação. O PID age sobre o erro em tensão: e = Kpot·(r − θo).

export const DEFAULTS = {
  plant: { Kpot: 0.318, K1: 100, a: 100, Km: 2.083, am: 1.71, Kg: 0.1 },
  sim: { ref: 1, tEnd: 3, N: 10, satOn: false, uMax: 100, relayD: 1 },
};

// ---------- polinômios ----------
export const polyMul = (p, q) => {
  const r = new Array(p.length + q.length - 1).fill(0);
  p.forEach((a, i) => q.forEach((b, j) => { r[i + j] += a * b; }));
  return r;
};
export const polyAdd = (p, q) => {
  const n = Math.max(p.length, q.length), r = new Array(n).fill(0);
  p.forEach((a, i) => { r[n - p.length + i] += a; });
  q.forEach((b, i) => { r[n - q.length + i] += b; });
  return r;
};

// Raízes por Durand-Kerner (coeficientes do maior para o menor grau).
export function roots(coefs) {
  let c = coefs.slice();
  while (c.length > 1 && Math.abs(c[0]) < 1e-14) c.shift();
  const n = c.length - 1;
  if (n < 1) return [];
  c = c.map(x => x / c[0]);
  const cx = (re, im) => ({ re, im });
  const mul = (x, y) => cx(x.re * y.re - x.im * y.im, x.re * y.im + x.im * y.re);
  const sub = (x, y) => cx(x.re - y.re, x.im - y.im);
  const div = (x, y) => { const d = y.re * y.re + y.im * y.im; return cx((x.re * y.re + x.im * y.im) / d, (x.im * y.re - x.re * y.im) / d); };
  const bound = 1 + Math.max(...c.slice(1).map(Math.abs));
  let z = Array.from({ length: n }, (_, k) => cx(bound * 0.9 * Math.cos(2 * Math.PI * k / n + 0.4), bound * 0.9 * Math.sin(2 * Math.PI * k / n + 0.4)));
  const evalP = x => c.reduce((acc, a) => { const m = mul(acc, x); return cx(m.re + a, m.im); }, cx(0, 0));
  for (let it = 0; it < 2000; it++) {
    let delta = 0;
    z = z.map((zi, i) => {
      let den = cx(1, 0);
      z.forEach((zj, j) => { if (j !== i) den = mul(den, sub(zi, zj)); });
      const step = div(evalP(zi), den);
      delta = Math.max(delta, Math.hypot(step.re, step.im));
      return sub(zi, step);
    });
    if (delta < 1e-12) break;
  }
  return z.map(r => ({ re: Math.abs(r.re) < 1e-10 ? 0 : r.re, im: Math.abs(r.im) < 1e-9 ? 0 : r.im }))
    .sort((p, q) => q.re - p.re || q.im - p.im);
}

// ---------- planta ----------
export function plantInfo(p) {
  const kP = p.K1 * p.Km * p.Kg;            // ganho de θo/U
  const kG = p.Kpot * kP;                   // ganho do ramo direto equivalente G(s)
  const den = polyMul([1, 0], polyMul([1, p.am], [1, p.a])); // s(s+am)(s+a)
  return { kP, kG, den, poles: roots(den) };
}

// Routh para fechamento com ganho K: s³ + c2 s² + c1 s + kG·K
export function routh(p) {
  const { kG, den } = plantInfo(p);
  const c2 = den[1], c1 = den[2];
  const Kcr = c2 * c1 / kG;
  const wcr = Math.sqrt(c1);
  return { c2, c1, kG, Kcr, wcr, Pcr: 2 * Math.PI / wcr,
    rows: [['s³', '1', fmt(c1, 6)], ['s²', fmt(c2, 6), `${fmt(kG)}K`], ['s¹', `(${fmt(c2 * c1, 7)} − ${fmt(kG)}K)/${fmt(c2, 6)}`, '0'], ['s⁰', `${fmt(kG)}K`, '—']] };
}

// ---------- controladores ----------
export const fromTimes = (Kp, Ti, Td) => ({ Kp, Ki: Ti > 0 ? Kp / Ti : 0, Kd: Kp * Td, Ti, Td });
export function tuneZN(Kcr, Pcr) { return fromTimes(0.6 * Kcr, 0.5 * Pcr, 0.125 * Pcr); }
export function tuneTL(Ku, Pu) { return fromTimes(Ku / 2.2, 2.2 * Pu, Pu / 6.3); }

// ---------- simulação no tempo (RK4) ----------
// Estados: va (saída do amplificador), w (velocidade do motor), th (ângulo do motor), xi (integral do erro), z (erro filtrado).
// mode: 'ol' (u = uOL constante), 'cl' (PID), 'relay' (relé ±d sobre o erro).
export function simulate(p, ctrl, sim, mode = 'cl') {
  const tEnd = sim.tEnd, dt = sim.dt || 1e-4;
  const { Kp = 0, Ki = 0, Kd = 0 } = ctrl || {};
  const Tf = Kd > 0 ? (Kp > 0 ? Kd / (Kp * (sim.N || 10)) : 1e-3) : 1;
  const sat = sim.satOn ? sim.uMax : Infinity;
  const r = mode === 'cl' ? sim.ref : 0;
  let x = [0, 0, 0, 0, 0];
  let relayState = 1;
  const control = (s) => {
    const th = p.Kg * s[2];
    const e = p.Kpot * (r - th);
    if (mode === 'ol') return { u: sim.uOL ?? 1, e, raw: sim.uOL ?? 1 };
    if (mode === 'relay') return { u: relayState * sim.relayD, e, raw: 0 };
    const D = Kd > 0 ? Kd * (e - s[4]) / Tf : 0;
    const raw = Kp * e + Ki * s[3] + D;
    return { u: Math.max(-sat, Math.min(sat, raw)), e, raw };
  };
  const f = (s, u, e, raw) => {
    const saturated = raw !== u && Math.sign(e) === Math.sign(raw);
    return [
      -p.a * s[0] + p.K1 * u,
      -p.am * s[1] + p.Km * s[0],
      s[1],
      (mode === 'cl' && !saturated) ? e : 0,     // anti-windup por clamping
      Kd > 0 ? (e - s[4]) / Tf : 0,
    ];
  };
  const n = Math.round(tEnd / dt), every = Math.max(1, Math.round(n / 1500));
  const t = [], y = [], u = [];
  // condição inicial do filtro derivativo: z(0) = 0 com e(0+) = Kpot·r → produz o "chute" derivativo
  for (let k = 0; k <= n; k++) {
    const c = control(x);
    if (mode === 'relay') { const e = c.e; if (e > 0) relayState = 1; else if (e < 0) relayState = -1; if (k === 0) relayState = 1; c.u = relayState * sim.relayD; }
    if (k % every === 0) { t.push(k * dt); y.push(p.Kg * x[2]); u.push(c.u); }
    const add = (s, d, h) => s.map((v, i) => v + h * d[i]);
    const k1 = f(x, c.u, c.e, c.raw);
    const s2 = add(x, k1, dt / 2), c2 = mode === 'cl' ? control(s2) : c; const k2 = f(s2, c2.u, c2.e, c2.raw);
    const s3 = add(x, k2, dt / 2), c3 = mode === 'cl' ? control(s3) : c; const k3 = f(s3, c3.u, c3.e, c3.raw);
    const s4 = add(x, k3, dt), c4 = mode === 'cl' ? control(s4) : c; const k4 = f(s4, c4.u, c4.e, c4.raw);
    x = x.map((v, i) => v + dt / 6 * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]));
    if (!x.every(Number.isFinite) || Math.abs(x[2]) > 1e9) return { t, y, u, diverged: true };
  }
  return { t, y, u, diverged: false };
}

// Ensaio do relé: mede amplitude e período do ciclo-limite da tensão medida Kpot·θo.
export function relayTest(p, sim) {
  const tEnd = Math.max(6, sim.relayT || 6);
  const res = simulate(p, null, { ...sim, tEnd, dt: 2e-5, relayD: sim.relayD }, 'relay');
  const ym = res.y.map(v => p.Kpot * v);
  const start = res.t.findIndex(tt => tt >= tEnd / 2);
  const tail = ym.slice(start), tt = res.t.slice(start);
  const a = (Math.max(...tail) - Math.min(...tail)) / 2;
  const mean = tail.reduce((s, v) => s + v, 0) / tail.length;
  const zc = [];
  for (let i = 1; i < tail.length; i++) if (tail[i - 1] < mean && tail[i] >= mean) {
    const fr = (mean - tail[i - 1]) / (tail[i] - tail[i - 1]); zc.push(tt[i - 1] + fr * (tt[i] - tt[i - 1]));
  }
  const Pu = zc.length > 1 ? (zc[zc.length - 1] - zc[0]) / (zc.length - 1) : NaN;
  const Ku = 4 * sim.relayD / (Math.PI * a);
  return { a, Pu, Ku, t: res.t, ym };
}

// ---------- polos em MF e métricas ----------
export function closedLoopPoles(p, ctrl) {
  const { kG, den } = plantInfo(p);
  const { Kp = 0, Ki = 0, Kd = 0 } = ctrl;
  const ch = polyAdd(polyMul(den, [1, 0]), [kG * Kd, kG * Kp, kG * Ki]);
  return roots(ch);
}

export function dominant(poles) {
  const cpx = poles.filter(q => q.im > 0);
  if (!poles.length) return null;
  const unstable = poles.some(q => q.re > 1e-9);
  const marginal = !unstable && poles.some(q => Math.abs(q.re) <= 1e-9);
  if (!cpx.length) {
    const realDom = poles.reduce((m, q) => (q.re > m.re ? q : m));
    return { kind: unstable ? 'Instável' : marginal ? 'Marginalmente estável' : 'Superamortecido (raízes reais)', pole: realDom, zeta: null, wn: null, wd: null };
  }
  const d = cpx.reduce((m, q) => (q.re > m.re ? q : m));
  const wn = Math.hypot(d.re, d.im), zeta = -d.re / wn;
  let kind = 'Subamortecido';
  if (unstable) kind = 'Instável';
  else if (marginal || Math.abs(zeta) < 1e-6) kind = 'Não amortecido (oscilação sustentada)';
  return { kind, pole: d, zeta, wn, wd: d.im };
}

export function stepMetrics(t, y, ref) {
  const n = y.length, yEnd = y[n - 1];
  const peak = Math.max(...y), ip = y.indexOf(peak);
  const Mp = ref !== 0 ? Math.max(0, (peak - ref) / Math.abs(ref) * 100) : 0;
  const i10 = y.findIndex(v => v >= 0.1 * ref), i90 = y.findIndex(v => v >= 0.9 * ref);
  let iS = -1;
  for (let i = n - 1; i >= 0; i--) if (Math.abs(y[i] - ref) > 0.02 * Math.abs(ref)) { iS = i; break; }
  const settled = iS < n - 1;
  return {
    Mp, tp: t[ip],
    tr: i10 >= 0 && i90 >= 0 ? t[i90] - t[i10] : NaN,
    ts: settled ? t[Math.min(iS + 1, n - 1)] : NaN,
    ess: ref - yEnd,
  };
}

export function fmt(v, d = 4) {
  if (v === null || v === undefined || Number.isNaN(v)) return '—';
  if (!Number.isFinite(v)) return '∞';
  const a = Math.abs(v);
  let s;
  if (a !== 0 && (a < 1e-3 || a >= 1e6)) s = v.toExponential(2);
  else s = Number(v.toPrecision(d)).toString();
  return s.replace('.', ',');
}
export const fmtPole = q => q.im === 0 ? fmt(q.re) : `${fmt(q.re)} ± j${fmt(Math.abs(q.im))}`;
