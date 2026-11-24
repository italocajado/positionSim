// Confere o motor de cálculo contra os valores do relatório (Python/SciPy).
import * as M from '../js/model.js';
const p = M.DEFAULTS.plant, sim = { ...M.DEFAULTS.sim };
const close = (name, got, want, tol) => {
  const ok = Math.abs(got - want) <= tol;
  console.log(`${ok ? 'OK ' : 'ERRO'} ${name}: ${got.toFixed(4)} (esperado ${want} ± ${tol})`);
  if (!ok) process.exitCode = 1;
};
const R = M.routh(p);
close('Kcr (ganho exato 6,624; Nise arredonda para 6,63 e obtém 2623)', R.Kcr, 2625.7, 0.5); close('Pcr', R.Pcr, 0.480, 0.001);
const pl = M.plantInfo(p); close('ganho G', pl.kG, 6.62, 0.01);
const rel = M.relayTest(p, sim);
close('Ku (relé)', rel.Ku, 2365, 25); close('Pu (relé)', rel.Pu, 0.511, 0.005);
for (const [nm, c, Mp, ts, poleRe, zeta] of [
  ['ZN', M.tuneZN(R.Kcr, R.Pcr), 69.1, 2.90, -1.21, 0.125],
  ['TL', M.fromTimes(1075, 1.125, 0.0811), 40.8, 1.24, -3.08, 0.372]]) {
  const s = M.simulate(p, c, sim, 'cl'); const m = M.stepMetrics(s.t, s.y, sim.ref);
  close(`${nm} Mp`, m.Mp, Mp, 1.0); close(`${nm} ts`, m.ts, ts, 0.06);
  close(`${nm} u pico`, Math.max(...s.u), 0.318 * c.Kp * 11, 0.02 * 0.318 * c.Kp * 11);
  const d = M.dominant(M.closedLoopPoles(p, c)); close(`${nm} Re polo dom.`, d.pole.re, poleRe, 0.03); close(`${nm} ζ`, d.zeta, zeta, 0.005);
}
const ol = M.simulate(p, null, { ...sim, tEnd: 10, uOL: 1 }, 'ol');
close('MA θo(10 s)', ol.y.at(-1), 0.1218 * (10 - 0.595), 0.01);
console.log('raízes cúbica', M.plantInfo(p).poles.map(M.fmtPole).join('; '));
