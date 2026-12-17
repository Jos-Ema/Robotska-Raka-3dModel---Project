/**
 * calibration.js — мал панел за порамнување на STL деловите на раката.
 * Се избира дел, се поместува со лизгачите додека не легне на скелетот, па со "Копирај JSON" можеме да ја зачуваме 
 * новата положба во config.json
 */
import * as THREE from 'three';

export function setupCalibration(robot, container) {
  const files = Object.keys(robot.partsCfg);
  const r = (v, d = 3) => Number(v).toFixed(d);
  container.innerHTML = `
    <label class="cal-row">Дел:
      <select id="cal-part">${files.map((f) => `<option value="${f}">${f}</option>`).join('')}</select></label>
    <label class="cal-row">Рамка:
      <select id="cal-frame">${robot.frames.map((_, i) => `<option value="${i}">${i === 0 ? '0 (база)' : i + ' (' + robot.DH[i - 1].name + ')'}</option>`).join('')}</select></label>
    <div id="cal-size" class="cal-size"></div>
    <div id="cal-sliders"></div>
    <div class="ik-buttons"><button id="cal-copy" type="button">Копирај JSON</button></div>
    <textarea id="cal-out" rows="5" readonly placeholder="Овде излегува JSON за config.json → parts"></textarea>`;

  const sel = container.querySelector('#cal-part');
  const frameSel = container.querySelector('#cal-frame');
  const sizeEl = container.querySelector('#cal-size');
  const box = container.querySelector('#cal-sliders');
  const out = container.querySelector('#cal-out');

  const defs = [
    ['pos', 0, 'X', -0.6, 0.6, 0.005], ['pos', 1, 'Y', -0.6, 0.6, 0.005], ['pos', 2, 'Z', -0.6, 0.6, 0.005],
    ['rot', 0, 'Rx°', -180, 180, 1], ['rot', 1, 'Ry°', -180, 180, 1], ['rot', 2, 'Rz°', -180, 180, 1],
    ['scale', 0, 'Скала', 0.2, 3, 0.01]
  ];
  box.innerHTML = defs.map(([k, i, label, mn, mx, st], n) => `
    <label class="cal-row">${label}
      <input type="range" data-n="${n}" min="${mn}" max="${mx}" step="${st}" value="0"><span id="cal-v${n}">0</span></label>`).join('');
  const inputs = [...box.querySelectorAll('input')];

  let highlighted = null;
  const highlight = (mesh) => {
    if (highlighted) highlighted.material.emissive.setHex(0x000000);
    highlighted = mesh;
    if (mesh) mesh.material.emissive.setHex(0x553300);
  };

  function load() {
    const m = robot.parts[sel.value];
    inputs.forEach((x) => { x.disabled = !m; });
    if (!m) { sizeEl.textContent = 'Моделот сѐ уште не е вчитан (проверете models/ и конзола)'; return; }
    highlight(m);
    frameSel.value = m.userData.frame;
    const s = m.userData.size;
    sizeEl.textContent = `Големина: ${r(s.x)} × ${r(s.y)} × ${r(s.z)} m`;
    const b = robot.base[sel.value];
    const e = new THREE.Euler().setFromQuaternion(b.quat, m.rotation.order);
    const vals = [b.pos.x, b.pos.y, b.pos.z, e.x * 180 / Math.PI, e.y * 180 / Math.PI, e.z * 180 / Math.PI, b.scale.x];
    inputs.forEach((inp, n) => { inp.value = vals[n]; box.querySelector(`#cal-v${n}`).textContent = r(vals[n], n < 3 || n === 6 ? 3 : 0); });
  }

  inputs.forEach((inp) => inp.addEventListener('input', () => {
    const m = robot.parts[sel.value];
    if (!m) return;
    const v = inputs.map((x) => parseFloat(x.value));
    robot.editPart(sel.value, [v[0], v[1], v[2]], [v[3] * Math.PI / 180, v[4] * Math.PI / 180, v[5] * Math.PI / 180], v[6]);
    inputs.forEach((x, n) => { box.querySelector(`#cal-v${n}`).textContent = r(x.value, n < 3 || n === 6 ? 3 : 0); });
  }));

  sel.addEventListener('change', load);
  frameSel.addEventListener('change', () => robot.setPartFrame(sel.value, parseInt(frameSel.value, 10)));
  container.querySelector('#cal-copy').addEventListener('click', () => {
    const txt = JSON.stringify(robot.exportPartsConfig(), null, 2);
    out.value = txt;
    navigator.clipboard?.writeText(txt).catch(() => {});
    console.log(txt);
  });

  robot.onPartLoaded = (file) => { if (file === sel.value) load(); };
  const det = container.closest('details');
  det?.addEventListener('toggle', () => (det.open ? load() : highlight(null)));
  load();
  if (det && !det.open) highlight(null);
}
