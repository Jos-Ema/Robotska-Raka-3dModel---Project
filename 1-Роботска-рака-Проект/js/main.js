/**
 * main.js — Three.js сцена, UI настани, директна/инверзна кинематика, анимација.
 * Сите роботски објекти 'живеат' во група `world` која е ротирана за -90° околу X,
 * така што DH координатниот систем (Z нагоре) се совпаѓа со Three.js (Y нагоре).
 */
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { RobotArm } from './robot.js';
import {
  forwardKinematics, rpyFromMatrix, inverseKinematicsAll, jacobian,
  singularityInfo, belowFloor, maxReach
} from './kinematics.js';
import { buildSliders, updateSliders } from './ui.js';

const D2R = Math.PI / 180;
const R2D = 180 / Math.PI;
const $ = (id) => document.getElementById(id);

function showError(msg) {
  let b = document.getElementById('err-banner');
  if (!b) {
    b = document.createElement('div');
    b.id = 'err-banner';
    b.style.cssText = 'position:fixed;left:0;top:0;right:340px;z-index:99;background:#7f1d1d;color:#fff;padding:8px 12px;font:12px monospace;white-space:pre-wrap';
    document.body.appendChild(b);
  }
  b.textContent += msg + '\n';
}
window.addEventListener('error', (e) => showError('Грешка: ' + e.message));
window.addEventListener('unhandledrejection', (e) => showError('Грешка: ' + (e.reason?.message || e.reason)));

const cfgRes = await fetch('config.json');
if (!cfgRes.ok) {
  showError('404: не се наоѓа config.json (мора да е во истата папка како index.html). Страницата мора да се отвори преку сервер, не со двоен клик.');
  throw new Error('config.json missing');
}
const configData = await cfgRes.json();
const DH = configData.joints;
const FLOOR_MARGIN = configData.floorMargin ?? 0.02;

// Поставување сцена
const canvas = $('scene');
const renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
renderer.shadowMap.enabled = true;

const scene = new THREE.Scene();
scene.background = new THREE.Color(0x11151c);

const camera = new THREE.PerspectiveCamera(50, 1, 0.01, 100);
camera.position.set(0.7, 0.55, 0.7);

const controls = new OrbitControls(camera, canvas); // ротирање / зумирање / панорамирање
controls.enableDamping = true;
controls.target.set(0, 0.2, 0);
controls.update();

scene.add(new THREE.HemisphereLight(0xffffff, 0x334155, 1.4));
const dirLight = new THREE.DirectionalLight(0xffffff, 2.0);
dirLight.position.set(2, 4, 3);
dirLight.castShadow = true;
scene.add(dirLight);
scene.add(new THREE.GridHelper(4, 20, 0x475569, 0x1e293b));

const world = new THREE.Group();
world.rotation.x = -Math.PI / 2; // DH (Z-up) -> Three.js (Y-up)
scene.add(world);

// Поставување Робот
const robot = new RobotArm(world, DH, configData.parts, { modelScale: configData.modelScale ?? 0.001, gripper: configData.gripper });
window.robot = robot;
import('./calibration.js')
  .then((m) => m.setupCalibration(robot, $('calib-body')))
  .catch((e) => showError('Калибрацијата не се вчита (недостасува js/calibration.js?): ' + e.message));

const q = new Array(DH.length).fill(0); // тековни агли (rad)

// Маркер на целта
const targetMesh = new THREE.Mesh(
  new THREE.SphereGeometry(0.01, 20, 20),
  new THREE.MeshStandardMaterial({ color: 0xff00ff, emissive: 0x440044 })
);
targetMesh.visible = false;
targetMesh.add(new THREE.AxesHelper(0.06));
world.add(targetMesh);

// Облак на работниот простор
let workspacePoints = null;
function generateWorkspace() {
  const pts = [];
  for (let i = 0; i < 5000; i++) {
    const qs = DH.map((j) => (j.min + Math.random() * (j.max - j.min)) * D2R);
    if (belowFloor(qs, DH, FLOOR_MARGIN)) continue;
    const { T } = forwardKinematics(qs, DH);
    pts.push(T[0][3], T[1][3], T[2][3]);
  }
  const geom = new THREE.BufferGeometry();
  geom.setAttribute('position', new THREE.Float32BufferAttribute(pts, 3));
  workspacePoints = new THREE.Points(
    geom,
    new THREE.PointsMaterial({ color: 0x00ffcc, size: 0.006, transparent: true, opacity: 0.35, depthWrite: false })
  );
  world.add(workspacePoints);
}

// Функција за клешти (лизгач 0 = затворено, 100 = отворено)
const gripEl = $('grip');
gripEl.value = robot.gripperValue;
$('grip-val').textContent = `${gripEl.value}%`;
gripEl.addEventListener('input', () => {
  robot.setGripper(parseFloat(gripEl.value));
  $('grip-val').textContent = `${gripEl.value}%`;
  recordSample();
});

//Траекторија (за CSV експорт)
const trajectory = [];
const t0 = performance.now();
function recordSample() {
  const { T } = forwardKinematics(q, DH);
  const rpy = rpyFromMatrix(T);
  if (trajectory.length < 20000) {
    trajectory.push([((performance.now() - t0) / 1000).toFixed(3),
      ...q.map((v) => (v * R2D).toFixed(2)),
      T[0][3].toFixed(4), T[1][3].toFixed(4), T[2][3].toFixed(4),
      ...rpy.map((v) => v.toFixed(2)), gripEl.value]);
  }
}

// Прикажување на податоци
function setStatus(text, color) {
  const el = $('ik-status');
  el.textContent = text;
  el.style.color = color || '';
}

function updateScene() {
  robot.setAngles(q);
  const { T } = forwardKinematics(q, DH);
  const p = [T[0][3], T[1][3], T[2][3]];
  const rpy = rpyFromMatrix(T);

  $('data-q').textContent = q.map((v) => (v * R2D).toFixed(1)).join(', ');
  $('data-pos').textContent = p.map((v) => v.toFixed(3)).join(', ');
  $('data-ori').textContent = rpy.map((v) => v.toFixed(1)).join(', ');

  const J = jacobian(q, DH);
  $('jacobian').textContent = J.map((row) => row.map((v) => v.toFixed(3).padStart(7)).join(' ')).join('\n');

  const posOnly = $('ik-pos-only').checked;
  const s = singularityInfo(q, DH, posOnly);
  const sEl = $('sing-info');
  sEl.textContent = `Манипулабилност w = ${s.w.toExponential(2)}` +
    (s.singular ? ` ⚠ близу сингуларитет${s.types.length ? ': ' + s.types.join('; ') : ''}` : ' ✓');
  sEl.style.color = s.singular ? '#fbbf24' : '#34d399';
}

//Лизгачи за зглобовите (директна кинематика)
const qDeg = () => q.map((v) => v * R2D);
const sliders = buildSliders($('jointSliders'), DH, (i, deg) => {
  animTargetQ = null; // рачно движење ја прекинува анимацијата
  const prev = q[i];
  const wasBad = belowFloor(q, DH, FLOOR_MARGIN);
  q[i] = deg * D2R;
  if ($('floor-guard').checked && !wasBad && belowFloor(q, DH, FLOOR_MARGIN)) {
    q[i] = prev; // не дозволувај раката да влезе во поставениот под
    updateSliders(sliders, qDeg());
    setStatus('⚠ Движењето е блокирано: раката би го допрела подот', '#fbbf24');
    return;
  }
  recordSample();
  updateScene();
});

// Инверзна кинематика
const ikIds = ['x', 'y', 'z', 'r', 'p', 'yaw'];
const ikSliders = ikIds.map((id) => {
  const el = $(`ik-${id}`);
  const valEl = $(`ik-${id}-v`);
  el.addEventListener('input', () => {
    const num = parseFloat(el.value);
    valEl.textContent = ['r', 'p', 'yaw'].includes(id) ? num.toFixed(0) : num.toFixed(3);
  });
  return el;
});

let animStartQ = null, animTargetQ = null, animT = 0;
function animateTo(targetQ) {
  animStartQ = q.slice();
  animTargetQ = targetQ.slice();
  animT = 0;
}
const lerpAngle = (a, b, t) => {
  let d = b - a;
  while (d > Math.PI) d -= 2 * Math.PI;
  while (d < -Math.PI) d += 2 * Math.PI;
  return a + d * t;
};

function renderSolutions(list) {
  const box = $('ik-solutions');
  box.innerHTML = '';
  if (list.length < 2) return;
  const title = document.createElement('div');
  title.textContent = `Различни решенија (${list.length}) — кликни за избор:`;
  box.appendChild(title);
  list.forEach((s, k) => {
    const b = document.createElement('button');
    b.type = 'button';
    b.className = 'sol-btn';
    b.textContent = `#${k + 1}: ` + s.q.map((v) => Math.round(v * R2D)).join(', ');
    b.addEventListener('click', () => animateTo(s.q));
    box.appendChild(b);
  });
}

$('ik-solve').addEventListener('click', () => {
  const posOnly = $('ik-pos-only').checked;
  const v = ikSliders.map((el) => parseFloat(el.value));
  const target = { pos: v.slice(0, 3), rpy: v.slice(3, 6) };
  targetMesh.position.set(...target.pos);
  targetMesh.rotation.set(0, 0, 0);
  if (!posOnly) {
    // прикажи ја и целната ориентација (RPY: Rz·Ry·Rx)
    targetMesh.rotation.order = 'ZYX';
    targetMesh.rotation.set(v[3] * D2R, v[4] * D2R, v[5] * D2R);
  }
  targetMesh.visible = true;

  const res = inverseKinematicsAll(q, target, DH, { positionOnly: posOnly, floorMargin: FLOOR_MARGIN });
  renderSolutions(res.solutions);

  if (res.solutions.length) {
    const s = res.solutions[0];
    setStatus(`✅ Најдени ${res.solutions.length} решенија (грешка: ${s.error.toFixed(4)})`, '#34d399');
    animateTo(s.q);
    return;
  }

  //Доколку нема решение -> објасни зошто
  const sh = forwardKinematics(new Array(DH.length).fill(0), DH).frames[1];
  const dist = Math.hypot(target.pos[0] - sh[0][3], target.pos[1] - sh[1][3], target.pos[2] - sh[2][3]);
  const reach = maxReach(DH);
  let msg;
  if (dist > reach) {
    msg = `⚠ Целта е надвор од работниот простор (растојание од рамото ${dist.toFixed(2)} m > максимум ≈ ${reach.toFixed(2)} m)`;
  } else if (res.floorBlocked) {
    msg = '⚠ Целта е достижна само ако раката помине низ подот';
  } else {
    msg = '⚠ Нема решение (недостижна ориентација, граници на зглобови или сингуларитет)';
  }
  if (res.best) {
    msg += ` — најблиска поза, грешка: ${res.best.error.toFixed(3)}`;
    animateTo(res.best.q);
  }
  setStatus(msg, '#fbbf24');
});

$('ik-reset').addEventListener('click', () => {
  animStartQ = animTargetQ = null;
  q.fill(0);
  gripEl.value = configData.gripper?.default ?? 50;
  gripEl.dispatchEvent(new Event('input'));
  updateSliders(sliders, qDeg());
  updateScene();
  targetMesh.visible = false;
  trajectory.length = 0;
  $('ik-solutions').innerHTML = '';
  setStatus('');
});

$('ik-show-workspace').addEventListener('change', (e) => {
  if (e.target.checked && !workspacePoints) generateWorkspace();
  if (workspacePoints) workspacePoints.visible = e.target.checked;
});
$('show-axes').addEventListener('change', (e) => robot.showAxes(e.target.checked));
$('ik-pos-only').addEventListener('change', updateScene);

// Експорт на траекторијата (сите примероци од движењето)
$('ik-export').addEventListener('click', () => {
  if (!trajectory.length) recordSample();
  const header = 't,q1,q2,q3,q4,q5,q6,x,y,z,roll,pitch,yaw,gripper';
  const csv = header + '\n' + trajectory.map((r) => r.join(',')).join('\n') + '\n';
  const url = URL.createObjectURL(new Blob([csv], { type: 'text/csv;charset=utf-8;' }));
  const a = document.createElement('a');
  a.href = url;
  a.download = 'trajectory.csv';
  a.click();
  URL.revokeObjectURL(url);
});

// Главна јамка 
function animate() {
  requestAnimationFrame(animate);
  if (animStartQ && animTargetQ) {
    animT = Math.min(1, animT + 0.02);
    const s = animT * animT * (3 - 2 * animT);
    for (let i = 0; i < q.length; i++) q[i] = lerpAngle(animStartQ[i], animTargetQ[i], s);
    if (animT >= 1) animStartQ = animTargetQ = null;
    updateSliders(sliders, qDeg());
    recordSample();
    updateScene();
  }
  controls.update();
  renderer.render(scene, camera);
}

function handleResize() {
  const w = canvas.clientWidth || window.innerWidth;
  const h = canvas.clientHeight || window.innerHeight;
  camera.aspect = Math.max(0.1, w / Math.max(1, h));
  camera.updateProjectionMatrix();
  renderer.setSize(w, h, false);
}
window.addEventListener('resize', handleResize);
handleResize();
updateScene();
animate();