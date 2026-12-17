/**
 * robot.js — гради кинематички ланец од THREE.Group рамки (по една за секој DH зглоб),
 * ги закачува STL деловите на соодветната рамка и ја анимира механиката на клештите.
 * Секоја рамка i има matrix = Rz(theta)·Tz(d)·Tx(a)·Rx(alpha) (истата DH матрица како во kinematics.js),
 * па 3D моделот и математичката директна кинематика секогаш се совпаѓаат.
 */
import * as THREE from 'three';
import { STLLoader } from 'three/addons/loaders/STLLoader.js';
import { dhMatrix, jointTheta } from './kinematics.js';

const D2R = Math.PI / 180;
const AXIS_VEC = { x: new THREE.Vector3(1, 0, 0), y: new THREE.Vector3(0, 1, 0), z: new THREE.Vector3(0, 0, 1) };

export class RobotArm {
  /**
   * @param parent    THREE.Object3D (Z-up група)
   * @param DH        низа од зглобови од config.json
   * @param partsCfg  { 'клуч': {file?,frame,color,center,alignLong,scale,pos,rot,order} }
   * @param opts      { modelScale, modelsPath, gripper }
   */
  constructor(parent, DH, partsCfg, opts = {}) {
    this.DH = DH;
    this.partsCfg = partsCfg || {};
    this.modelScale = opts.modelScale ?? 0.001;
    this.modelsPath = opts.modelsPath ?? 'models/';
    this.gripperCfg = opts.gripper || null;
    this.gripperValue = this.gripperCfg?.default ?? 50; // 0 = затворено, 100 = отворено
    this.frames = [];
    this.axes = [];
    this.parts = {};    // клуч -> THREE.Mesh
    this.base = {};     // клуч -> почетна (калибрирана) поза на делот, без анимација на клештите
    this.onPartLoaded = null;

    for (let i = 0; i <= DH.length; i++) {
      const g = new THREE.Group();
      g.name = i === 0 ? 'Base' : `Frame_${i}_${DH[i - 1].name || ''}`;
      g.matrixAutoUpdate = false;
      const axes = new THREE.AxesHelper(0.05);
      g.add(axes);
      this.axes.push(axes);
      (i === 0 ? parent : this.frames[i - 1]).add(g);
      this.frames.push(g);
    }
    this.setAngles(new Array(DH.length).fill(0));
    this.loadParts();
  }

  loadParts() {
    const loader = new STLLoader();
    for (const [key, cfg] of Object.entries(this.partsCfg)) {
      const stl = cfg.file || key; // повеќе примероци од ист STL (на пр. gripper_link_2 -> gripper_link.stl)
      loader.load(
        this.modelsPath + stl,
        (geometry) => this.addPart(key, cfg, geometry),
        undefined,
        (err) => {
          console.warn(`Не се вчита ${this.modelsPath}${stl}`, err);
          window.dispatchEvent(new ErrorEvent('error', { message: `404: не се наоѓа ${this.modelsPath}${stl}` }));
        }
      );
    }
  }

  addPart(key, cfg, geometry) {
    geometry.scale(this.modelScale, this.modelScale, this.modelScale);
    if (cfg.center !== false) {
      geometry.computeBoundingBox();
      const c = geometry.boundingBox.getCenter(new THREE.Vector3());
      geometry.translate(-c.x, -c.y, -c.z);
    }
    geometry.computeBoundingBox();
    if (cfg.alignLong && AXIS_VEC[cfg.alignLong]) {
      const s = geometry.boundingBox.getSize(new THREE.Vector3());
      const longest = s.x >= s.y && s.x >= s.z ? 'x' : s.y >= s.z ? 'y' : 'z';
      if (longest !== cfg.alignLong) {
        geometry.applyQuaternion(new THREE.Quaternion().setFromUnitVectors(AXIS_VEC[longest], AXIS_VEC[cfg.alignLong]));
      }
    }
    geometry.computeVertexNormals();
    geometry.computeBoundingBox();

    const mat = new THREE.MeshStandardMaterial({ color: cfg.color || '#dddddd', metalness: 0.3, roughness: 0.55 });
    const mesh = new THREE.Mesh(geometry, mat);
    mesh.name = key;
    mesh.castShadow = mesh.receiveShadow = true;
    mesh.position.set(...(cfg.pos || [0, 0, 0]));
    mesh.rotation.order = cfg.order || 'XYZ'; // 'ZYX' => R = Rz·Ry·Rx
    mesh.rotation.set(...(cfg.rot || [0, 0, 0]).map((d) => d * D2R));
    mesh.scale.setScalar(cfg.scale || 1);
    mesh.userData.frame = cfg.frame ?? 0;
    mesh.userData.size = geometry.boundingBox.getSize(new THREE.Vector3());

    this.frames[mesh.userData.frame].add(mesh);
    this.parts[key] = mesh;
    this.syncBase(key);
    this.applyGripper();
    if (this.onPartLoaded) this.onPartLoaded(key, mesh);
  }

  // Тековната поза на делот ја памти како „почетна“ (без движење на клештите). 
  syncBase(key) {
    const m = this.parts[key];
    if (m) this.base[key] = { pos: m.position.clone(), quat: m.quaternion.clone(), scale: m.scale.clone() };
  }

  // Менува дел (калибрација) така што почетната поза остане точна и при движење на клештите. 
  editPart(key, pos, rotRad, scale) {
    const m = this.parts[key];
    if (!m) return;
    const g = this.gripperValue;
    this.setGripper(this.gripperCfg?.default ?? 50);
    m.position.set(...pos);
    m.rotation.set(...rotRad);
    m.scale.setScalar(scale);
    this.syncBase(key);
    this.setGripper(g);
  }

  setPartFrame(key, frameIdx) {
    const m = this.parts[key];
    if (!m) return;
    this.frames[frameIdx].add(m);
    m.userData.frame = frameIdx;
  }

  // Конфигурација на деловите (за копирање во config.json → parts).
  exportPartsConfig() {
    const out = {};
    const r = (v) => Math.round(v * 10000) / 10000;
    for (const [key, cfg] of Object.entries(this.partsCfg)) {
      const m = this.parts[key], b = this.base[key];
      if (!m || !b) { out[key] = cfg; continue; }
      const e = new THREE.Euler().setFromQuaternion(b.quat, m.rotation.order);
      out[key] = {
        ...cfg,
        frame: m.userData.frame,
        order: m.rotation.order,
        scale: r(b.scale.x),
        pos: b.pos.toArray().map(r),
        rot: [e.x, e.y, e.z].map((v) => Math.round((v / D2R) * 10) / 10)
      };
    }
    return out;
  }

  // Клешти: паралелограмски механизам
  // Запченикот (лост) се врти околу својот зглоб B1, линкот околу својот зглоб B2 за ист агол,
  // а прстот се поместува паралелно (транслација). Левата и десната страна се вртат спротивно.
  setGripper(value) {
    this.gripperValue = value;
    this.applyGripper();
  }

  applyGripper() {
    const g = this.gripperCfg;
    if (!g) return;
    const theta = ((this.gripperValue / 100) - 0.5) * 2 * (g.range ?? 25) * D2R;
    const baseM = (k) => new THREE.Matrix4().compose(this.base[k].pos, this.base[k].quat, this.base[k].scale);
    const pt = (k, arr) => new THREE.Vector3(...arr).applyMatrix4(baseM(k));
    const rotAbout = (P, a) => new THREE.Matrix4().makeTranslation(P.x, P.y, P.z)
      .multiply(new THREE.Matrix4().makeRotationX(a))
      .multiply(new THREE.Matrix4().makeTranslation(-P.x, -P.y, -P.z));
    const put = (k, op) => {
      const m = this.parts[k];
      if (m && this.base[k]) op.clone().multiply(baseM(k)).decompose(m.position, m.quaternion, m.scale);
    };

    for (const side of g.sides) {
      const a = side.sign * theta;
      if (!this.parts[side.gear] || !this.base[side.gear]) continue;
      const B1 = pt(side.gear, g.gearPivot);
      const G = pt(side.gear, g.gearLever);
      put(side.gear, rotAbout(B1, a));
      if (this.base[side.finger]) {
        const v = G.clone().sub(B1);
        const d = v.clone().applyMatrix4(new THREE.Matrix4().makeRotationX(a)).sub(v);
        put(side.finger, new THREE.Matrix4().makeTranslation(d.x, d.y, d.z));
      }
      for (const lk of side.links) {
        if (!this.base[lk]) continue;
        const [E1, E2] = g.linkEnds.map((e) => pt(lk, e));
        const pivot = E1.distanceTo(G) > E2.distanceTo(G) ? E1 : E2; // крајот подалеку од лостот е на базата
        put(lk, rotAbout(pivot, a));
      }
    }
  }

  showAxes(v) { this.axes.forEach((a) => { a.visible = v; }); }

  setAngles(q) {
    for (let i = 0; i < this.DH.length; i++) {
      const j = this.DH[i];
      const M = dhMatrix(jointTheta(j, q[i] || 0), j.d || 0, j.a || 0, (j.alpha || 0) * D2R);
      this.frames[i + 1].matrix.set(
        M[0][0], M[0][1], M[0][2], M[0][3],
        M[1][0], M[1][1], M[1][2], M[1][3],
        M[2][0], M[2][1], M[2][2], M[2][3],
        0, 0, 0, 1
      );
      this.frames[i + 1].matrixWorldNeedsUpdate = true;
    }
  }
}