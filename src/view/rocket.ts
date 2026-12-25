import * as THREE from "three";
import { mergeGeometries } from "three/addons/utils/BufferGeometryUtils.js";
import { FIN_ANGLES, LEG_ANGLES, VEHICLE } from "../core/vehicle.ts";

const R = VEHICLE.diameter / 2;

/** Painted skin: white tanks darkened by soot toward the engines, seams, and a black interstage. */
const skinTexture = (): THREE.CanvasTexture => {
  const w = 1024, h = 2048;
  const c = document.createElement("canvas");
  c.width = w; c.height = h;
  const g = c.getContext("2d")!;
  const y = (z: number) => h - (z / VEHICLE.length) * h;
  g.fillStyle = "#e6e5e0";
  g.fillRect(0, 0, w, h);
  let s = 7;
  const rnd = () => (s = (s * 16807) % 2147483647) / 2147483647;
  // Soot thrown up the sides by the entry burn, in streaks
  const soot = g.createLinearGradient(0, y(31), 0, y(0));
  soot.addColorStop(0, "rgba(60,54,48,0)");
  soot.addColorStop(0.25, "rgba(60,54,48,.30)");
  soot.addColorStop(0.7, "rgba(44,40,36,.62)");
  soot.addColorStop(1, "rgba(28,26,24,.86)");
  g.fillStyle = soot;
  g.fillRect(0, y(31), w, h);
  for (let i = 0; i < 900; i++) {
    const x = rnd() * w, top = 8 + rnd() * 26, len = 3 + rnd() * 14, a = 0.015 + rnd() * 0.05;
    const gr = g.createLinearGradient(0, y(top), 0, y(top - len));
    const col = rnd() > 0.35 ? "36,32,28" : "235,230,220";
    gr.addColorStop(0, `rgba(${col},0)`); gr.addColorStop(0.5, `rgba(${col},${a})`); gr.addColorStop(1, `rgba(${col},0)`);
    g.fillStyle = gr;
    g.fillRect(x, y(top), 2 + rnd() * 16, y(top - len) - y(top));
  }
  // Clean bands where frost kept the soot off the oxygen tank
  g.fillStyle = "rgba(236,236,232,.35)";
  g.fillRect(0, y(29), w, y(26.5) - y(29));
  // Interstage
  g.fillStyle = "#1c1d1f";
  g.fillRect(0, 0, w, y(39.6));
  g.fillStyle = "rgba(255,255,255,.05)";
  for (let i = 0; i < 40; i++) g.fillRect((i / 40) * w, 0, 2, y(39.6));
  // Seams
  g.strokeStyle = "rgba(30,30,32,.28)";
  g.lineWidth = 2;
  for (const z of [3, 8.5, 14, 17.6, 18.5, 23, 27.5, 32, 36, 39.6]) { g.beginPath(); g.moveTo(0, y(z)); g.lineTo(w, y(z)); g.stroke(); }
  // Raceway, and the vehicle's number on both sides
  g.fillStyle = "rgba(70,70,74,.75)";
  g.fillRect(w * 0.12, y(38), 16, h);
  for (const x of [0.37, 0.87]) {
    g.save();
    g.translate(w * x, y(33.2));
    g.rotate(-Math.PI / 2);
    g.fillStyle = "#1d2b3a";
    g.font = "700 150px B612, sans-serif";
    g.textAlign = "center"; g.textBaseline = "middle";
    g.scale(1, 1.9 * ((w / (2 * Math.PI * R)) / (h / VEHICLE.length)));
    g.fillText("ES-1", 0, 0);
    g.restore();
  }
  const t = new THREE.CanvasTexture(c);
  t.colorSpace = THREE.SRGBColorSpace;
  t.anisotropy = 8;
  return t;
};

const cylZ = (r1: number, r0: number, h: number, seg: number, open = false) => {
  const g = new THREE.CylinderGeometry(r1, r0, h, seg, 1, open);
  g.rotateX(Math.PI / 2); // y-up cylinder onto z
  return g;
};

/** Put a unit cylinder between two points. */
const spanBetween = (m: THREE.Object3D, a: THREE.Vector3, b: THREE.Vector3) => {
  m.position.copy(a).add(b).multiplyScalar(0.5);
  const d = b.clone().sub(a);
  m.scale.set(1, 1, d.length());
  m.quaternion.setFromUnitVectors(new THREE.Vector3(0, 0, 1), d.normalize());
};

export interface RocketPose {
  legs: number;
  fins: readonly number[];
  gimbal: readonly (readonly [number, number])[];
  level: readonly number[];
}

/** The booster, with its origin at the engine plane and z toward the nose, so it matches body axes. */
export class Rocket {
  readonly group = new THREE.Group();
  /** engine bells that move; children of these follow the gimbal */
  readonly engines: THREE.Group[] = [];
  private fins: THREE.Group[] = [];
  private legs: { pivot: THREE.Group; strut: THREE.Mesh; piston: THREE.Mesh; foot: THREE.Vector3; root: THREE.Vector3 }[] = [];
  private bells: THREE.MeshStandardMaterial[] = [];

  constructor() {
    const skin = new THREE.MeshStandardMaterial({ map: skinTexture(), roughness: 0.55, metalness: 0.05 });
    const dark = new THREE.MeshStandardMaterial({ color: 0x1b1c1e, roughness: 0.7, metalness: 0.3 });
    const metal = new THREE.MeshStandardMaterial({ color: 0x8b8781, roughness: 0.42, metalness: 0.85 });
    const legMat = new THREE.MeshStandardMaterial({ color: 0x26272a, roughness: 0.6, metalness: 0.2 });

    const body = new THREE.Mesh(cylZ(R, R, VEHICLE.length, 64, true), skin);
    body.position.z = VEHICLE.length / 2;
    const top = new THREE.Mesh(cylZ(R * 0.985, R * 0.985, 0.2, 48), dark);
    top.position.z = VEHICLE.length - 0.9;
    const rim = new THREE.Mesh(new THREE.TorusGeometry(R, 0.05, 8, 64), dark);
    rim.position.z = VEHICLE.length;
    const base = new THREE.Mesh(cylZ(R * 0.99, R * 0.99, 0.35, 48), dark);
    base.position.z = 0.1;
    const skirt = new THREE.Mesh(cylZ(R + 0.06, R + 0.1, 1.7, 48, true), new THREE.MeshStandardMaterial({ color: 0x2a2a2b, roughness: 0.8, side: THREE.DoubleSide }));
    skirt.position.z = 0.5;
    this.group.add(body, top, rim, base, skirt);

    // Nine bells: the row of three that relight, and six that stay cold
    const profile = [[0.16, 0], [0.13, -0.18], [0.2, -0.4], [0.34, -0.8], [0.44, -1.2], [0.49, -1.6]].map(([r, z]) => new THREE.Vector2(r, z));
    const bellGeo = new THREE.LatheGeometry(profile, 28);
    bellGeo.rotateX(Math.PI / 2);
    const addBell = (x: number, y: number, live: boolean) => {
      const m = new THREE.MeshStandardMaterial({ color: 0x5d534b, roughness: 0.45, metalness: 0.8, side: THREE.DoubleSide, emissive: 0xff5a1f, emissiveIntensity: 0 });
      const g = new THREE.Group();
      g.position.set(x, y, 0);
      g.add(new THREE.Mesh(bellGeo, m));
      this.group.add(g);
      if (live) { this.engines.push(g); this.bells.push(m); }
    };
    addBell(0, 0, true);
    addBell(1.25, 0, true);
    addBell(-1.25, 0, true);
    for (let i = 0; i < 8; i++) if (i % 4) addBell(1.25 * Math.cos((i * Math.PI) / 4), 1.25 * Math.sin((i * Math.PI) / 4), false);

    // Grid fins: a frame crossed by slats, on a radial hinge
    const bars: THREE.BufferGeometry[] = [];
    const W = 1.35, H = 1.7, D = 0.22;
    const bar = (w: number, h: number, x: number, y: number, rot = 0) => {
      const b = new THREE.BoxGeometry(w, h, D);
      b.rotateZ(rot); b.translate(x, y, 0);
      bars.push(b);
    };
    bar(H, 0.05, H / 2, W / 2); bar(H, 0.05, H / 2, -W / 2); bar(0.05, W, 0, 0); bar(0.05, W, H, 0);
    for (let i = -4; i <= 6; i++) for (const s of [1, -1]) {
      // Diagonal slats, clipped to the frame
      const pts: [number, number][] = [];
      const f = (x: number) => s * (x - i * 0.28) - (s * W) / 2;
      for (const x of [0, H]) { const y = f(x); if (Math.abs(y) <= W / 2) pts.push([x, y]); }
      for (const y of [W / 2, -W / 2]) { const x = (y + (s * W) / 2) / s + i * 0.28; if (x > 0 && x < H) pts.push([x, y]); }
      if (pts.length >= 2) {
        const [a, b] = pts;
        bar(Math.hypot(b[0] - a[0], b[1] - a[1]), 0.022, (a[0] + b[0]) / 2, (a[1] + b[1]) / 2, Math.atan2(b[1] - a[1], b[0] - a[0]));
      }
    }
    const finGeo = mergeGeometries(bars)!;
    const finMat = new THREE.MeshStandardMaterial({ color: 0x77726c, roughness: 0.5, metalness: 0.75 });
    for (const a of FIN_ANGLES) {
      const holder = new THREE.Group();
      holder.position.set(R * Math.cos(a), R * Math.sin(a), VEHICLE.finStation);
      holder.rotation.z = a;
      const fin = new THREE.Group();
      const m = new THREE.Mesh(finGeo, finMat);
      m.position.x = 0.3;
      const stub = new THREE.Mesh(new THREE.CylinderGeometry(0.13, 0.16, 0.5, 12), dark);
      stub.rotation.z = Math.PI / 2;
      stub.position.x = 0.15;
      fin.add(m, stub);
      holder.add(fin);
      this.group.add(holder);
      this.fins.push(fin);
    }

    // Legs: a tapered beam on a low hinge, pushed out by a telescoping strut
    const L = Math.hypot(VEHICLE.footRadius - R, VEHICLE.footStation - 0.9);
    const beam = new THREE.CylinderGeometry(0.32, 0.62, L, 10, 1);
    beam.scale(1, 1, 0.42);
    beam.translate(0, L / 2, 0);
    beam.rotateX(Math.PI / 2); // along +z
    beam.rotateZ(Math.PI / 2);
    const footGeo = cylZ(0.42, 0.62, 0.22, 20);
    for (const a of LEG_ANGLES) {
      const holder = new THREE.Group();
      holder.rotation.z = a;
      const pivot = new THREE.Group();
      pivot.position.set(R + 0.12, 0, 0.9);
      const leg = new THREE.Mesh(beam, legMat);
      const pad = new THREE.Mesh(footGeo, dark);
      pad.position.z = L;
      pivot.add(leg, pad);
      const strut = new THREE.Mesh(cylZ(0.16, 0.16, 1, 12), metal);
      const piston = new THREE.Mesh(cylZ(0.1, 0.1, 1, 12), metal);
      holder.add(pivot, strut, piston);
      this.group.add(holder);
      this.legs.push({ pivot, strut, piston, foot: new THREE.Vector3(0, 0, L * 0.86), root: new THREE.Vector3(R, 0, 6.6) });
    }
    this.group.traverse((o) => { if (o instanceof THREE.Mesh) { o.castShadow = true; o.receiveShadow = true; } });
    this.pose({ legs: 0, fins: [0, 0, 0, 0], gimbal: [[0, 0], [0, 0], [0, 0]], level: [0, 0, 0] });
  }

  pose(p: RocketPose) {
    // Leg swings from flat against the tank to foot-down; ease so it slows into its lock
    const down = Math.atan2(VEHICLE.footRadius - R - 0.12, VEHICLE.footStation - 0.9); // angle from +z
    const e = 1 - (1 - p.legs) ** 2;
    for (const l of this.legs) {
      l.pivot.rotation.y = down * e;
      const foot = l.foot.clone().applyEuler(l.pivot.rotation).add(l.pivot.position);
      const mid = l.root.clone().lerp(foot, 0.5);
      l.strut.visible = l.piston.visible = p.legs > 0.02;
      spanBetween(l.strut, l.root, mid);
      spanBetween(l.piston, l.root, foot);
    }
    this.fins.forEach((f, i) => { f.rotation.x = p.fins[i]; });
    this.engines.forEach((g, i) => {
      g.rotation.set(-p.gimbal[i][1], p.gimbal[i][0], 0);
      this.bells[i].emissiveIntensity = 1.6 * p.level[i];
    });
  }
}

/** Landing pad: poured concrete with a painted target, plus things of known size around it. */
export const buildPad = (): THREE.Group => {
  const g = new THREE.Group();
  const c = document.createElement("canvas");
  c.width = c.height = 1024;
  const x = c.getContext("2d")!;
  const s = 1024 / 86;
  x.fillStyle = "#77756f"; x.fillRect(0, 0, 1024, 1024);
  let q = 11;
  const rnd = () => (q = (q * 16807) % 2147483647) / 2147483647;
  for (let i = 0; i < 9000; i++) { x.fillStyle = rnd() > 0.5 ? "rgba(255,255,255,.04)" : "rgba(0,0,0,.05)"; const r = 1 + rnd() * 9; x.fillRect(rnd() * 1024, rnd() * 1024, r, r); }
  x.strokeStyle = "rgba(40,40,40,.35)"; x.lineWidth = 1.5;
  for (let i = 0; i <= 86; i += 8.6) { x.beginPath(); x.moveTo(i * s, 0); x.lineTo(i * s, 1024); x.moveTo(0, i * s); x.lineTo(1024, i * s); x.stroke(); }
  const scorch = x.createRadialGradient(512, 512, 0, 512, 512, 24 * s);
  scorch.addColorStop(0, "rgba(22,20,18,.75)"); scorch.addColorStop(0.5, "rgba(30,27,24,.35)"); scorch.addColorStop(1, "rgba(30,27,24,0)");
  x.strokeStyle = "#dcd9cf"; x.lineWidth = 1.4 * s;
  x.beginPath(); x.arc(512, 512, 36 * s, 0, 7); x.stroke();
  x.lineWidth = 1.1 * s;
  x.beginPath(); x.arc(512, 512, 14 * s, 0, 7); x.stroke();
  x.fillStyle = "#dcd9cf";
  for (let i = 0; i < 4; i++) { x.save(); x.translate(512, 512); x.rotate((i * Math.PI) / 2); x.fillRect(-0.6 * s, 17 * s, 1.2 * s, 16 * s); x.restore(); }
  x.fillStyle = scorch; x.fillRect(0, 0, 1024, 1024);
  const t = new THREE.CanvasTexture(c);
  t.colorSpace = THREE.SRGBColorSpace; t.anisotropy = 8;
  const top = new THREE.MeshStandardMaterial({ map: t, roughness: 0.92 });
  const disc = new THREE.Mesh(new THREE.CircleGeometry(43, 96), top);
  const uv = disc.geometry.attributes.uv, pos = disc.geometry.attributes.position;
  for (let i = 0; i < uv.count; i++) uv.setXY(i, pos.getX(i) / 86 + 0.5, pos.getY(i) / 86 + 0.5);
  disc.position.z = 0.0;
  disc.receiveShadow = true;
  const edge = new THREE.Mesh(cylZ(43, 43.4, 0.4, 96, true), new THREE.MeshStandardMaterial({ color: 0x5f5d58, roughness: 1 }));
  edge.position.z = -0.2;
  g.add(disc, edge);

  const white = new THREE.MeshStandardMaterial({ color: 0xcfccc4, roughness: 0.7 });
  const grey = new THREE.MeshStandardMaterial({ color: 0x7d7b76, roughness: 0.8 });
  const steel = new THREE.MeshStandardMaterial({ color: 0x55585b, roughness: 0.6, metalness: 0.5 });
  const box = (w: number, d: number, h: number, px: number, py: number, m: THREE.Material) => {
    const b = new THREE.Mesh(new THREE.BoxGeometry(w, d, h), m);
    b.position.set(px, py, h / 2); b.castShadow = b.receiveShadow = true;
    g.add(b);
  };
  box(34, 16, 8, -230, 95, white); box(18, 12, 5, -195, 112, grey); box(12, 40, 6, -262, 60, grey);
  for (const [px, py] of [[-150, 130], [-138, 142], [-126, 154]]) {
    const tank = new THREE.Mesh(new THREE.SphereGeometry(5, 24, 16), white);
    tank.position.set(px, py, 7); tank.castShadow = true;
    const leg = new THREE.Mesh(cylZ(2, 3, 5, 12), steel); leg.position.set(px, py, 2.5);
    g.add(tank, leg);
  }
  // Four light masts, 30 m tall
  const lamp = new THREE.MeshBasicMaterial({ color: 0xfff1cf });
  for (let i = 0; i < 4; i++) {
    const a = (i * Math.PI) / 2 + Math.PI / 4;
    const mast = new THREE.Mesh(cylZ(0.25, 0.6, 30, 8), steel);
    mast.position.set(105 * Math.cos(a), 105 * Math.sin(a), 15); mast.castShadow = true;
    const head = new THREE.Mesh(new THREE.BoxGeometry(0.4, 4, 1.6), lamp);
    head.position.set(104.6 * Math.cos(a), 104.6 * Math.sin(a), 30); head.rotation.z = a;
    g.add(mast, head);
  }
  // Scrub, for a sense of speed near the ground
  const bush = new THREE.IcosahedronGeometry(1, 0);
  const inst = new THREE.InstancedMesh(bush, new THREE.MeshStandardMaterial({ color: 0x2f3a1c, roughness: 1, flatShading: true }), 2600);
  const m = new THREE.Matrix4(), col = new THREE.Color();
  for (let i = 0; i < 2600; i++) {
    const a = rnd() * 6.283, r = 185 + Math.pow(rnd(), 1.6) * 900, k = 0.8 + rnd() * 2.2;
    const px = r * Math.cos(a), py = r * Math.sin(a);
    const onRoad = px < -40 && Math.abs(py + 18 * Math.sin(px * 0.004)) < 9;
    m.makeScale(k * (0.9 + rnd() * 0.6), k, onRoad || px > 560 ? 0.001 : k * (0.5 + rnd() * 0.5));
    m.setPosition(px, py, 0.2);
    inst.setMatrixAt(i, m);
    inst.setColorAt(i, col.setHSL(0.2 + rnd() * 0.07, 0.3 + rnd() * 0.15, 0.13 + rnd() * 0.1));
  }
  g.add(inst);
  return g;
};

/** The drone ship: a barge 90 m by 52 m, with a painted deck, thrusters and containers. */
export const buildShip = (freeboard: number): THREE.Group => {
  const g = new THREE.Group();
  const c = document.createElement("canvas");
  c.width = 1536; c.height = 888;
  const x = c.getContext("2d")!;
  const s = 1536 / 90;
  x.fillStyle = "#4b4e50"; x.fillRect(0, 0, 1536, 888);
  let q = 5;
  const rnd = () => (q = (q * 16807) % 2147483647) / 2147483647;
  for (let i = 0; i < 7000; i++) { x.fillStyle = rnd() > 0.6 ? "rgba(255,255,255,.035)" : "rgba(0,0,0,.07)"; x.fillRect(rnd() * 1536, rnd() * 888, 2 + rnd() * 26, 1 + rnd() * 5); }
  x.strokeStyle = "rgba(0,0,0,.35)"; x.lineWidth = 2;
  for (let i = 0; i <= 90; i += 6) { x.beginPath(); x.moveTo(i * s, 0); x.lineTo(i * s, 888); x.stroke(); }
  const cx = 768, cy = 444;
  x.strokeStyle = "#d9d3bf"; x.lineWidth = 1.2 * s;
  x.beginPath(); x.arc(cx, cy, 22 * s, 0, 7); x.stroke();
  x.beginPath(); x.arc(cx, cy, 9 * s, 0, 7); x.stroke();
  x.beginPath(); x.moveTo(cx - 3 * s, cy); x.lineTo(cx + 3 * s, cy); x.moveTo(cx, cy - 3 * s); x.lineTo(cx, cy + 3 * s); x.stroke();
  x.setLineDash([3 * s, 2 * s]); x.strokeStyle = "#b5922d"; x.lineWidth = 0.8 * s; x.strokeRect(2 * s, 2 * s, 86 * s, 48 * s); x.setLineDash([]);
  const sc = x.createRadialGradient(cx, cy, 0, cx, cy, 20 * s);
  sc.addColorStop(0, "rgba(15,14,13,.7)"); sc.addColorStop(1, "rgba(15,14,13,0)");
  x.fillStyle = sc; x.fillRect(0, 0, 1536, 888);
  const t = new THREE.CanvasTexture(c);
  t.colorSpace = THREE.SRGBColorSpace; t.anisotropy = 8;
  const hull = new THREE.MeshStandardMaterial({ color: 0x23282c, roughness: 0.8 });
  const deckMat = new THREE.MeshStandardMaterial({ map: t, roughness: 0.85, metalness: 0.1 });
  const deck = new THREE.Mesh(new THREE.BoxGeometry(90, 52, 2), [hull, hull, hull, hull, deckMat, hull]);
  deck.position.z = -1; deck.receiveShadow = true;
  const barge = new THREE.Mesh(new THREE.BoxGeometry(88, 31, freeboard + 5), hull);
  barge.position.z = -2 - (freeboard + 5) / 2 + 1;
  g.add(deck, barge);
  const m = [0x7c3b2b, 0x2f4f63, 0x8c8a82].map((k) => new THREE.MeshStandardMaterial({ color: k, roughness: 0.75 }));
  const box = (w: number, d: number, h: number, px: number, py: number, mat: THREE.Material) => {
    const b = new THREE.Mesh(new THREE.BoxGeometry(w, d, h), mat);
    b.position.set(px, py, h / 2); b.castShadow = b.receiveShadow = true;
    g.add(b);
  };
  // Kept to the ends, clear of the landing circle
  box(2.5, 6.1, 2.6, 42.5, 14, m[0]); box(2.5, 6.1, 2.6, 42.5, -14, m[1]); box(2.5, 6.1, 2.6, -42.5, 14, m[2]); box(2.5, 12.2, 2.6, -42.5, -10, m[1]);
  for (const [px, py] of [[43, 24], [43, -24], [-43, 24], [-43, -24]]) box(1.6, 1.6, 4.5, px, py, m[2]);
  return g;
};
