import * as THREE from "three";
import type { Frame } from "../core/flight.ts";
import type { SiteKind } from "../core/environment.ts";
import { VEHICLE } from "../core/vehicle.ts";
import { massProps } from "../core/vehicle.ts";
import { standardAtmosphere, altitudeOf, P_SL } from "../core/environment.ts";
import { Sky } from "./sky.ts";
import { Ground } from "./ground.ts";
import { buildPad, buildShip, Rocket } from "./rocket.ts";
import { glowSprite, Particles, Plume } from "./effects.ts";

export type CameraMode = "director" | "chase" | "tracker" | "onboard" | "orbit";
export type Light = "dusk" | "day" | "night";
const LIGHTS: Record<Light, { el: number; az: number; exposure: number }> = {
  dusk: { el: 7, az: 205, exposure: 1.05 },
  day: { el: 48, az: 230, exposure: 0.62 },
  night: { el: -7.5, az: 200, exposure: 1.7 },
};

const v = (a: readonly number[]) => new THREE.Vector3(a[0], a[1], a[2]);

/** Everything on screen that isn't text. World positions are kept in doubles and drawn relative to the booster. */
export class View {
  readonly renderer: THREE.WebGLRenderer;
  readonly camera = new THREE.PerspectiveCamera(42, 1, 0.3, 3e6);
  mode: CameraMode = "director";
  /** what the director has chosen, for the label */
  shot: Exclude<CameraMode, "director"> = "chase";
  showGuidance = true;
  site: SiteKind = "pad";
  private scene = new THREE.Scene();
  private sky = new Sky();
  private ground: Ground;
  private rocket = new Rocket();
  private plumes: Plume[] = [];
  private glows: THREE.Sprite[] = [];
  private particles = new Particles();
  private sunLight = new THREE.DirectionalLight(0xffffff, 3);
  private skyLight = new THREE.HemisphereLight(0xffffff, 0x554433, 1);
  private fire = new THREE.PointLight(0xff9a4a, 0, 400, 1.6);
  private pad = buildPad();
  private ship = buildShip(4.5);
  private origin = new THREE.Vector3();
  private eye = new THREE.Vector3(60, -40, 20);
  private light: Light = "dusk";
  // overlays
  private planLine: Ribbon;
  private predLine: Ribbon;
  private trail: Ribbon;
  private target: THREE.Mesh;
  private ellipsoid: THREE.LineSegments;
  private fixes: THREE.Points;
  private fixList: { p: THREE.Vector3; t: number }[] = [];
  private thrustArrow = arrow(0xffb545);
  private aeroArrow = arrow(0x7fc4ff);
  private overlay = new THREE.Group();
  // orbit control
  private yaw = -0.9;
  private pitch = 0.12;
  private zoom = 1;
  private lastFix: readonly number[] | null = null;
  private time = 0;
  private gone = false;
  private smokeClock = 0;
  private cutAt = 0;

  constructor(canvas: HTMLCanvasElement) {
    this.renderer = new THREE.WebGLRenderer({ canvas, antialias: true, logarithmicDepthBuffer: true, powerPreference: "high-performance" });
    this.renderer.toneMapping = THREE.ACESFilmicToneMapping;
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFShadowMap;
    this.camera.up.set(0, 0, 1);
    this.ground = new Ground(this.sky);
    this.scene.add(this.sky.mesh, this.ground.mesh, this.ground.clouds, this.rocket.group, this.particles.points, this.sunLight, this.sunLight.target, this.skyLight, this.fire, this.pad, this.ship, this.overlay);
    for (let i = 0; i < 3; i++) {
      const p = new Plume(i + 1);
      const g = glowSprite();
      g.position.z = -2.2;
      this.rocket.engines[i].add(p.mesh, g);
      this.plumes.push(p);
      this.glows.push(g);
    }
    const s = this.sunLight.shadow;
    s.mapSize.set(1024, 1024);
    s.camera.left = s.camera.bottom = -62; s.camera.right = s.camera.top = 62; s.camera.near = 10; s.camera.far = 900;
    s.bias = -0.0006; s.normalBias = 0.05;
    this.sunLight.castShadow = true;

    this.planLine = new Ribbon(80, 0xffb545, 1);
    this.predLine = new Ribbon(400, 0xffffff, 0.42);
    this.trail = new Ribbon(2400, 0xffffff, 0.6, true);
    this.target = new THREE.Mesh(new THREE.RingGeometry(0.72, 1, 48), new THREE.MeshBasicMaterial({ color: 0xffffff, transparent: true, opacity: 0.85, side: THREE.DoubleSide, depthTest: false }));
    const sphere = new THREE.WireframeGeometry(new THREE.SphereGeometry(1, 14, 8));
    this.ellipsoid = new THREE.LineSegments(sphere, new THREE.LineBasicMaterial({ color: 0x7fc4ff, transparent: true, opacity: 0.55 }));
    const fg = new THREE.BufferGeometry();
    fg.setAttribute("position", new THREE.BufferAttribute(new Float32Array(60 * 3), 3));
    this.fixes = new THREE.Points(fg, new THREE.PointsMaterial({ color: 0xff8f7a, size: 5, sizeAttenuation: false, transparent: true, opacity: 0.9 }));
    for (const o of [this.fixes, this.ellipsoid, this.target]) o.frustumCulled = false;
    this.overlay.add(this.planLine.line, this.predLine.line, this.trail.line, this.target, this.ellipsoid, this.fixes, this.thrustArrow, this.aeroArrow);

    this.setLight("dusk");
    this.bindDrag(canvas);
  }

  setLight(l: Light) {
    this.light = l;
    const c = LIGHTS[l];
    this.sky.setSun(c.el, c.az);
    this.renderer.toneMappingExposure = c.exposure;
  }
  resize(w: number, h: number) {
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 1.5));
    this.renderer.setSize(w, h, false);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
  }
  reset(site: SiteKind) {
    this.site = site;
    this.pad.visible = site === "pad";
    this.ship.visible = site === "ship";
    this.particles.clear();
    this.fixList = [];
    this.gone = false;
    this.rocket.group.visible = true;
    this.planLine.set([]);
    this.predLine.set([]);
  }
  setPlan(pts: readonly (readonly number[])[]) { this.planLine.set(pts); }
  setPrediction(pts: readonly (readonly number[])[], end: readonly number[]) {
    this.predLine.set(pts);
    this.target.userData.p = [...end];
  }
  setTrail(pts: readonly (readonly number[])[]) { this.trail.set(pts); }
  explode(f: Frame) {
    if (this.gone) return;
    this.gone = true;
    this.rocket.group.visible = false;
    const cg = massProps(f.prop).cg;
    const up = new THREE.Vector3(0, 0, 1).applyQuaternion(quat(f.q));
    this.particles.explode(v(f.pos).addScaledVector(up, -cg), up, this.ambientTint());
  }
  private ambientTint(): THREE.Color {
    const d = this.sky.day;
    return this.sky.sunColor.clone().multiplyScalar(1.6).add(new THREE.Color(0.32 * d + 0.03, 0.36 * d + 0.035, 0.44 * d + 0.05));
  }

  private bindDrag(el: HTMLElement) {
    let last: { x: number; y: number } | null = null;
    el.addEventListener("pointerdown", (e) => { last = { x: e.clientX, y: e.clientY }; el.setPointerCapture(e.pointerId); });
    el.addEventListener("pointerup", () => { last = null; });
    el.addEventListener("pointermove", (e) => {
      if (!last) return;
      this.yaw -= (e.clientX - last.x) * 0.006;
      this.pitch = THREE.MathUtils.clamp(this.pitch + (e.clientY - last.y) * 0.005, -1.45, 1.5);
      last = { x: e.clientX, y: e.clientY };
    });
    el.addEventListener("wheel", (e) => { e.preventDefault(); this.zoom = THREE.MathUtils.clamp(this.zoom * Math.exp(e.deltaY * 0.0012), 0.25, 30); }, { passive: false });
  }

  /** The director cuts between shots by flight phase and height; a cut holds for a few seconds. */
  private pickShot(f: Frame): Exclude<CameraMode, "director"> {
    if (this.mode !== "director") return this.mode;
    if (f.alt < 320 && f.phase !== "glide") return "tracker";
    if (f.phase === "landing burn") return f.alt > 2200 ? "chase" : "onboard";
    if (f.phase === "glide" && f.alt < 24_000 && f.alt > 12_500) return "onboard";
    return "chase";
  }

  render(f: Frame, dt: number, moving: boolean) {
    this.time += dt;
    const simDt = moving ? dt : 0;
    const cg = massProps(f.prop).cg;
    const q = quat(f.q);
    const up = new THREE.Vector3(0, 0, 1).applyQuaternion(q);
    const base = v(f.pos).addScaledVector(up, -cg); // engine plane, world
    const mid = base.clone().addScaledVector(up, VEHICLE.length * 0.5);

    /* camera, in world coordinates */
    const want = this.pickShot(f);
    if (want !== this.shot && (this.mode !== "director" || this.time - this.cutAt > 2.5)) { this.shot = want; this.cutAt = this.time; }
    let eye: THREE.Vector3, look: THREE.Vector3, fov = 42;
    const minZ = this.site === "ship" ? -2 : 1.8;
    if (this.shot === "onboard") {
      // On the interstage, looking down past the grid fins at whatever's below
      const side = new THREE.Vector3(1, 0, 0).applyQuaternion(q);
      eye = base.clone().addScaledVector(up, 44.5).addScaledVector(side, 4.4 * Math.min(this.zoom, 3));
      look = base.clone().addScaledVector(up, 6).addScaledVector(side, 3.2);
      fov = 74;
    } else if (this.shot === "tracker") {
      const spot = this.site === "ship" ? new THREE.Vector3(150, -120, 10) : new THREE.Vector3(34, -178, 3.2);
      eye = spot;
      const near = THREE.MathUtils.clamp(1 - f.alt / 300, 0, 1);
      look = mid.clone().lerp(new THREE.Vector3(mid.x, mid.y, Math.max(mid.z * 0.8, 20)), near * 0.35);
      const d = eye.distanceTo(mid);
      fov = THREE.MathUtils.clamp((2 * Math.atan((78 * this.zoom * (1 + 0.5 * near)) / (2 * d)) * 180) / Math.PI, 1.2, 60);
    } else {
      const orbit = this.shot === "orbit";
      const sweep = orbit || this.mode === "chase" ? 0 : this.time * 0.02;
      const r = (orbit ? 90 : 84) * this.zoom;
      const p = this.pitch + (f.phase === "coast" || f.phase === "entry burn" ? 0.05 : 0.1);
      eye = mid.clone().add(new THREE.Vector3(Math.cos(this.yaw + sweep) * Math.cos(p) * r, Math.sin(this.yaw + sweep) * Math.cos(p) * r, Math.sin(p) * r));
      look = mid;
    }
    eye.z = Math.max(eye.z, minZ);
    this.eye.copy(eye);
    this.origin.copy(mid);
    const o = this.origin;
    this.camera.position.copy(eye).sub(o);
    this.camera.up.copy(this.shot === "onboard" ? new THREE.Vector3(1, 0, 0).applyQuaternion(q) : new THREE.Vector3(0, 0, 1));
    this.camera.lookAt(look.clone().sub(o));
    if (Math.abs(this.camera.fov - fov) > 0.01) { this.camera.fov = fov; this.camera.updateProjectionMatrix(); }
    this.camera.updateMatrixWorld();

    /* booster */
    this.rocket.group.position.copy(base).sub(o);
    this.rocket.group.quaternion.copy(q);
    this.rocket.pose({ legs: f.legs, fins: f.fins, gimbal: f.gimbal, level: f.level });
    const alt = altitudeOf(f.pos);
    const press = standardAtmosphere(alt).p / P_SL;
    const surf = f.deck.pos[2];
    const total = f.level[0] + f.level[1] + f.level[2];
    const lit = total > 0.03 && !this.gone;
    const flick = 0.9 + 0.1 * Math.sin(this.time * 61) * Math.sin(this.time * 37);
    this.plumes.forEach((p, i) => {
      p.update(this.gone ? 0 : f.level[i], press, f.qbar, this.time, surf - o.z + 0.1, this.camera);
      const g = this.glows[i];
      g.visible = lit && f.level[i] > 0.03;
      g.scale.setScalar((9 + 9 * f.level[i]) * flick);
      g.material.opacity = (0.35 + 0.45 * f.level[i]) * (this.light === "day" ? 0.5 : 1);
    });
    this.fire.position.copy(base).addScaledVector(up, -7).sub(o);
    this.fire.intensity = lit ? 5200 * total * flick : 0;

    /* light */
    const s = this.sky.sun;
    this.sunLight.position.copy(s).multiplyScalar(400);
    this.sunLight.color.copy(this.sky.sunColor);
    this.sunLight.intensity = 3.6;
    if (this.sky.day < 0.2) {
      // A high moon stands in for the sun
      this.sunLight.position.set(-160, -260, 260);
      this.sunLight.color.setRGB(0.62, 0.72, 1);
      this.sunLight.intensity = 0.55;
    }
    this.sunLight.castShadow = f.alt < 260;
    // Follow the shadow along the ground so it meets the booster at touchdown
    if (this.sunLight.castShadow) {
      const down = Math.max(0, f.alt);
      const t = this.sunLight.target;
      t.position.set(0, 0, -Math.min(down, 30));
      this.sunLight.position.add(t.position);
      t.updateMatrixWorld();
    } else this.sunLight.target.position.set(0, 0, 0);
    const amb = this.ambientTint();
    this.skyLight.color.setRGB(0.42 * this.sky.day + 0.07, 0.5 * this.sky.day + 0.09, 0.66 * this.sky.day + 0.14);
    this.skyLight.groundColor.setRGB(0.26 * this.sky.day + 0.02, 0.21 * this.sky.day + 0.02, 0.16 * this.sky.day + 0.02);
    this.skyLight.intensity = 1.9;

    /* surroundings */
    this.pad.position.set(-o.x, -o.y, -o.z);
    this.pad.visible = this.site === "pad" && alt < 26_000;
    if (this.site === "ship") {
      const d = f.deck;
      this.ship.position.set(d.pos[0] - o.x, d.pos[1] - o.y, d.pos[2] - o.z);
      this.ship.rotation.set(d.roll, d.pitch, 0);
      this.ship.visible = alt < 40_000;
    }
    const flame = new THREE.Vector4(this.fire.position.x, this.fire.position.y, this.fire.position.z, lit ? total * flick * 0.9 : 0);
    this.ground.update({ origin: o, eye: this.camera.position, time: this.time, ship: this.site === "ship", freeboard: 4.5, flame });
    this.ground.clouds.visible = alt < 60_000;

    /* particles */
    const h = base.z - surf;
    if (simDt && lit && h < 75) {
      const near = 1 - h / 75;
      const over = f.pos;
      const wet = this.site === "ship" && (Math.abs(over[0] - f.deck.pos[0]) > 46 || Math.abs(over[1] - f.deck.pos[1]) > 27);
      const n = Math.min(14, Math.round((2 + 11 * near) * total * Math.min(1, dt * 60)));
      this.particles.blast(new THREE.Vector3(over[0], over[1], surf), 0.35 + 0.65 * near, wet || this.site === "ship", amb.clone().add(new THREE.Color(0.55, 0.3, 0.13).multiplyScalar(near * total)), n, 3 + 5 * near);
    }
    if (simDt && lit && alt < 14_000) {
      this.smokeClock += simDt * 16 * Math.min(1, total);
      while (this.smokeClock > 1) { this.smokeClock--; this.particles.smoke(base.clone().addScaledVector(up, VEHICLE.length + 4 + Math.random() * 10), amb, f.wind); }
    }
    if (simDt && !this.gone && (Math.abs(f.rcs[0]) || Math.abs(f.rcs[1]))) {
      const dir = new THREE.Vector3(-f.rcs[0], -f.rcs[1], 0).applyQuaternion(q);
      this.particles.jet(base.clone().addScaledVector(up, VEHICLE.rcsStation).addScaledVector(dir.clone().normalize(), 1.9), dir.normalize(), f.vel, amb);
    }
    const px = this.renderer.domElement.height / (2 * Math.tan((this.camera.fov * Math.PI) / 360));
    this.particles.update(simDt, o, px, surf);

    this.overlays(f, o, base, up, cg);
    this.sky.update(this.renderer, altitudeOf([0, 0, eye.z]));
    this.renderer.render(this.scene, this.camera);
  }

  private overlays(f: Frame, o: THREE.Vector3, base: THREE.Vector3, up: THREE.Vector3, cg: number) {
    this.overlay.visible = this.showGuidance && !this.gone;
    if (f.gps && f.gps !== this.lastFix) { this.lastFix = f.gps; this.fixList.push({ p: v(f.gps), t: f.t }); if (this.fixList.length > 60) this.fixList.shift(); }
    if (!this.overlay.visible) return;
    this.planLine.update(o); this.predLine.update(o); this.trail.update(o);
    const landing = f.phase === "landing burn" || f.phase === "shutdown";
    this.planLine.line.visible = landing;
    this.predLine.line.visible = !landing;
    this.trail.line.visible = this.shot !== "onboard";
    const tp = this.target.userData.p as number[] | undefined;
    this.target.visible = !!tp && !landing;
    if (tp) {
      const p = new THREE.Vector3(tp[0], tp[1], f.deck.pos[2] + 1).sub(o);
      this.target.position.copy(p);
      this.target.scale.setScalar(Math.max(14, p.distanceTo(this.camera.position) * 0.012));
    }
    // Three-sigma position uncertainty, drawn to scale round the navigation unit
    const nav = new THREE.Vector3(f.ePos[0], f.ePos[1], f.ePos[2]).addScaledVector(up, VEHICLE.imuStation - cg).sub(o);
    this.ellipsoid.position.copy(nav);
    this.ellipsoid.scale.set(3 * f.sPos[0], 3 * f.sPos[1], 3 * f.sPos[2]);
    this.ellipsoid.visible = this.shot !== "onboard";
    const a = this.fixes.geometry.attributes.position as THREE.BufferAttribute;
    // Fixes ride with the booster's frame, so the scatter reads as error rather than as motion
    const now = this.fixList.filter((x) => f.t - x.t < 6 && f.t >= x.t);
    now.forEach((x, i) => {
      const age = f.t - x.t;
      const p = x.p.clone().addScaledVector(v(f.vel), age).sub(o);
      a.setXYZ(i, p.x, p.y, p.z);
    });
    this.fixes.geometry.setDrawRange(0, f.gps && this.shot !== "onboard" ? Math.min(1, now.length) : 0);
    if (now.length) { const n = now.length - 1; a.setXYZ(0, a.getX(n), a.getY(n), a.getZ(n)); }
    a.needsUpdate = true;
    const side = this.shot !== "onboard";
    setArrow(this.thrustArrow, base.clone().addScaledVector(up, -1).sub(o), up, side && f.thrust > 1e4 ? (f.thrust / 845_000) * 26 : 0);
    const aer = f.qbar * VEHICLE.area; // drag scale, along the airflow
    const air = new THREE.Vector3(f.wind[0] - f.vel[0], f.wind[1] - f.vel[1], f.wind[2] - f.vel[2]).normalize();
    setArrow(this.aeroArrow, base.clone().addScaledVector(up, 24).sub(o), air, side && aer > 2e4 ? Math.min(40, (aer / 845_000) * 26) : 0);
  }
}

const quat = (q: readonly number[]) => new THREE.Quaternion(q[1], q[2], q[3], q[0]);

function arrow(color: number): THREE.Group {
  const g = new THREE.Group();
  const m = new THREE.MeshBasicMaterial({ color, transparent: true, opacity: 0.9, depthTest: false });
  const shaft = new THREE.Mesh(new THREE.CylinderGeometry(0.16, 0.16, 1, 8).translate(0, 0.5, 0).rotateX(Math.PI / 2), m);
  const head = new THREE.Mesh(new THREE.ConeGeometry(0.62, 2, 12).translate(0, 1, 0).rotateX(Math.PI / 2), m);
  shaft.renderOrder = head.renderOrder = 9;
  g.add(shaft, head);
  g.frustumCulled = false;
  return g;
}
function setArrow(g: THREE.Group, at: THREE.Vector3, dir: THREE.Vector3, len: number) {
  g.visible = len > 0.5;
  if (!g.visible) return;
  // Offset to one side so it isn't buried in the airframe
  g.position.copy(at).add(new THREE.Vector3(3.6, -3.6, 0));
  g.quaternion.setFromUnitVectors(new THREE.Vector3(0, 0, 1), dir);
  g.children[0].scale.set(1, 1, Math.max(len - 2, 0.1));
  g.children[1].position.z = Math.max(len - 2, 0.1);
}

/** A polyline kept in world doubles and re-based each frame, so it doesn't shimmer far from the pad. */
class Ribbon {
  readonly line: THREE.Line<THREE.BufferGeometry, THREE.LineBasicMaterial>;
  private pts: readonly (readonly number[])[] = [];
  private max: number;
  private at = new THREE.Vector3(NaN, 0, 0);
  constructor(max: number, color: number, opacity: number, fade = false) {
    this.max = max;
    const g = new THREE.BufferGeometry();
    g.setAttribute("position", new THREE.BufferAttribute(new Float32Array(max * 3), 3));
    if (fade) {
      const c = new Float32Array(max * 4);
      g.setAttribute("color", new THREE.BufferAttribute(c, 4));
    }
    this.line = new THREE.Line(g, new THREE.LineBasicMaterial({ color, transparent: true, opacity, vertexColors: fade, depthWrite: false }));
    this.line.frustumCulled = false;
    this.line.renderOrder = 4;
  }
  set(pts: readonly (readonly number[])[]) {
    this.pts = pts.length > this.max ? pts.slice(-this.max) : pts;
    this.at.x = NaN;
  }
  update(o: THREE.Vector3) {
    if (this.at.equals(o)) return;
    this.at.copy(o);
    const a = this.line.geometry.attributes.position as THREE.BufferAttribute;
    const c = this.line.geometry.attributes.color as THREE.BufferAttribute | undefined;
    const n = this.pts.length;
    this.pts.forEach((p, i) => { a.setXYZ(i, p[0] - o.x, p[1] - o.y, p[2] - o.z); c?.setXYZW(i, 1, 1, 1, (i / n) ** 1.5); });
    this.line.geometry.setDrawRange(0, n);
    a.needsUpdate = true;
    if (c) c.needsUpdate = true;
  }
}
