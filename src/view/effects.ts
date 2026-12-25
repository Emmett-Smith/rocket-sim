import * as THREE from "three";

/** Exhaust drawn by marching rays through a box behind each engine, so it holds up from any angle. */
export class Plume {
  readonly mesh: THREE.Mesh<THREE.BoxGeometry, THREE.ShaderMaterial>;
  constructor(seed: number) {
    this.mesh = new THREE.Mesh(new THREE.BoxGeometry(2, 2, 1), new THREE.ShaderMaterial({
      uniforms: {
        level: { value: 0 }, len: { value: 30 }, rad: { value: 4 }, grow: { value: 1 }, press: { value: 1 }, blunt: { value: 0 }, time: { value: 0 },
        seed: { value: seed }, floorZ: { value: -1e6 }, eyeL: { value: new THREE.Vector3() },
      },
      transparent: true, depthWrite: false, blending: THREE.AdditiveBlending, side: THREE.BackSide,
      vertexShader: /* glsl */ `varying vec3 vP; varying vec3 vWorld; uniform float len, rad;
        #include <common>
        #include <logdepthbuf_pars_vertex>
        void main(){ vP=vec3(position.xy*rad,(position.z-.5)*len); vec4 w=modelMatrix*vec4(vP,1.); vWorld=w.xyz; gl_Position=projectionMatrix*viewMatrix*w;
          #include <logdepthbuf_vertex>
        }`,
      fragmentShader: /* glsl */ `precision highp float; varying vec3 vP; varying vec3 vWorld;
        uniform float level,len,rad,grow,press,blunt,time,seed,floorZ; uniform vec3 eyeL;
        #include <logdepthbuf_pars_fragment>
        float h3(vec3 p){ p=fract(p*.1031); p+=dot(p,p.zyx+31.32); return fract((p.x+p.y)*p.z); }
        float n3(vec3 p){ vec3 i=floor(p),f=fract(p); f=f*f*(3.-2.*f);
          return mix(mix(mix(h3(i),h3(i+vec3(1,0,0)),f.x),mix(h3(i+vec3(0,1,0)),h3(i+vec3(1,1,0)),f.x),f.y),
                     mix(mix(h3(i+vec3(0,0,1)),h3(i+vec3(1,0,1)),f.x),mix(h3(i+vec3(0,1,1)),h3(i+vec3(1,1,1)),f.x),f.y),f.z); }
        void main(){
          #include <logdepthbuf_fragment>
          vec3 d=normalize(vP-eyeL); vec3 inv=1./d; vec3 lo=vec3(-rad,-rad,-len), hi=vec3(rad,rad,0.);
          vec3 a=(lo-eyeL)*inv, b=(hi-eyeL)*inv; vec3 mn=min(a,b), mx=max(a,b);
          float t0=max(max(mn.x,mn.y),max(mn.z,0.)), t1=min(mx.x,min(mx.y,mx.z)); if(t1<=t0) discard;
          const int N=30; float dt=(t1-t0)/float(N); float j=h3(vec3(gl_FragCoord.xy,time*60.)); vec3 sum=vec3(0.);
          float wz0=cameraPosition.z; float wslope=(vWorld.z-cameraPosition.z)/max(length(vP-eyeL),1e-4);
          for(int i=0;i<N;i++){
            float t=t0+dt*(float(i)+j); if(wz0+wslope*t<floorZ) continue;
            vec3 p=eyeL+d*t; float z=-p.z; float s=z/len; float r=length(p.xy);
            float flick=n3(vec3(p.xy*.9,z*.55-time*42.+seed*9.)); float big=n3(vec3(p.xy*.35,z*.16-time*16.+seed*5.));
            float R=.46*(1.+grow*pow(s,.75)*(1.+blunt*2.*s))*(0.8+.5*big); float q=r/R;
            float edge=exp(-q*q*1.7)*(1.-smoothstep(.45,1.,s+.28*(flick-.5)+.15*(big-.5)));
            float core=exp(-pow(r/(.30+.02*z),2.)*1.8)*exp(-z/(9.*level+1.));
            float dia=press*pow(.5+.5*cos(6.2831*z/(1.55+.6*level)),5.)*exp(-z/9.)*exp(-pow(r/.26,2.));
            float dens=mix(2.2,.55,s)/(1.+grow*grow*s*.30);
            vec3 hot=vec3(1.,.80,.52), warm=vec3(1.,.42,.12), cool=vec3(.75,.26,.10);
            vec3 c=mix(warm,cool,smoothstep(.2,1.,s))*edge*dens*(.55+.9*flick)+hot*(core*3.2+dia*6.);
            sum+=c*dt;
          }
          sum*=level*.30; gl_FragColor=vec4(sum,1.);
          #include <tonemapping_fragment>
          #include <colorspace_fragment>
        }`,
    }));
    this.mesh.frustumCulled = false;
    this.mesh.renderOrder = 6;
    this.mesh.position.z = -1.5;
  }
  update(level: number, pressure: number, qbar: number, time: number, floorZ: number, camera: THREE.Camera) {
    this.mesh.visible = level > 0.02;
    if (!this.mesh.visible) return;
    const u = this.mesh.material.uniforms;
    // Thin air lets the jet balloon; a headwind blunts it and pushes it back
    const thin = Math.min(1, Math.max(0, -Math.log10(Math.max(pressure, 1e-4)) / 3));
    const head = 1 / (1 + qbar / 28_000);
    const len = (13 + 20 * level) * (0.42 + 0.58 * head) * (1 + 1.1 * thin);
    u.level.value = level * (1 - 0.45 * thin);
    u.len.value = len;
    u.grow.value = 1.7 + 11 * thin + 3 * (1 - head);
    u.blunt.value = 1 - head;
    u.rad.value = Math.min(16, 0.46 * (1 + u.grow.value * (1 + 2 * (1 - head))) * 2.1);
    u.press.value = Math.max(0, 1 - thin * 2.2);
    u.time.value = time;
    u.floorZ.value = floorZ;
    u.eyeL.value.copy(camera.position);
    this.mesh.updateWorldMatrix(true, false);
    this.mesh.worldToLocal(u.eyeL.value);
  }
}

const MAX = 700;
interface P { x: number; y: number; z: number; vx: number; vy: number; vz: number; age: number; life: number; s0: number; s1: number; r: number; g: number; b: number; a: number; hot: number; drag: number }

/** Soft round puffs: dust, spray, smoke, cold-gas jets and, on a bad day, fire. World coordinates. */
export class Particles {
  readonly points: THREE.Points<THREE.BufferGeometry, THREE.ShaderMaterial>;
  private list: P[] = [];
  private pos = new Float32Array(MAX * 3);
  private col = new Float32Array(MAX * 4);
  private size = new Float32Array(MAX);
  constructor() {
    const g = new THREE.BufferGeometry();
    g.setAttribute("position", new THREE.BufferAttribute(this.pos, 3));
    g.setAttribute("tint", new THREE.BufferAttribute(this.col, 4));
    g.setAttribute("size", new THREE.BufferAttribute(this.size, 1));
    this.points = new THREE.Points(g, new THREE.ShaderMaterial({
      uniforms: { scale: { value: 800 } }, transparent: true, depthWrite: false,
      vertexShader: /* glsl */ `attribute vec4 tint; attribute float size; varying vec4 vC; varying float vSeed; uniform float scale;
        #include <common>
        #include <logdepthbuf_pars_vertex>
        void main(){ vC=tint; vSeed=fract(float(gl_VertexID)*.6180); vec4 m=viewMatrix*vec4(position,1.); gl_PointSize=min(size*scale/max(-m.z,.5),900.); gl_Position=projectionMatrix*m;
          #include <logdepthbuf_vertex>
        }`,
      fragmentShader: /* glsl */ `precision highp float; varying vec4 vC; varying float vSeed;
        #include <logdepthbuf_pars_fragment>
        float h(vec2 p){ return fract(sin(dot(p,vec2(41.3,289.1))+vSeed*77.)*43758.5); }
        float n(vec2 p){ vec2 i=floor(p),f=fract(p); f=f*f*(3.-2.*f); return mix(mix(h(i),h(i+vec2(1,0)),f.x),mix(h(i+vec2(0,1)),h(i+vec2(1,1)),f.x),f.y); }
        void main(){
          #include <logdepthbuf_fragment>
          vec2 u=gl_PointCoord*2.-1.; float r=length(u); float k=n(u*2.2+vSeed*9.)*.6+n(u*5.)*.4; float a=smoothstep(1.,.15,r+.55*(k-.5)); if(a<.01) discard;
          gl_FragColor=vec4(vC.rgb*(.78+.44*k)*(1.-.18*u.y*-1.),vC.a*a);
          #include <tonemapping_fragment>
          #include <colorspace_fragment>
        }`,
    }));
    this.points.frustumCulled = false;
    this.points.renderOrder = 5;
  }
  clear() { this.list.length = 0; }
  add(p: P) { if (this.list.length >= MAX) this.list.shift(); this.list.push(p); }

  /** Exhaust hitting a surface: a ring of puffs racing outward. */
  blast(at: THREE.Vector3, strength: number, wet: boolean, light: THREE.Color, n: number, reach: number) {
    for (let i = 0; i < n; i++) {
      const a = Math.random() * 6.283, v = (16 + 34 * Math.random()) * strength;
      const k = wet ? 0.85 : 0.42 + 0.2 * Math.random();
      const c = wet ? [0.86, 0.9, 0.94] : [1.0, 0.88, 0.72];
      this.add({
        x: at.x + Math.cos(a) * reach, y: at.y + Math.sin(a) * reach, z: at.z + 0.5 + Math.random(), vx: Math.cos(a) * v, vy: Math.sin(a) * v, vz: 1.5 + Math.random() * 5 * strength,
        age: 0, life: 2.2 + Math.random() * 2.6, s0: 2.5, s1: 13 + 12 * Math.random(), r: light.r * k * c[0], g: light.g * k * c[1], b: light.b * k * c[2], a: 0.34 * strength + 0.1, hot: 0, drag: 1.3,
      });
    }
  }
  smoke(at: THREE.Vector3, light: THREE.Color, wind: readonly number[]) {
    const k = 0.32;
    this.add({ x: at.x, y: at.y, z: at.z, vx: wind[0] + Math.random() * 4 - 2, vy: wind[1] + Math.random() * 4 - 2, vz: 2, age: 0, life: 5 + Math.random() * 3, s0: 5, s1: 26, r: light.r * k, g: light.g * k, b: light.b * k, a: 0.085, hot: 0, drag: 0.2 });
  }
  jet(at: THREE.Vector3, dir: THREE.Vector3, base: readonly number[], light: THREE.Color) {
    for (let i = 0; i < 2; i++) {
      const v = 38 + Math.random() * 20;
      this.add({ x: at.x, y: at.y, z: at.z, vx: base[0] + dir.x * v + Math.random() * 5, vy: base[1] + dir.y * v + Math.random() * 5, vz: base[2] + dir.z * v, age: Math.random() * 0.05, life: 0.35, s0: 0.5, s1: 5, r: light.r, g: light.g, b: light.b, a: 0.3, hot: 0, drag: 2 });
    }
  }
  explode(at: THREE.Vector3, along: THREE.Vector3, light: THREE.Color) {
    for (let i = 0; i < 240; i++) {
      const s = Math.random() * 40, fire = i < 150;
      const a = Math.random() * 6.283, e = Math.random() * 1.4, v = fire ? 6 + Math.random() * 26 : 4 + Math.random() * 14;
      const k = fire ? 2.6 : 0.10;
      this.add({
        x: at.x + along.x * s, y: at.y + along.y * s, z: Math.max(at.z + along.z * s, 1), vx: Math.cos(a) * Math.cos(e) * v, vy: Math.sin(a) * Math.cos(e) * v, vz: Math.sin(e) * v + 5,
        age: fire ? 0 : -0.4 - Math.random(), life: fire ? 0.9 + Math.random() * 1.6 : 6 + Math.random() * 6, s0: 5, s1: fire ? 20 + Math.random() * 16 : 38 + Math.random() * 24,
        r: fire ? k : light.r * k, g: fire ? k * 0.42 : light.g * k, b: fire ? k * 0.1 : light.b * k, a: fire ? 0.6 : 0.4, hot: fire ? 1 : 0, drag: 0.9,
      });
    }
  }
  update(dt: number, origin: THREE.Vector3, scale: number, floor: number) {
    this.points.material.uniforms.scale.value = scale;
    this.list = this.list.filter((p) => (p.age += dt) < p.life);
    let n = 0;
    for (const p of this.list) {
      if (p.age < 0) continue;
      const k = Math.exp(-p.drag * dt);
      p.vx *= k; p.vy *= k; p.vz = p.vz * k + (p.hot ? 7 * dt : 0.6 * dt);
      p.x += p.vx * dt; p.y += p.vy * dt; p.z = Math.max(floor + 0.3, p.z + p.vz * dt);
      const f = p.age / p.life;
      this.pos[3 * n] = p.x - origin.x; this.pos[3 * n + 1] = p.y - origin.y; this.pos[3 * n + 2] = p.z - origin.z;
      const cool = p.hot ? Math.pow(1 - f, 1.6) : 1;
      this.col[4 * n] = p.r * cool + (p.hot ? 0.03 : 0); this.col[4 * n + 1] = p.g * cool * cool + (p.hot ? 0.028 : 0); this.col[4 * n + 2] = p.b * cool * cool + (p.hot ? 0.026 : 0);
      this.col[4 * n + 3] = p.a * Math.min(1, f * 8) * (1 - f) ** 1.2;
      this.size[n] = (p.s0 + (p.s1 - p.s0) * Math.sqrt(f)) * 1.15;
      n++;
    }
    const g = this.points.geometry;
    g.setDrawRange(0, n);
    for (const k of ["position", "tint", "size"]) (g.attributes[k] as THREE.BufferAttribute).needsUpdate = true;
  }
}

/** A round glow that always faces the camera; stands in for bloom without a post-processing pass. */
export const glowSprite = (): THREE.Sprite => {
  const c = document.createElement("canvas");
  c.width = c.height = 128;
  const g = c.getContext("2d")!;
  const r = g.createRadialGradient(64, 64, 0, 64, 64, 64);
  r.addColorStop(0, "rgba(255,226,170,1)"); r.addColorStop(0.12, "rgba(255,190,110,.55)"); r.addColorStop(0.4, "rgba(255,130,50,.13)"); r.addColorStop(1, "rgba(255,110,40,0)");
  g.fillStyle = r; g.fillRect(0, 0, 128, 128);
  const s = new THREE.Sprite(new THREE.SpriteMaterial({ map: new THREE.CanvasTexture(c), blending: THREE.AdditiveBlending, depthWrite: false, transparent: true }));
  s.renderOrder = 7;
  return s;
};
