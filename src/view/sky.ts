import * as THREE from "three";

/**
 * Sky from single-scattering through a spherical atmosphere, drawn into a small panorama whenever
 * the height or sun changes, then used by the dome, the sea and the distance haze.
 */
const SKY_W = 192, SKY_H = 96;

const scatterGlsl = /* glsl */ `
precision highp float;
varying vec2 vUv;
uniform vec3 sun; uniform float alt;
const float Re=6371e3, Ra=6471e3, PI=3.14159265;
const vec3 bR=vec3(5.8e-6,13.5e-6,33.1e-6); const float bM=12e-6;
vec2 rsi(vec3 o, vec3 d, float r){ float b=dot(o,d); float c=dot(o,o)-r*r; float h=b*b-c; if(h<0.) return vec2(1e9,-1e9); h=sqrt(h); return vec2(-b-h,-b+h); }
vec3 scatter(vec3 d){
  vec3 o=vec3(0.,0.,Re+max(alt,2.));
  vec2 a=rsi(o,d,Ra); vec2 g=rsi(o,d,Re);
  float t0=max(a.x,0.), t1=a.y; bool ground=g.x>0.&&g.x<g.y; if(ground) t1=min(t1,g.x);
  if(t1<t0) return vec3(0.);
  const int N=18; const int M=6;
  float dt=(t1-t0)/float(N); vec3 R=vec3(0.); vec3 Mi=vec3(0.); float oR=0., oM=0.;
  float mu=dot(d,sun); float pR=3./(16.*PI)*(1.+mu*mu);
  float gg=0.76; float pM=3./(8.*PI)*((1.-gg*gg)*(1.+mu*mu))/((2.+gg*gg)*pow(1.+gg*gg-2.*gg*mu,1.5));
  for(int i=0;i<N;i++){
    vec3 p=o+d*(t0+dt*(float(i)+.5)); float h=length(p)-Re;
    float hR=exp(-h/8000.)*dt, hM=exp(-h/1200.)*dt; oR+=hR; oM+=hM;
    float ds=rsi(p,sun,Ra).y/float(M); float sR=0., sM=0.;
    for(int j=0;j<M;j++){ vec3 q=p+sun*ds*(float(j)+.5); float k=max(length(q)-Re,0.); sR+=exp(-k/8000.)*ds; sM+=exp(-k/1200.)*ds; }
    vec3 T=exp(-(bR*(oR+sR)+bM*1.1*(oM+sM)));
    R+=hR*T; Mi+=hM*T;
  }
  return 22.*(R*bR*pR+Mi*bM*pM);
}
void main(){
  // Rows are packed toward the horizon, where the colour changes fastest
  float v=vUv.y*2.-1.; float el=sign(v)*v*v*PI/2.; float az=(vUv.x-.5)*2.*PI;
  vec3 d=vec3(cos(el)*cos(az),cos(el)*sin(az),sin(el));
  // Moonlit air, so night isn't a black hole
  float n=smoothstep(.05,-.10,sun.z)*exp(-alt/12000.); vec3 moon=mix(vec3(.050,.066,.105),vec3(.014,.021,.044),smoothstep(-.02,.55,abs(d.z)))*(d.z<0.?.35:1.);
  gl_FragColor=vec4(scatter(d)+n*moon,1.);
}`;

export const skyLookup = /* glsl */ `
uniform sampler2D skyMap; uniform vec3 sun;
vec3 skyColor(vec3 d){
  float el=asin(clamp(d.z,-1.,1.)); float v=sign(el)*sqrt(abs(el)/1.5707963)*.5+.5;
  return texture2D(skyMap, vec2(atan(d.y,d.x)/6.2831853+.5, v)).rgb;
}`;

export class Sky {
  readonly target: THREE.WebGLRenderTarget;
  readonly sun = new THREE.Vector3();
  readonly mesh: THREE.Mesh;
  readonly uniforms: { skyMap: { value: THREE.Texture }; sun: { value: THREE.Vector3 }; stars: { value: number }; alt: { value: number } };
  private quad: THREE.Mesh<THREE.PlaneGeometry, THREE.ShaderMaterial>;
  private quadScene = new THREE.Scene();
  private quadCam = new THREE.OrthographicCamera(-1, 1, 1, -1, 0, 1);
  private lastAlt = -1e9;
  private dirty = true;
  /** colour of direct sunlight on the ground, and brightness 0..1 of daylight */
  readonly sunColor = new THREE.Color();
  day = 1;

  constructor() {
    this.target = new THREE.WebGLRenderTarget(SKY_W, SKY_H, { type: THREE.HalfFloatType, minFilter: THREE.LinearFilter, magFilter: THREE.LinearFilter, wrapS: THREE.RepeatWrapping, depthBuffer: false });
    this.quad = new THREE.Mesh(new THREE.PlaneGeometry(2, 2), new THREE.ShaderMaterial({
      uniforms: { sun: { value: this.sun }, alt: { value: 0 } }, fragmentShader: scatterGlsl,
      vertexShader: "varying vec2 vUv; void main(){ vUv=uv; gl_Position=vec4(position.xy,0.,1.); }", depthTest: false, depthWrite: false,
    }));
    this.quad.frustumCulled = false;
    this.quadScene.add(this.quad);
    this.uniforms = { skyMap: { value: this.target.texture }, sun: { value: this.sun }, stars: { value: 0 }, alt: { value: 0 } };
    this.mesh = new THREE.Mesh(new THREE.SphereGeometry(1, 48, 32), new THREE.ShaderMaterial({
      uniforms: this.uniforms, side: THREE.BackSide, depthWrite: false, depthTest: false,
      vertexShader: `varying vec3 vDir; void main(){ vDir=position; vec4 p=projectionMatrix*mat4(mat3(modelViewMatrix))*vec4(position*1000.,1.); gl_Position=p.xyww; }`,
      fragmentShader: `precision highp float; varying vec3 vDir; uniform float stars, alt; ${skyLookup}
        float hash(vec3 p){ p=fract(p*.3183099+.1); p*=17.; return fract(p.x*p.y*p.z*(p.x+p.y+p.z)); }
        void main(){ vec3 d=normalize(vDir); vec3 c=skyColor(d); float m=dot(d,sun);
          float disc=smoothstep(.99994,.99998,m); vec3 tint=skyColor(sun); tint/=max(max(tint.r,tint.g),max(tint.b,1e-3));
          tint=mix(vec3(1.,.97,.92),tint,clamp(exp(-alt/9000.),0.,1.)); c+=disc*tint*30.*step(0.,sun.z+.02); c+=tint*(pow(max(m,0.),2500.)*.7+pow(max(m,0.),180.)*.10);
          if(stars>0.){ vec3 q=floor(d*190.); float h=hash(q); vec3 f=fract(d*190.)-.5; float s=step(.9965,h)*smoothstep(.22,.0,length(f)); c+=stars*s*fract(h*911.)*1.1*smoothstep(-.02,.1,d.z); }
          gl_FragColor=vec4(c,1.);
          #include <tonemapping_fragment>
          #include <colorspace_fragment>
        }`,
    }));
    this.mesh.frustumCulled = false;
    this.mesh.renderOrder = -10;
  }

  setSun(elevationDeg: number, azimuthDeg: number) {
    const e = (elevationDeg * Math.PI) / 180, a = (azimuthDeg * Math.PI) / 180;
    this.sun.set(Math.cos(e) * Math.cos(a), Math.cos(e) * Math.sin(a), Math.sin(e));
    const s = Math.max(Math.sin(e), -0.1);
    const air = 1 / (Math.max(s, 0) + 0.06);
    const up = THREE.MathUtils.smoothstep(elevationDeg, -4, 3);
    this.sunColor.setRGB(Math.exp(-0.05 * air), Math.exp(-0.12 * air), Math.exp(-0.28 * air)).multiplyScalar(up);
    this.day = THREE.MathUtils.smoothstep(elevationDeg, -8, 8);
    this.dirty = true;
  }

  update(renderer: THREE.WebGLRenderer, alt: number) {
    const k = Math.max(alt, 0);
    if (!this.dirty && Math.abs(k - this.lastAlt) < 40 + 0.02 * k) return;
    this.dirty = false;
    this.lastAlt = k;
    this.quad.material.uniforms.alt.value = k;
    this.uniforms.alt.value = k;
    const thin = Math.exp(-k / 9000);
    this.uniforms.stars.value = Math.max(0, 1 - this.day * (0.25 + 0.75 * Math.min(1, thin * 8)) * 1.0);
    const prev = renderer.getRenderTarget();
    const tm = renderer.toneMapping;
    renderer.toneMapping = THREE.NoToneMapping;
    renderer.setRenderTarget(this.target);
    renderer.render(this.quadScene, this.quadCam);
    renderer.setRenderTarget(prev);
    renderer.toneMapping = tm;
  }
}
