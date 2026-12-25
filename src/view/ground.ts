import * as THREE from "three";
import { skyLookup, type Sky } from "./sky.ts";

const noiseGlsl = /* glsl */ `
float h2(vec2 p){ vec3 q=fract(vec3(p.xyx)*.1031); q+=dot(q,q.yzx+33.33); return fract((q.x+q.y)*q.z); }
float vn(vec2 p){ vec2 i=floor(p), f=fract(p); f=f*f*(3.-2.*f); return mix(mix(h2(i),h2(i+vec2(1,0)),f.x),mix(h2(i+vec2(0,1)),h2(i+vec2(1,1)),f.x),f.y); }
float fbm(vec2 p){ float a=.5,s=0.; for(int i=0;i<5;i++){ s+=a*vn(p); p=mat2(1.6,1.2,-1.2,1.6)*p+17.; a*=.5; } return s; }
float fbm3(vec2 p){ float a=.5,s=0.; for(int i=0;i<3;i++){ s+=a*vn(p); p=mat2(1.6,1.2,-1.2,1.6)*p+17.; a*=.5; } return s/.875; }`;

/** A curved patch of Earth centred under the camera: rings that widen out past the horizon. */
const ringGeometry = (rings: number, spokes: number): THREE.BufferGeometry => {
  const pos: number[] = [0, 0, 0], idx: number[] = [];
  for (let r = 0; r < rings; r++) {
    const d = 4 * (Math.pow(1.4e6 / 4, r / (rings - 1)));
    for (let s = 0; s < spokes; s++) { const a = (2 * Math.PI * s) / spokes; pos.push(d * Math.cos(a), d * Math.sin(a), 0); }
  }
  for (let s = 0; s < spokes; s++) idx.push(0, 1 + s, 1 + ((s + 1) % spokes));
  for (let r = 0; r < rings - 1; r++) for (let s = 0; s < spokes; s++) {
    const a = 1 + r * spokes + s, b = 1 + r * spokes + ((s + 1) % spokes);
    idx.push(a, a + spokes, b, b, a + spokes, b + spokes);
  }
  const g = new THREE.BufferGeometry();
  g.setAttribute("position", new THREE.Float32BufferAttribute(pos, 3));
  g.setIndex(idx);
  return g;
};

export class Ground {
  readonly mesh: THREE.Mesh<THREE.BufferGeometry, THREE.ShaderMaterial>;
  readonly clouds: THREE.Mesh<THREE.BufferGeometry, THREE.ShaderMaterial>;
  private u;

  constructor(sky: Sky) {
    this.u = {
      ...sky.uniforms, centre: { value: new THREE.Vector2() }, eye: { value: new THREE.Vector3() }, origin: { value: new THREE.Vector3() },
      time: { value: 0 }, ship: { value: 0 }, sunCol: { value: sky.sunColor }, seaZ: { value: 0 },
      flame: { value: new THREE.Vector4() }, // xyz position relative to origin, w brightness
    };
    const vert = (z: string) => /* glsl */ `
      uniform vec2 centre; uniform vec3 origin; uniform float seaZ; varying vec3 vW; varying vec3 vRel;
      #include <common>
      #include <logdepthbuf_pars_vertex>
      void main(){ vec2 w=centre+position.xy; float r2=dot(w,w); float R=6371000.;
        float z=${z}-r2/(R+sqrt(max(R*R-r2,0.)));
        vW=vec3(w,z); vRel=vW-origin; gl_Position=projectionMatrix*viewMatrix*vec4(vRel,1.);
        #include <logdepthbuf_vertex>
      }`;
    const head = /* glsl */ `
      precision highp float; varying vec3 vW; varying vec3 vRel;
      uniform vec3 eye, origin, sunCol; uniform float time, ship, seaZ; uniform vec4 flame;
      #include <logdepthbuf_pars_fragment>
      ${skyLookup} ${noiseGlsl}
      // The sky map already holds the light scattered in along any ray down to the ground
      vec3 haze(vec3 c, vec3 d, float dist, float zc){
        float dz=max(zc,1.)/7500.; float path=dist*(dz>.02?(1.-exp(-dz))/dz:1.);
        vec3 T=exp(-path*(vec3(5.8e-6,13.5e-6,33.1e-6)+7e-6));
        vec3 far=skyColor(d); vec3 flat_=skyColor(normalize(vec3(d.xy,.012)));
        return c*T+mix(flat_*(1.-T),far,smoothstep(0.,.25,dz))*.72;
      }`;
    this.mesh = new THREE.Mesh(ringGeometry(150, 128), new THREE.ShaderMaterial({
      uniforms: this.u, vertexShader: vert("seaZ"),
      fragmentShader: /* glsl */ `${head}
      float coast(vec2 p){ return p.x-(720.+260.*sin(p.y*.00041+1.3)+90.*sin(p.y*.0017)+4000.*(fbm3(p*.00004+3.)-.5)*smoothstep(3000.,30000.,abs(p.y))); }
      vec3 landCol(vec2 p, float px){
        float big=fbm(p*.00022), mid=px<140.?fbm(p*.004):.5, fine=px<6.?fbm3(p*.09):.5; mid=mix(mid,.5,smoothstep(40.,140.,px));
        vec3 scrub=mix(vec3(.17,.205,.095),vec3(.27,.265,.15),smoothstep(.3,.7,mid)); scrub=mix(scrub,vec3(.095,.145,.075),smoothstep(.42,.60,big)*.8);
        scrub*=.74+.52*fine; scrub=mix(scrub,vec3(.42,.37,.26),smoothstep(.62,.75,mid)*.5);
        // Fields and lots, in blocks a few hundred metres across
        vec2 cell=floor(p/vec2(420.,310.)); float lot=h2(cell); scrub*=mix(1.,.8+.45*lot,smoothstep(5000.,9000.,length(p))*.9);
        float lag=smoothstep(.415,.385,fbm(p*.00013+9.)); lag*=smoothstep(1100.,2600.,length(p));
        vec3 c=mix(scrub,vec3(.05,.095,.11),lag);
        // Mown apron round the pad, and the access road
        float r=length(p); c=mix(vec3(.20,.225,.11)*(.75+.5*fine),c,smoothstep(150.,190.,r+20.*(mid-.5)));
        float road=smoothstep(6.,4.5,abs(p.y+18.*sin(p.x*.004)))*step(p.x,-40.)*step(-6000.,p.x); c=mix(c,vec3(.16,.155,.15),road*.9);
        float road2=smoothstep(5.,4.,abs(p.x+900.+30.*sin(p.y*.003)))*step(abs(p.y),9000.); c=mix(c,vec3(.17,.165,.155),road2*.8);
        return c;
      }
      void main(){
        #include <logdepthbuf_fragment>
        vec3 toEye=eye-vRel; float dist=length(toEye); vec3 v=toEye/dist; vec2 p=vW.xy; vec2 pp=p; float px=dist*.0012/max(v.z,.03);
        float sea=1.; if(ship<.5) sea=smoothstep(-6.,3.,coast(p));
        vec3 col=vec3(0.);
        vec3 amb=skyColor(vec3(0.,0.,1.))*1.6+skyColor(normalize(vec3(-sun.y,sun.x,.35)))*.5;
        if(sea<1.){ vec3 a=landCol(p,px); float b=coast(p); a=mix(a,vec3(.62,.55,.42),smoothstep(-60.,-30.,b));
          col=a*(sunCol*max(sun.z,0.)*3.4+amb); }
        if(sea>0.){
          // Swell and chop, faded out as they shrink below a pixel
          vec2 g=vec2(0.); float f=1.;
          for(int i=0;i<5;i++){ float k=.045*pow(2.05,float(i)); float fade=smoothstep(2.4,.5,px*k); if(fade<=0.) break; float a=1.1*float(i)+.5; vec2 dir=vec2(cos(a*1.7),sin(a*1.7));
            vec2 q=p*k+dir*time*(.35+.25*float(i)); float e=.22; g+=fade*.115*vec2(vn(q+vec2(e,0.))-vn(q-vec2(e,0.)),vn(q+vec2(0.,e))-vn(q-vec2(0.,e)))/(2.*e); }
          vec3 n=normalize(vec3(-g*1.7,1.)); float fr=.02+.98*pow(1.-max(dot(n,v),0.),5.);
          vec3 r=reflect(-v,n); r.z=abs(r.z)+.02; vec3 refl=skyColor(normalize(r));
          vec3 deep=vec3(.006,.030,.042)*(amb*2.+sunCol*max(sun.z,0.)*2.2);
          float shallow=ship<.5?exp(-max(coast(p),0.)/260.):0.; deep=mix(deep,vec3(.05,.16,.15)*(amb+sunCol*max(sun.z,.0)*2.),shallow*.7);
          vec3 w=mix(deep,refl,fr);
          float rough=mix(260.,24.,clamp(px*.02,0.,1.)); vec3 hv=normalize(v+sun); w+=sunCol*pow(max(dot(n,hv),0.),rough)*(rough*.035)*fr*22.*smoothstep(-.02,.05,sun.z);
          float foam=smoothstep(.62,.80,vn(p*.33+time*.12)*(.4+.9*vn(p*.05-time*.03)))*smoothstep(1.2,.2,px)*.6*vn(p*1.3+time*.4); w=mix(w,vec3(.55)*(amb+sunCol*max(sun.z,0.)*2.),foam*.55);
          if(ship<.5){ float s=coast(p); float surf=smoothstep(26.,0.,abs(s-10.-8.*sin(time*.35+p.y*.02)))*smoothstep(.35,.6,vn(p*.08+time*.2)); w=mix(w,vec3(.8)*(amb+sunCol*max(sun.z,.0)*2.),surf*.7); }
          col=mix(col,w,sea);
        }
        // Firelight
        vec3 fl=flame.xyz-vRel; float fd=dot(fl,fl); col+=flame.w*vec3(1.,.52,.2)*(sea>.5?.10:.22)*max(fl.z,0.)/sqrt(fd)*2600./(fd+300.);
        col=haze(col,-v,dist,origin.z+eye.z);
        gl_FragColor=vec4(col,1.);
        #include <tonemapping_fragment>
        #include <colorspace_fragment>
      }`,
    }));
    this.mesh.frustumCulled = false;
    this.clouds = new THREE.Mesh(ringGeometry(90, 96), new THREE.ShaderMaterial({
      uniforms: this.u, vertexShader: vert("2300."), transparent: true, depthWrite: false, side: THREE.DoubleSide,
      fragmentShader: /* glsl */ `${head}
      void main(){
        #include <logdepthbuf_fragment>
        vec3 toEye=eye-vRel; float dist=length(toEye); vec3 v=toEye/dist; vec2 p=vW.xy+time*vec2(7.,3.);
        float big=fbm3(p*.00009+5.); float d=fbm(p*.00052+vec2(big*1.5))+.35*(big-.5); float a=smoothstep(.50,.74,d);
        if(a<.004) discard;
        float lit=fbm(p*.00052+vec2(big*1.5)+sun.xy*.12); float sh=clamp(.55+1.9*(d-lit),.25,1.25);
        vec3 amb=skyColor(vec3(0.,0.,1.))*1.5+skyColor(normalize(vec3(sun.xy,.25)))*.35;
        float under=step(v.z,0.); vec3 c=amb*.75+sunCol*(1.9*sh)*mix(1.,.42,under)*smoothstep(-.05,.12,sun.z);
        c+=sunCol*pow(max(dot(-v,sun),0.),6.)*under*.8;
        c=haze(c,-v,dist,origin.z+eye.z);
        a*=smoothstep(150.,900.,dist)*exp(-dist/160000.)*.94;
        gl_FragColor=vec4(c,a);
        #include <tonemapping_fragment>
        #include <colorspace_fragment>
      }`,
    }));
    this.clouds.frustumCulled = false;
    this.clouds.renderOrder = 3;
  }

  update(o: { origin: THREE.Vector3; eye: THREE.Vector3; time: number; ship: boolean; freeboard: number; flame: THREE.Vector4 }) {
    this.u.origin.value.copy(o.origin);
    this.u.eye.value.copy(o.eye);
    this.u.centre.value.set(o.origin.x + o.eye.x, o.origin.y + o.eye.y);
    this.u.time.value = o.time;
    this.u.ship.value = o.ship ? 1 : 0;
    this.u.seaZ.value = o.ship ? -o.freeboard : -0.05;
    this.u.flame.value.copy(o.flame);
  }
}
