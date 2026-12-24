import {bellL,bellF} from './parts.js';
// 物理核心：Rapier 3D 負責剛體、碰撞、關節；繩索（滑輪組）與齒輪嚙合由這裡的約束求解器處理。
import {GEAR_M} from './parts.js';
import {unsupported,box3,legs,lowest,corners} from './support.js';
import {extra} from './extra.js';
export const DT=1/120;
const D2R=Math.PI/180,TAU=Math.PI*2;
export const V={add:(a,b)=>[a[0]+b[0],a[1]+b[1],a[2]+b[2]],sub:(a,b)=>[a[0]-b[0],a[1]-b[1],a[2]-b[2]],mul:(a,s)=>[a[0]*s,a[1]*s,a[2]*s],dot:(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2],
 cross:(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]],len:a=>Math.hypot(a[0],a[1],a[2]),norm:a=>{const l=Math.hypot(a[0],a[1],a[2])||1;return[a[0]/l,a[1]/l,a[2]/l]}};
export const Q={
 mul:(a,b)=>[a[3]*b[0]+a[0]*b[3]+a[1]*b[2]-a[2]*b[1],a[3]*b[1]-a[0]*b[2]+a[1]*b[3]+a[2]*b[0],a[3]*b[2]+a[0]*b[1]-a[1]*b[0]+a[2]*b[3],a[3]*b[3]-a[0]*b[0]-a[1]*b[1]-a[2]*b[2]],
 inv:q=>[-q[0],-q[1],-q[2],q[3]],
 ax:(a,t)=>{const s=Math.sin(t/2);return[a[0]*s,a[1]*s,a[2]*s,Math.cos(t/2)]},
 rot:(q,v)=>{const u=[q[0],q[1],q[2]],t=V.mul(V.cross(u,v),2);return V.add(V.add(v,V.mul(t,q[3])),V.cross(u,t))}};
const I=[0,0,0,1],X=[1,0,0],Y=[0,1,0],Z=[0,0,1];
export const rotQ=r=>Q.mul(Q.mul(Q.ax(Y,r[1]*D2R),Q.ax(X,r[0]*D2R)),Q.ax(Z,r[2]*D2R));
const v3=a=>({x:a[0],y:a[1],z:a[2]}),q4=a=>({x:a[0],y:a[1],z:a[2],w:a[3]}),av=o=>[o.x,o.y,o.z],aq=o=>[o.x,o.y,o.z,o.w];
const zcyl=Q.ax(X,Math.PI/2); // 圓柱軸 Y→Z

const G={BALL:1,PROP:2,MECH:4,STATIC:8,FRAME:16,FLOOR:32,GEAR:64,SENS:128,LEG:256};
const F={BALL:0x1ff,PROP:0x1ff,STATIC:G.BALL|G.PROP|G.MECH,FRAME:G.BALL|G.PROP,FLOOR:G.BALL|G.PROP|G.MECH,GEAR:G.BALL|G.PROP|G.SENS,SENS:G.BALL|G.PROP|G.MECH|G.GEAR};
const grp=(m,f)=>((m<<16)|f)>>>0;

export const SOLID={stands:true};
export const WELD=new Set(['ramp','curve','funnel','board','cup','pad','post','gantry','beam','pulley','goal','btn','base','joint','mag','emag','reed','batt','psu','sw','cont','lamp','buzz','laser','mirror','lsen','fan','bell']);
export const MOVING=new Set(['coil','motor','lever','tray','gear','wheel','rack','cam','foll','gate']);

// ---------- 形狀 ----------
export function rampBoxes(p){const t=.12,b=[[[0,-t/2,0],[p.L/2,t/2,p.w/2]]],rh=p.rh??.24,rt=.06;
 if(p.rail==1||p.rail==2)b.push([[0,rh/2,p.w/2+rt/2],[p.L/2,rh/2+t/2,rt/2]]);
 if(p.rail==1||p.rail==3)b.push([[0,rh/2,-p.w/2-rt/2],[p.L/2,rh/2+t/2,rt/2]]);return b}
export function trayBoxes(w,d,h,open,t=.07){const b=[[[0,-t/2,0],[w/2,t/2,d/2]]];
 if(open!=1)b.push([[-w/2+t/2,h/2,0],[t/2,h/2,d/2]]);if(open!=2)b.push([[w/2-t/2,h/2,0],[t/2,h/2,d/2]]);
 if(open!=3)b.push([[0,h/2,d/2-t/2],[w/2,h/2,t/2]]);if(open!=4)b.push([[0,h/2,-d/2+t/2],[w/2,h/2,t/2]]);return b}
export function curveMesh(p){const n=Math.max(6,Math.ceil(p.ang/7.5)),v=[],ix=[],t=.12,w=p.w/2,rh=p.rh??.32,rt=.06,s=p.dir?-1:1;
 const prof=[[-w-rt,-t],[-w-rt,rh],[-w,rh],[-w,0],[w,0],[w,rh],[w+rt,rh],[w+rt,-t]],k=prof.length;
 for(let i=0;i<=n;i++){const a=s*p.ang*D2R*i/n,y0=-p.drop*i/n;for(const[r,y]of prof)v.push(Math.cos(a)*(p.R+r),y0+y,-Math.sin(a)*(p.R+r))}
 const tri=(a,b,c)=>s>0?ix.push(a,b,c):ix.push(a,c,b);
 for(let i=0;i<n;i++)for(let j=0;j<k;j++){const a=i*k+j,b=i*k+(j+1)%k,c=a+k,d=b+k;tri(a,b,c);tri(b,d,c)}
 for(const[o,f]of[[0,0],[n*k,1]]){const c=[[0,1,2],[0,2,3],[0,3,4],[0,4,7],[4,5,6],[4,6,7]];for(const[a,b,e]of c)f?tri(o+a,o+b,o+e):tri(o+a,o+e,o+b)}
 return{v:new Float32Array(v),ix:new Uint32Array(ix)}}
export function funnelMesh(p){const n=28,v=[],ix=[],t=.08,prof=[[p.R,p.h/2],[p.r,-p.h/2],[p.r+t,-p.h/2-t*.6],[p.R+t,p.h/2]];
 for(let i=0;i<n;i++){const a=i/n*TAU;for(const[r,y]of prof)v.push(Math.cos(a)*r,y,-Math.sin(a)*r)}
 for(let i=0;i<n;i++)for(let j=0;j<4;j++){const a=i*4+j,b=i*4+(j+1)%4,c=((i+1)%n)*4+j,d=((i+1)%n)*4+(j+1)%4;ix.push(a,b,c,b,d,c)}
 return{v:new Float32Array(v),ix:new Uint32Array(ix)}}
export function camR(p,a){ // a: 0..2π，凸輪本身座標
 a=((a%TAU)+TAU)%TAU;const{R,lift:h}=p;
 if(p.sh==0){const e=h/2,r=R+h/2;return e*Math.cos(a)+Math.sqrt(r*r-(e*Math.sin(a))**2)}
 if(p.sh==2)return R+h*Math.min(1,a/(TAU*.94))*(a>TAU*.94?(TAU-a)/(TAU*.06):1);
 const bump=x=>{x=Math.abs(((x+Math.PI)%TAU+TAU)%TAU-Math.PI);return x<1.45?.5+.5*Math.cos(x/1.45*Math.PI):0};
 return R+h*(p.sh==3?Math.max(bump(a),bump(a-Math.PI)):bump(a))}
export const leverEnds=p=>[-p.L*(.5+p.piv/2),p.L*(.5-p.piv/2)];
export function dominoSpots(p){const o=[];let x=0,z=0,a=0,s=1;const tot=p.n>1?p.cv*D2R/(p.n-1):0;
 for(let i=0;i<p.n;i++){const g=p.gap*s;o.push({x,z,a,s});const am=a+tot/2;x+=Math.cos(am)*g;z-=Math.sin(am)*g;a+=tot;s*=1+(p.grow||0)/100}return o}
export const gearR=p=>p.N*GEAR_M;
export function beltAt(L,r,s){const per=2*L+TAU*r;s=((s%per)+per)%per;const h=L/2;
 if(s<L)return[-h+s,r,0];s-=L;if(s<Math.PI*r){const a=s/r;return[h+Math.sin(a)*r,Math.cos(a)*r,-a]}s-=Math.PI*r;
 if(s<L)return[h-s,-r,-Math.PI];s-=L;const a=s/r;return[-h-Math.sin(a)*r,-Math.cos(a)*r,-Math.PI-a]}
export const BELT_R=.16;

// ---------- 繩索幾何：在繩子所在的鉛直面上求滑輪公切線 ----------
export function ropeAnchor(part){ // 回傳零件座標中的掛點與滑輪半徑
 if(part.t==='pulley')return{o:[0,0,0],r:part.p.r};
 if(part.t==='tray')return{o:[0,part.p.H,0],r:part.p.wheel?part.p.r:0};
 return null}
export function ropeSolve(w,signs){ // w:[{c:[x,y,z],r}]
 const n=w.length;let best=0,h=[1,0,0];
 for(const a of w)for(const b of w){const d=V.sub(b.c,a.c),l=Math.hypot(d[0],d[2]);if(l>best+1e-4){best=l;h=[d[0]/l,0,d[2]/l]}}
 if(h[0]<-1e-6||(Math.abs(h[0])<1e-6&&h[2]<0))h=V.mul(h,-1);
 const k=[-h[2],0,h[0]],P=w.map(q=>[V.dot(q.c,h),q.c[1],V.dot(q.c,k)]),R=w.map((q,i)=>i===0||i===n-1?0:q.r);
 if(!signs){signs=new Array(n).fill(0);
  for(let i=1;i<n-1;i++){const a=[P[i][0]-P[i-1][0],P[i][1]-P[i-1][1]],b=[P[i+1][0]-P[i][0],P[i+1][1]-P[i][1]],c=(a[0]*b[1]-a[1]*b[0])/((Math.hypot(...a)*Math.hypot(...b))||1);signs[i]=Math.abs(c)<.06?0:Math.sign(c)}
  for(let i=n-2;i>0;i--)if(!signs[i])signs[i]=signs[i+1]||0;for(let i=1;i<n-1;i++)if(!signs[i])signs[i]=signs[i-1]||1}
 const segs=[],pts=[];let L=0;
 for(let i=0;i<n-1;i++){const s1=signs[i]*R[i]||0,s2=signs[i+1]*R[i+1]||0,dx=P[i+1][0]-P[i][0],dy=P[i+1][1]-P[i][1],dz=P[i+1][2]-P[i][2],D=Math.max(1e-4,Math.hypot(dx,dy)),sa=Math.max(-.999,Math.min(.999,-(s2-s1)/D)),ca=Math.sqrt(1-sa*sa);
  const e=[dx/D,dy/D],f=[-e[1],e[0]],u=[ca*e[0]+sa*f[0],ca*e[1]+sa*f[1]],nn=[-u[1],u[0]],l2=Math.max(1e-4,ca*D),l=Math.hypot(l2,dz);
  const a=[P[i][0]-nn[0]*s1,P[i][1]-nn[1]*s1,P[i][2]],b=[P[i+1][0]-nn[0]*s2,P[i+1][1]-nn[1]*s2,P[i+1][2]];
  const W=q=>[h[0]*q[0]+k[0]*q[2],q[1],h[2]*q[0]+k[2]*q[2]],A=W(a),B=W(b);
  segs.push({a:A,b:B,len:l,u:V.mul(V.sub(B,A),1/(l||1)),ang:Math.atan2(u[1],u[0]),D});L+=l}
 const arcs=[];
 for(let i=1;i<n-1;i++){let t=(segs[i].ang-segs[i-1].ang)*signs[i];t=((t%TAU)+TAU)%TAU;if(t>TAU*.9)t-=TAU;arcs[i]=t;L+=t*R[i]}
 return{segs,arcs,L,signs,h,R}}

export class Machine{
 constructor(R,parts,env={}){this.R=R;this.env={g:9.81,fr:1,re:1,drag:0,cap:500,...env};
  const w=this.w=new R.World({x:0,y:-this.env.g,z:0});w.timestep=DT;w.numSolverIterations=8;w.maxCcdSubsteps=2;
  this.t=0;this.n={};this.parts=parts.filter(p=>p.t!=='rope'&&p.t!=='wire');this.wires=parts.filter(p=>p.t==='wire');this.fall=unsupported(parts);this.elec=[];this.buoy=[];this.hyd=[];this.ropes=[];this.balls=[];this.props=[];this.gears=[];this.racks=[];this.pairs=[];this.cols=[];this.btn={};this.hooks=[];this.ev=[];this.uid=1;this.mags=[];this.iron=[];this.fields=[];
  const by=this.by={};for(const p of parts)by[p.id]=p;
  this.ground=w.createRigidBody(R.RigidBodyDesc.fixed());
  {let z=2.7;for(const p of parts)if(p.t!=='wall'&&p.t!=='rope'&&p.t!=='wire')for(const c of corners(p,true))z=Math.max(z,c[2]+.15);// 看不見的前擋板，球不會往前飛出牆面
   this.col(R.ColliderDesc.cuboid(60,60,.5).setTranslation(0,20,z+.5),this.ground,{mu:.1,e:.2,g:grp(G.FLOOR,G.BALL|G.PROP)})}
  const done=new Set(),go=p=>{if(done.has(p.id))return;done.add(p.id);const h=by[p.host];if(h&&h.t!=='rope')go(h);this.build(p)};
  for(const p of this.parts)go(p);
  for(const p of parts)if(p.t==='rope')this.rope(p);
  if(SOLID.stands)this.standCols();this.mesh();this.initElec();this.applyEnv();
 }
 free(){this.w.free()}
 col(d,body,o){d.setFriction(o.mu??.5).setRestitution(o.e??.1).setCollisionGroups(o.g);if(o.sens){d.setSensor(true);d.setActiveCollisionTypes(this.R.ActiveCollisionTypes.ALL)}
  if(o.m!==undefined)d.setMass(o.m);if(o.cr!==undefined)d.setRestitutionCombineRule(o.cr);if(o.cf!==undefined)d.setFrictionCombineRule(o.cf);
  const c=this.w.createCollider(d,body);this.cols.push([c,o.mu??.5,o.e??.1]);return c}
 applyEnv(){const e=this.env;this.w.gravity={x:0,y:-e.g,z:0};for(const[c,mu,re]of this.cols){if(!c.isValid())continue;c.setFriction(mu*e.fr);c.setRestitution(Math.min(Math.max(1,re),re*e.re))}
  for(const b of this.balls)b.body.setLinearDamping(e.drag);this.w.forEachRigidBody(b=>b.wakeUp&&b.isDynamic()&&b.wakeUp())}
 // 鐵片被敲到：用接觸衝量算出撞擊速度，持續壓著或滾過不會一直響
 ring(){for(const n of this.bells){if(n.dead)continue;let best=0;const c=n.cl[0],mb=n.body.isDynamic()?n.body.mass():1e9;this.w.contactPairsWith(c,k=>{const b=k.parent();if(!b||b.handle===n.body.handle)return;let J=0;this.w.contactPair(c,k,m=>{for(let i=0;i<m.numContacts();i++)J+=m.contactImpulse(i)});if(J>0)best=Math.max(best,J/Math.min(mb,b.isDynamic()?b.mass()||1e9:1e9))});
  if(best>.3&&this.t-(n.rt??-9)>.07&&!(n.pv>.3)){n.rt=this.t;n.cnt++;n.dv=best;this.ev.push(['bell',n.part.p,best])}n.pv=best}}
 sig(p){return !p.p.trig||!!this.btn[p.p.trig]?.on}
 // 在零件 n 的座標系加入碰撞體
 add(n,d,pos=[0,0,0],q=I,o={}){const P=V.add(n.rp,Q.rot(n.rq,pos)),qq=Q.mul(n.rq,q);d.setTranslation(...P).setRotation(q4(qq));
  const c=this.col(d,n.body,{g:n.grp,...o});c._n=n;(n.cl??=[]).push(c);this.owner??=new Map();this.owner.set(c.handle,n);return c}
 box(n,c,h,o,q){return this.add(n,this.R.ColliderDesc.cuboid(...h.map(x=>Math.max(.005,x))),c,q,o)}
 build(p){const R=this.R,q=rotQ(p.rot),h=this.n[p.host],hm=h&&h.root.moving,P=p.p;
  const n=this.n[p.id]={part:p,q0:q,rp:[0,0,0],rq:I};
  const weld=hm&&(WELD.has(p.t)||((p.t==='gear'||p.t==='cam'||p.t==='wheel')&&!P.mnt&&['gear','cam','wheel','lever','motor'].includes(h.root.part.t)));
  if(weld){n.root=h.root;n.body=h.body;const bq=h.root.bq,bp=h.root.part.pos;n.rq=Q.mul(Q.inv(bq),q);n.rp=Q.rot(Q.inv(bq),V.sub(p.pos,bp));n.grp=h.root.grp;n.weld=true}
  else if(this.fall.has(p.id)&&(WELD.has(p.t)||['lever','gear','cam','wheel','rack','foll'].includes(p.t))){n.root=n;n.moving=true;n.fallen=true;n.bq=I;n.rq=q;n.baseBody=this.ground;n.body=this.w.createRigidBody(R.RigidBodyDesc.dynamic().setTranslation(...p.pos).setCanSleep(false).setCcdEnabled(true).setAngularDamping(.3));n.grp=grp(G.PROP,F.PROP)}
  else if(this.fall.has(p.id)){n.root=n;n.moving=true;n.fallen=n.dead=true;n.bq=I;n.rq=q;n.baseBody=this.ground;n.body=this.w.createRigidBody(R.RigidBodyDesc.dynamic().setTranslation(...p.pos).setAngularDamping(.3));n.grp=grp(G.PROP,F.PROP);const[a,b]=box3(p,true);this.box(n,V.mul(V.add(a,b),.5),V.mul(V.sub(b,a),.5),{m:P.m??1,mu:.5,e:.1});return}
  else if(p.t==='mag'&&P.free){n.root=n;n.moving=true;n.bq=I;n.rq=q;n.baseBody=this.ground;n.body=this.w.createRigidBody(R.RigidBodyDesc.dynamic().setTranslation(...p.pos).setCanSleep(false).setCcdEnabled(true).setAngularDamping(.6));n.grp=grp(G.PROP,F.PROP)}
  else{n.root=n;n.bq=I;
   if(MOVING.has(p.t)){n.moving=true;n.baseBody=hm?h.body:this.ground;n.bq=hm?h.root.bq:I;n.rq=Q.mul(Q.inv(n.bq),q);
    const kin=p.t==='gate',d=kin?R.RigidBodyDesc.kinematicPositionBased():R.RigidBodyDesc.dynamic().setCanSleep(false);
    d.setTranslation(...p.pos).setRotation(q4(n.bq));n.body=this.w.createRigidBody(d);
    const quiet=!['lever','tray','pend'].includes(p.t);n.grp=p.t==='gear'||p.t==='wheel'?grp(G.GEAR,F.GEAR):kin?grp(G.STATIC,F.STATIC):grp(G.MECH,G.BALL|G.PROP|G.MECH|G.FLOOR|G.SENS|(quiet?0:G.STATIC))}
   else{n.body=this.w.createRigidBody(R.RigidBodyDesc.fixed().setTranslation(...p.pos).setRotation(q4(q)));if(p.t==='base')n.heavy=1;n.grp=['post','gantry','beam','joint','pulley'].includes(p.t)?grp(G.FRAME,F.FRAME):grp(G.STATIC,F.STATIC)}}
  const dyn=n.root.moving,spread=(bs,m,o={})=>{const v=bs.map(b=>8*b[1][0]*b[1][1]*b[1][2]),s=v.reduce((a,b)=>a+b,0);bs.forEach((b,i)=>this.box(n,b[0],b[1],{...o,...(dyn?{m:m*v[i]/s}:{})}))};
  const K=R.CoefficientCombineRule;if(n.fallen&&(p.t==='post'||p.t==='gantry'))n.body.setAngvel({x:p.t==='gantry'?.5:.25,y:0,z:p.t==='gantry'?0:.4},true);
  if(extra.build(this,n,p,{R,I,X,Y,Z,Q,V,G,F,grp,v3,q4,av,aq,zcyl,dyn,q,hm}))return;
  switch(p.t){
   case'ball':{this.w.removeRigidBody(n.body);const b=this.spawn(p.pos,P,p);n.body=b.body;n.bq=I;n.rq=q;n.ball=b;b.body.setRotation(q4(I),true);if(!this.sig(p)){b.body.setBodyType(R.RigidBodyType.Fixed,false);n.held=true}break}
   case'box':{this.w.removeRigidBody(n.body);n.body=this.w.createRigidBody(R.RigidBodyDesc.dynamic().setTranslation(...p.pos).setRotation(q4(q)));n.grp=grp(G.PROP,F.PROP);this.box(n,[0,0,0],[P.w/2,P.w/2,P.w/2],{m:P.m,mu:P.mu});this.props.push({n,body:n.body,m:P.m,h:[P.w,P.w,P.w],color:P.color});if(P.mat)this.iron.push({body:n.body,al:.4*P.w**3*.24});break}
   case'disp':n.left=P.n||Infinity;n.tm=.2;break;
   case'ramp':spread(rampBoxes(P),P.mass,P);break;
   case'board':spread([[[0,0,0],[P.L/2,P.h/2,P.w/2]]],P.mass,P);break;
   case'base':spread([[[0,-P.h/2,0],[P.w/2,P.h/2,P.d/2]]],200,{mu:.7});break;
   case'wall':this.box(n,[0,P.H/2,0],[60,60,P.w/2],{mu:.4,e:.2});break;
   case'joint':spread([[[0,0,0],[P.s/2,P.s/2,P.th/2]]],.5,{mu:.4});break;
   case'beam':spread([[[0,0,0],[P.L/2,P.w/2,P.w/2]]],P.mass,{mu:.4});break;
   case'cup':spread(trayBoxes(P.w,P.d,P.h,P.open),P.mass,P);break;
   case'pad':spread([[[0,-.08,0],[P.L/2,.08,P.w/2]]],P.mass,{mu:P.mu,e:P.e,cr:K.Max});break;
   case'goal':spread(trayBoxes(P.w,P.d,P.h,0),.5,{mu:.8,e:0});n.hold=0;break;
   case'curve':case'funnel':{const m=p.t==='curve'?curveMesh(P):funnelMesh(P),d=R.ColliderDesc.trimesh(m.v,m.ix,R.TriMeshFlags.FIX_INTERNAL_EDGES);if(dyn)d.setMassProperties(.8,{x:0,y:0,z:0},{x:.4,y:.4,z:.4},q4(I));this.add(n,d,[0,0,0],I,{mu:P.mu,e:.1});break}
   case'post':{const H=this.legH(p,dyn);spread([[[0,-H/2,0],[P.w/2,H/2,P.w/2]]],1,{mu:.4});break}
   case'gantry':{const H=this.legH(p,dyn),w=P.w/2;spread([[[0,0,0],[P.L/2,w,w]],[[-P.L/2+w,-H/2-w/2,0],[w,Math.max(.01,H/2-w/2),w]],[[P.L/2-w,-H/2-w/2,0],[w,Math.max(.01,H/2-w/2),w]]],1.5,{mu:.4});break}
   case'pulley':this.add(n,R.ColliderDesc.cylinder(.08,P.r),[0,0,0],zcyl,{mu:.2,...(dyn?{m:.2}:{})});break;
   case'spring':this.box(n,[0,-.1,0],[P.w/2,.1,P.w/2],{mu:.6,e:0});n.arm=0;n.fire=0;break;
   case'btn':this.box(n,[0,-.05,0],[P.w/2,.05,P.w/2],{mu:.6,e:0,...(dyn?{m:.2}:{})});n.sens=this.add(n,R.ColliderDesc.cuboid(P.w/2+.04,.07,P.w/2+.04),[0,.07,0],I,{sens:true,g:grp(G.SENS,F.SENS),...(dyn?{m:0}:{})});this.btn[p.id]={on:false,load:0,n};break;
   case'mag':this.box(n,[0,0,0],[P.L/2,P.h/2,P.w/2],{mu:.4,e:.05,...(dyn?{m:P.mass}:{})});{const d=Math.max(.05,P.L/2-.1);this.mags.push({n,str:P.str,poles:[[[d,0,0],1],[[-d,0,0],-1]]})}break;
   case'emag':{this.add(n,R.ColliderDesc.cylinder(.4,.35),[0,0,0],I,{mu:.6,e:0,...(dyn?{m:1}:{})});const s=P.pol?-1:1;this.mags.push({n,str:P.str,poles:[[[0,-.3,0],s],[[0,.3,0],-s]],emag:p});break}
   case'reed':this.box(n,[0,-.05,0],[.35,.05,.2],{mu:.5,e:.1,...(dyn?{m:.1}:{})});this.btn[p.id]={on:false,load:0,n,reed:1};break;
   case'sling':{const b=n.pouch=this.w.createRigidBody(R.RigidBodyDesc.kinematicPositionBased().setTranslation(...V.add(p.pos,Q.rot(q,[-P.x,0,0]))).setRotation(q4(q))),h=P.w/2*.8,g=grp(G.STATIC,F.STATIC);for(const[c,s]of[[[0,-.03,0],[.35,.03,h]],[[-.35,.2,0],[.03,.25,h]],[[0,.2,h],[.35,.25,.03]],[[0,.2,-h],[.35,.25,.03]]])this.col(R.ColliderDesc.cuboid(...s).setTranslation(...c),b,{mu:.6,e:0,g});n.s=-P.x;n.v=0;n.st=0;n.arm=0;break}
   case'gate':this.box(n,[0,P.h/2,0],[.07,P.h/2,P.w/2],{mu:.3,e:.1});n.open=0;break;
   case'conv':this.conv(n,p);break;
   case'domi':{this.w.removeRigidBody(n.body);n.list=[];for(const s of dominoSpots(P)){const H=P.h*s.s/2,W=P.w*s.s/2,T=P.th*s.s/2,b=this.w.createRigidBody(R.RigidBodyDesc.dynamic().setTranslation(...V.add(p.pos,Q.rot(q,[s.x,H,s.z]))).setRotation(q4(Q.mul(q,Q.ax(Y,s.a)))));
     const c=this.col(R.ColliderDesc.cuboid(T,H,W),b,{m:P.m*s.s**3,mu:P.mu,e:.05,g:grp(G.PROP,F.PROP)});const o={body:b,m:P.m*s.s**3,h:[T*2,H*2,W*2],color:P.color,part:p.id};this.props.push(o);n.list.push(o)}n.body=n.list[0].body;break}
   case'lever':{const[a,b]=leverEnds(P),t=.12,sw=P.axis?Q.ax(Y,P.a0*D2R):Q.ax(Z,P.a0*D2R),at=v=>Q.rot(sw,v);n.sw=sw;n.ax=Q.rot(n.rq,P.axis?Y:Z);n.tip=.1;
     const o={mu:P.mu,e:.1};this.box(n,at([(a+b)/2,t/2,0]),[P.L/2,t/2,P.w/2],{...o,m:P.m},sw);
     for(const[k,x,s]of[['l',a,1],['r',b,-1]]){const wt=P['w'+k];if(wt>0)this.add(n,R.ColliderDesc.ball(Math.min(.35,.1+.07*Math.cbrt(wt))),at([x+s*.1,-.22,0]),sw,{m:wt,mu:.3});
      if(P['c'+k])for(const[c,h]of trayBoxes(.8,Math.max(.6,P.w),.35,0,.06))if(c[1]>0)this.box(n,at([x+s*.4+c[0],t+c[1],c[2]]),h,{...o,m:.03},sw)}
     const j=this.hinge(n,n.ax);if(P.cw<360||P.ccw<360)j.setLimits(-(P.cw>=360?50:P.cw*D2R),P.ccw>=360?50:P.ccw*D2R);n.body.setAngularDamping(P.damp);if(P.tk>0){j.configureMotorModel(R.MotorModel.ForceBased);j.configureMotorPosition(0,P.tk,P.tk*.03)}n.lv=true;n.rq0=n.rq;break}
   case'gear':{const r=gearR(P);this.add(n,R.ColliderDesc.cylinder(P.th/2,r*.97),[0,0,0],zcyl,{m:P.m,mu:.4,e:.1});
     for(let i=0;i<P.pad;i++){const a=i/P.pad*TAU,L=P.pl+r*.45,m=r*.55+L/2;this.box(n,[Math.cos(a)*m,Math.sin(a)*m,P.th/2+.4],[L/2,.035,.4],{m:.05,mu:.4},Q.ax(Z,a))}
     if(P.pad)this.add(n,R.ColliderDesc.cylinder(.03,r+P.pl),[0,0,P.th/2+.03],zcyl,{m:.1,mu:.2});
     this.spin(n,P);if(!n.fallen)this.gears.push({n,r,N:P.N,th:0});break}
   case'bell':{const L=bellL(P)/2;spread([[[0,0,0],[L,.035,P.w/2]]],P.mass,{mu:.35,e:P.e,cr:K.Max});this.box(n,[0,-.2,0],[L*.7,.05,.09],dyn?{m:0}:{});n.cnt=0;(this.bells??=[]).push(n);break}
   case'wheel':{const pl=Math.min(P.pl,P.R-.15),rd=P.R-pl,h=P.w/2,k=P.m/(P.n+3);this.add(n,R.ColliderDesc.cylinder(h,rd),[0,0,0],zcyl,{m:k,mu:.4,e:.1});
     for(const s of[-1,1])this.add(n,R.ColliderDesc.cylinder(.025,P.R),[0,0,s*(h-.025)],zcyl,{m:k,mu:.15,e:.1});// 兩側輪框，球不會從旁邊滑出去
     for(let i=0;i<P.n;i++){const a=i/P.n*TAU,q=Q.ax(Z,a),r=rd+pl/2;this.box(n,[Math.cos(a)*r,Math.sin(a)*r,0],[pl/2,.035,h-.05],{m:k,mu:.4,e:.05},q);
      if(P.sh){const s=P.sh===1?1:-1,l=Math.min(.3,P.R*TAU/P.n*.35);this.box(n,V.add([Math.cos(a)*(P.R-.035),Math.sin(a)*(P.R-.035),0],Q.rot(q,[0,s*l/2,0])),[.035,l/2,h-.05],{m:0,mu:.3},q)}}
     this.spin(n,P);break}
   case'cam':{const cg=grp(G.MECH,G.BALL|G.PROP|G.MECH|G.SENS),k=48,h=P.th/2,ph=P.ph*D2R;if(P.sh==0){const e=P.lift/2;this.add(n,R.ColliderDesc.cylinder(h,P.R+e),[Math.cos(ph)*e,Math.sin(ph)*e,0],zcyl,{m:P.m,mu:.15,e:0,g:cg})}
     else for(let i=0;i<k;i++){const a=i/k*TAU,b=(i+1)/k*TAU,ra=camR(P,a),rb=camR(P,b-1e-4),v=[];for(const z of[-h,h])v.push(0,0,z,Math.cos(a+ph)*ra,Math.sin(a+ph)*ra,z,Math.cos(b+ph)*rb,Math.sin(b+ph)*rb,z);this.add(n,R.ColliderDesc.convexHull(new Float32Array(v)),[0,0,0],I,{m:P.m/k,mu:.15,e:0,g:cg})}
     this.spin(n,P);break}
   case'rack':{this.box(n,[0,-.12,0],[P.L/2,.09,.125],{m:P.m,mu:.4});this.slide(n,Q.rot(n.rq,X),-P.lo,P.hi);n.body.setLinearDamping(P.damp);if(n.fallen)break;this.racks.push({n});n.grp=n.root.grp=grp(G.MECH,G.BALL|G.PROP|G.SENS);n.cl[0].setCollisionGroups(n.grp);break}
   case'foll':{this.add(n,R.ColliderDesc.ball(.14),[0,.14,0],I,{m:P.m*.3,mu:.1,e:0});this.box(n,[0,P.L/2+.1,0],[.05,P.L/2-.08,.05],{m:P.m*.3,mu:.1});this.box(n,[0,P.L,0],[P.pw/2,.05,P.pd/2],{m:P.m*.4,mu:.3,e:0},Q.ax(Z,P.ta*D2R));
     this.slide(n,Q.rot(n.rq,Y),-P.dn,P.up);n.body.setLinearDamping(.2);break}
   case'coil':{const h=P.w/2;this.box(n,[0,P.L,0],[h,.05,h],{m:P.m,mu:.6,e:.05});this.add(n,R.ColliderDesc.cylinder(P.L*.2,.06),[0,P.L*.8-.05,0],I,{m:.02,mu:.1});
     n.mx=P.L*.78;const up=Q.rot(n.rq,Y),j=this.slide(n,up,-n.mx,0);j.configureMotorModel(R.MotorModel.ForceBased);j.configureMotorPosition(0,P.k,P.damp);n.body.setLinearDamping(0);n.pre=Math.min(P.pre,n.mx);
     if(P.hold&&n.pre>.01){n.held=1;j.setLimits(-n.pre-.001,-n.pre+.001);n.body.setTranslation(v3(V.sub(p.pos,V.mul(Q.rot(n.bq,up),n.pre))),true)}
     if(!hm)this.box({...n,body:this.ground,rp:p.pos,rq:q,cl:[],grp:grp(G.STATIC,F.STATIC)},[0,-.05,0],[h,.05,h],{mu:.6});break}
   case'tray':{const o={mu:P.mu,e:.05};spread(trayBoxes(P.w,P.d,P.rim,P.open),P.m,o);n.body.setLinearDamping(P.damp??.25);n.body.setAngularDamping(1.2);
     if(P.guide){n.lock=true;n.body.setEnabledTranslations(false,true,false,true);n.body.setEnabledRotations(false,false,false,true)}break}
  }
 }
 // 附底座支架也是實體
 standCols(){const R=this.R;for(const p of this.parts){if(p.p.sup!==1||p.t==='post'||p.t==='gantry')continue;for(const l of legs(p)){const h=l.t[1];if(h<.4)continue;const top=l.j?h+.1:h-.12,m=top/2;if(m<.1)continue;const d=R.ColliderDesc.cuboid(.08,m,.08).setTranslation(l.t[0],m,l.t[2]).setRotation(q4(Q.ax(Y,p.rot[1]*D2R)));this.col(d,this.ground,{mu:.4,e:.1,g:grp(G.LEG,F.FRAME)})}}}
 legH(p,dyn){if(this.fall.has(p.id))return Math.max(.3,p.p.auto?p.pos[1]-.02:p.p.h);return p.p.auto&&!dyn&&!p.host?Math.max(.2,p.pos[1]-.0):p.p.auto&&!dyn?Math.max(.2,p.pos[1]):p.p.h}
 joint(n,d){if(n.fallen){const f=()=>{};return n.j={setLimits:f,configureMotorModel:f,configureMotorVelocity:f,configureMotorPosition:f,setMotorMaxForce:f}}const h=n.baseBody===this.ground?null:n.baseBody;const ip=n.part.pos;const a=h?Q.rot(Q.inv(aq(h.rotation())),V.sub(ip,av(h.translation()))):ip;const J=this.w.createImpulseJoint(d(v3(a)),n.baseBody,n.body,true);J.setContactsEnabled(false);return n.j=J}
 hinge(n,ax){n.ax=ax;return this.joint(n,a=>this.R.JointData.revolute(a,{x:0,y:0,z:0},v3(ax)))}
 slide(n,ax,lo,hi){n.ax=ax;const j=this.joint(n,a=>this.R.JointData.prismatic(a,{x:0,y:0,z:0},v3(ax)));j.setLimits(lo-1e-3,hi+1e-3);return j}
 spin(n,P){n.ax=Q.rot(n.rq,Z);if(n.weld){if(P.mot)n.motorOn=n.root;return}
  const j=this.hinge(n,n.ax);n.body.setAngularDamping(P.damp??.05);if(P.mot){j.configureMotorModel(this.R.MotorModel.ForceBased);j.setMotorMaxForce(P.tq);n.mot=P.mot;n.turned=0}}
 conv(n,p){const R=this.R,P=p.p,q=rotQ(p.rot);n.vel=0;n.s=0;
  const bd=this.w.createRigidBody(R.RigidBodyDesc.kinematicVelocityBased().setTranslation(...p.pos).setRotation(q4(q))),g=grp(G.STATIC,F.STATIC),mx=R.CoefficientCombineRule.Average;
  this.col(R.ColliderDesc.cuboid(P.L/2,BELT_R,P.w/2),bd,{mu:P.mu,e:.05,g,cf:mx});n.belt=bd;n.home=p.pos;n.dir=Q.rot(q,X);n.axw=Q.rot(q,Z);n.rol=[];
  for(const s of[-1,1]){const b=this.w.createRigidBody(R.RigidBodyDesc.kinematicVelocityBased().setTranslation(...V.add(p.pos,Q.rot(q,[s*P.L/2,0,0]))).setRotation(q4(Q.mul(q,zcyl))));this.col(R.ColliderDesc.cylinder(P.w/2,BELT_R),b,{mu:P.mu,e:.05,g});n.rol.push(b)}
  if(P.rail)for(const s of[-1,1])this.box(n,[0,.22,s*(P.w/2+.04)],[P.L/2,.4,.03],{mu:.1,e:.1});
  n.cle=[];for(let i=0;i<P.cl;i++){const b=this.w.createRigidBody(R.RigidBodyDesc.kinematicPositionBased());this.col(R.ColliderDesc.cuboid(.03,P.ch/2,P.w/2-.03),b,{mu:.2,e:0,g});n.cle.push(b)}this.cleats(n,true)}
 cleats(n,now){const p=n.part,P=p.p,q=rotQ(p.rot),per=2*P.L+TAU*BELT_R;n.cle.forEach((b,i)=>{const[x,y,a]=beltAt(P.L,BELT_R,n.s+i/n.cle.length*per),up=[-Math.sin(a),Math.cos(a),0],pos=V.add(p.pos,Q.rot(q,V.add([x,y,0],V.mul(up,P.ch/2)))),r=Q.mul(q,Q.ax(Z,a));
   if(now){b.setTranslation(v3(pos),true);b.setRotation(q4(r),true)}else{b.setNextKinematicTranslation(v3(pos));b.setNextKinematicRotation(q4(r))}})}
 spawn(pos,P,part){const R=this.R,b=this.w.createRigidBody(R.RigidBodyDesc.dynamic().setTranslation(...pos).setCcdEnabled(true).setAngularDamping(.25).setLinearDamping(this.env.drag));
  const c=this.col(R.ColliderDesc.ball(P.r),b,{m:P.m,mu:P.mu,e:P.e,g:grp(G.BALL,F.BALL)});c.setFriction(P.mu*this.env.fr);c.setRestitution(Math.min(1,P.e*this.env.re));
  const o={uid:this.uid++,body:b,r:P.r,m:P.m,color:P.color||'#e63b2e',part:part?.id||0,col:c,v0:[0,0,0],t0:this.t};this.balls.push(o);o.mat=P.mat||0;if(o.mat===1)this.iron.push(o.fe={body:b,o,al:.4*P.r**3});else if(o.mat>1){b.setAngularDamping(1.5);this.mags.push(o.mg={o,body:b,str:P.str||6,poles:o.mat===4?[[[0,P.r*.65,0],1],[[0,-P.r*.65,0],-1]]:[[[0,0,0],o.mat===2?1:-1]]})}
  this.bh??=new Map();this.bh.set(c.handle,o);
  if(this.balls.length>this.env.cap){const i=this.balls.findIndex(x=>!x.part);if(i>=0)this.kill(i)}return o}
 kill(i){const o=this.balls[i];if(o.fe)this.iron.splice(this.iron.indexOf(o.fe),1);if(o.mg)this.mags.splice(this.mags.indexOf(o.mg),1);this.bh.delete(o.col.handle);const k=this.cols.findIndex(c=>c[0]===o.col);if(k>=0)this.cols.splice(k,1);this.w.removeRigidBody(o.body);this.balls.splice(i,1);o.dead=true}

 // ---------- 位姿 ----------
 pose(n){const b=n.body;if(!b)return{p:n.part.pos,q:n.q0};const bp=av(b.translation()),bq=aq(b.rotation());return{p:V.add(bp,Q.rot(bq,n.rp)),q:Q.mul(bq,n.rq)}}
 angle(n){const q=Q.mul(Q.inv(aq((n.baseBody||this.ground).rotation())),aq(n.body.rotation())),a=2*Math.atan2(V.dot(q,n.ax),q[3]);return Math.atan2(Math.sin(a),Math.cos(a))}
 axisW(n){return Q.rot(aq(n.body.rotation()),n.ax)}

 // ---------- 繩索與齒輪 ----------
 rope(p){const w=[];for(const nd of p.p.nodes){const n=this.n[nd[0]];if(!n||n.part.t==='domi')continue;const a=ropeAnchor(n.part)||{o:nd.slice(1,4),r:0};w.push({n,o:a.o,r:a.r})}
  if(w.length<2)return;const r={part:p,w,lam:0,T:0,sep:[],off:0};this.ropePts(r);const g=ropeSolve(r.w);r.signs=g.signs;r.L0=Math.max(.1,(g.L+p.p.slack)*(p.p.kind?p.p.rest/100:1));r.geo=g;this.ropes.push(r);this.n[p.id]={part:p,rope:r}}
 ropePts(r){for(const w of r.w){const q=this.pose(w.n);w.c=V.add(q.p,Q.rot(q.q,w.o))}}
 mesh(){ // 找出咬合的齒輪
  const g=this.gears.map(x=>{const q=this.pose(x.n);return{...x,ref:x,c:q.p,ax:Q.rot(q.q,Z)}});
  for(let i=0;i<g.length;i++){for(let j=i+1;j<g.length;j++){const a=g[i],b=g[j];if(a.n.body===b.n.body)continue;const k=meshGG(a,b);if(k)this.pairs.push({a:a.ref,b:b.ref,s:k,lam:0,err:0})}
   for(const r of this.racks){if(meshGR(g[i],{pos:r.n.part.pos,q:r.n.q0,L:r.n.part.p.L}))this.pairs.push({a:g[i].ref,rk:r,lam:0,err:0})}}}
 solve(dt){const g=this.env.g,S=new Map(),st=b=>{let s=S.get(b.handle);if(s)return s;s={b,J:[0,0,0],T:[0,0,0]};if(!b.isDynamic()){s.v=av(b.linvel());s.w=av(b.angvel());s.im=[0,0,0];s.ii=null;s.c=av(b.translation())}
    else{s.c=av(b.worldCom());s.v=av(b.linvel());s.v[1]-=g*dt;s.w=av(b.angvel());s.im=av(b.effectiveInvMass());const m=b.effectiveWorldInvInertia();s.ii=[m.m11,m.m12,m.m13,m.m22,m.m23,m.m33]}S.set(b.handle,s);return s};
  const iw=(s,a)=>s.ii?[s.ii[0]*a[0]+s.ii[1]*a[1]+s.ii[2]*a[2],s.ii[1]*a[0]+s.ii[3]*a[1]+s.ii[4]*a[2],s.ii[2]*a[0]+s.ii[4]*a[1]+s.ii[5]*a[2]]:[0,0,0];
  const rows=[],row=(js,b,lam,uni)=>{const m=new Map();for(const[s,l,a]of js){const o=m.get(s);if(o){o[1]=V.add(o[1],l);o[2]=V.add(o[2],a)}else m.set(s,[s,l,a])}const jj=[...m.values()];let k=1e-7;for(const j of jj){j[3]=[j[0].im[0]*j[1][0],j[0].im[1]*j[1][1],j[0].im[2]*j[1][2]];j[4]=iw(j[0],j[2]);k+=V.dot(j[3],j[1])+V.dot(j[4],j[2])}
    const r={jj,b,k,lam:0,uni};if(k<1e-6)return null;push(r,lam);rows.push(r);return r},
  push=(r,d)=>{if(!d)return;r.lam+=d;for(const j of r.jj){j[0].v=V.sub(j[0].v,V.mul(j[3],d));j[0].w=V.sub(j[0].w,V.mul(j[4],d));j[0].J=V.sub(j[0].J,V.mul(j[1],d));j[0].T=V.sub(j[0].T,V.mul(j[2],d))}};
  this.ropes.forEach(r=>{this.ropePts(r);const G=r.geo=ropeSolve(r.w,r.signs),js=[],n=r.w.length;
   const at=(i,p,d)=>{const s=st(r.w[i].n.body);return[s,d,V.cross(V.sub(p,s.c),d)]};
   G.segs.forEach((s,i)=>{const A=at(i,s.a,V.mul(s.u,-1)),B=at(i+1,s.b,s.u);js.push(A,B);
     if(A[0].b.isDynamic()||B[0].b.isDynamic()){const mn=(r.w[i].r+r.w[i+1].r)+.12,C=s.D-mn;if(C<.6)(r.sep[i]={C,A,B})}});
   const C=r.L0-G.L;r.slack=C;
   if(r.part.p.kind){const k=r.part.p.k,rw=row(js,0,0,true);r.row=null;if(rw){let jv=0;for(const j of rw.jj)jv+=V.dot(j[1],j[0].v)+V.dot(j[2],j[0].w);const c=.04*Math.sqrt(k),l=C<0?Math.max(0,dt*(k*(-C+dt*jv)+c*jv)/(1+rw.k*(dt*c+dt*dt*k))):0;push(rw,l);rows.splice(rows.indexOf(rw),1);r.row={lam:l}}r.sep=[];return}
   r.row=row(js,C>0?C/dt:C*.15/dt,r.lam,true);
   r.srow=[];r.sep.forEach((s,i)=>{if(!s)return;const f=x=>[x[0],V.mul(x[1],-1),V.mul(x[2],-1)];const q=row([f(s.A),f(s.B)],s.C>0?s.C/dt:s.C*.15/dt,0,true);if(q)q.vis=1});r.sep=[]});
  for(const h of this.hyd){const z=[0,0,0];h.row=row([[st(h.a),V.mul(h.ax,h.A1),z],[st(h.b),V.mul(h.ax,h.A2),z]],-h.err*.1/dt,h.lam,false)}
  for(const p of this.pairs){if(p.rk){const n=p.rk.n,a=p.a,ra=this.pose(n),X_=Q.rot(ra.q,X),gc=this.pose(a.n).p,d=V.sub(gc,ra.p),lx=V.dot(d,X_);p.row=null;if(Math.abs(lx)>n.part.p.L/2+.05){p.lam=0;p.err=0;continue}
     const up0=Q.rot(ra.q,Y),up=V.mul(up0,Math.sign(V.dot(d,up0))||1),z=[0,0,0];p.row=row([[st(n.body),X_,z],[st(a.n.body),z,V.cross(V.mul(up,a.r),X_)]],-p.err*.1/dt,p.lam,false)}
   else{const A=st(p.a.n.body),B=st(p.b.n.body),na=Q.rot(this.pose(p.a.n).q,Z),nb=V.mul(Q.rot(this.pose(p.b.n).q,Z),p.s),z=[0,0,0];p.row=row([[A,z,V.mul(na,p.a.r)],[B,z,V.mul(nb,p.b.r)]],-p.err*.1/dt,p.lam,false)}}
  for(let it=0;it<10;it++)for(const r of rows){let jv=0;for(const j of r.jj)jv+=V.dot(j[1],j[0].v)+V.dot(j[2],j[0].w);let d=(jv-r.b)/r.k;if(r.uni)d=Math.max(-r.lam,d);push(r,d)}
  for(const s of S.values())if(s.b.isDynamic()){if(V.len(s.J)>1e-9)s.b.applyImpulse(v3(s.J),true);if(V.len(s.T)>1e-9)s.b.applyTorqueImpulse(v3(s.T),true)}
  for(const r of this.ropes){r.lam=r.row?r.row.lam:0;r.T=r.T*.9+r.lam/dt*.1}
  for(const h of this.hyd)h.lam=h.row?h.row.lam:0;
  for(const p of this.pairs)p.lam=p.row?p.row.lam*.98:0}

 step(){const R=this.R,dt=DT;this.t+=dt;
  // 觸發
  this.magnets(dt);
  for(const id in this.btn){const b=this.btn[id];if(b.ext)continue;if(b.reed){const B=this.fieldAt(this.pose(b.n).p),l=V.len(B);b.load=l;const on=l>=b.n.part.p.min;if(on&&!b.on)this.ev.push(['btn',null]);b.on=b.n.part.p.latch?b.on||on:on;continue}let m=0,seen=new Set();this.w.intersectionPairsWith(b.n.sens,c=>{const o=c.parent();if(!o||seen.has(o.handle)||o===b.n.body||(o.handle===b.n.body.handle))return;seen.add(o.handle);if(o.isDynamic())m+=o.mass()});
   b.load=m;const on=m>=b.n.part.p.min-1e-6;if(on&&!b.on)this.ev.push(['btn',this.pose(b.n).p]);b.on=b.n.part.p.latch?b.on||on:on}
  this.stepExtra(dt);
  for(const id in this.n){const n=this.n[id],p=n.part,P=p.p;if(n.dead)continue;
   switch(p.t){
    case'ball':if(n.held&&this.sig(p)){n.held=false;n.body.setBodyType(R.RigidBodyType.Dynamic,true)}break;
    case'disp':if(n.left>0&&this.sig(p)){n.tm-=dt;if(n.tm<=0){n.tm+=P.dt;n.left--;const q=this.pose(n),j=()=>(Math.random()-.5)*.02;this.seq=(this.seq||0)+1;const b=this.spawn(V.add(q.p,[j(),0,j()]),{...P,color:HUES[this.seq%HUES.length]});b.body.setLinvel(v3(V.mul(Q.rot(q.q,[0,-1,0]),.5)),true)}}break;
    case'conv':{const v=this.sig(p)?P.v:0;n.vel=v;n.s+=v*dt;n.belt.setLinvel(v3(V.mul(n.dir,v)),true);for(const b of n.rol)b.setAngvel(v3(V.mul(n.axw,-v/BELT_R)),true);this.cleats(n);break}
    case'gate':{const on=this.sig(p)?1:0,D=[Y,[0,-1,0],Z,[0,0,-1]][P.dir],mx=P.dir===1?Math.min(P.go||P.h,n.dn??=Math.max(0,lowest(p,this.parts))):P.go||(P.dir<2?P.h:P.w),t=on*mx;n.open+=Math.max(-P.v*dt,Math.min(P.v*dt,t-n.open));n.body.setNextKinematicTranslation(v3(V.add(p.pos,Q.rot(n.q0,V.mul(D,n.open)))));break}
    case'gear':case'cam':case'motor':if(n.mot===2){const on=this.sig(p);if(!on){n.j.setMotorMaxForce(P.tq);n.j.configureMotorVelocity(0,P.tq*6)}else{const ax=this.axisW(n),s=Math.sign(P.rpm)||1,left=1-n.turned/P.wind;n.turned+=V.dot(av(n.body.angvel()),ax)*s*dt/TAU;n.pow=Math.max(0,left);n.j.setMotorMaxForce(Math.max(.002,P.tq*left));n.j.configureMotorVelocity(left>0?P.rpm*TAU/60:0,P.tq*6)}}
     else if(n.mot>2)this.elecGear(n,P);
     else if(n.mot){const on=this.sig(p);n.j.configureMotorVelocity(on?P.rpm*TAU/60:0,P.tq*6)}break;
    case'spring':this.springStep(n,dt);break;
    case'sling':this.slingStep(n,dt);break;
    case'coil':if(n.held&&this.sig(p)){n.ht=(n.ht||0)+dt;if(n.ht>=P.wait){n.held=0;n.j.setLimits(-n.mx,0);this.ev.push(['spring',p.pos])}}break;
   }}
  if(this.ropes.length||this.pairs.length||this.hyd.length)this.solve(dt);
  this.w.step();if(this.bells)this.ring();
  for(const id in this.n){const n=this.n[id];if(n.belt)n.belt.setTranslation(v3(n.home),true)}
  for(const h of this.hyd){const v=b=>V.dot(av(b.linvel()),h.ax);h.err=Math.max(-.2,Math.min(.2,h.err+(v(h.a)*h.A1+v(h.b)*h.A2)*dt))}
  for(const p of this.pairs){if(!p.row)continue;let jv=0;for(const j of p.row.jj)jv+=V.dot(j[1],av(j[0].b.linvel()))+V.dot(j[2],av(j[0].b.angvel()));p.err=Math.max(-.2,Math.min(.2,p.err+jv*dt))}
  for(let i=this.balls.length-1;i>=0;i--){const o=this.balls[i],v=o.body.linvel(),dv=Math.hypot(v.x-o.v0[0],v.y-o.v0[1],v.z-o.v0[2]);if(dv>1.2&&this.ev.length<24)this.ev.push(['hit',null,dv,o.m,o.r]);o.v0=[v.x,v.y,v.z];const p=o.body.translation(),fl=p.y<o.r+.06;if(fl!==o.fl){o.fl=fl;o.body.setAngularDamping(fl?2.2:o.mat>1?1.5:.25)}if(p.y<-1.5||p.y>1500||Math.abs(p.x)>59||Math.abs(p.z)>59)this.kill(i)}
  // 終點
  for(const id in this.n){const n=this.n[id];if(n.part.t!=='goal')continue;const P=n.part.p,q=this.pose(n),qi=Q.inv(q.q);let c=0;for(const b of this.balls){const l=Q.rot(qi,V.sub(av(b.body.translation()),q.p));if(Math.abs(l[0])<P.w/2&&Math.abs(l[2])<P.d/2&&l[1]>0&&l[1]<P.h+b.r*.5)c++}n.count=c;n.hold=c>=P.need?n.hold+dt:0}
 }
 // ---------- 磁力：每顆磁鐵由磁極組成，磁極之間同極相斥、異極相吸，強度與距離平方成反比 ----------
 magnets(dt){const L=this.fields=[];if(!this.mags.length)return;const E=.0144,KM=.45,MX=400;
  for(const m of this.mags){let s=m.str;if(m.emag){const P=m.emag.p,on=P.on===3?Math.abs(m.n.I||0)>.05:P.on===0||!P.trig?P.on!==1||!P.trig:(P.on===1)===!!this.btn[P.trig]?.on;m.n.on=on;if(!on)continue}
   const b=m.body||m.n.body;let q;if(m.body){q={p:av(b.translation()),q:aq(b.rotation())}}else q=this.pose(m.n);for(const[o,g]of m.poles)L.push({m,b,dyn:b.isDynamic(),x:V.add(q.p,Q.rot(q.q,o)),g:g*s,f:[0,0,0]})}
  for(let i=0;i<L.length;i++)for(let j=i+1;j<L.length;j++){const a=L[i],b=L[j];if(a.m===b.m||a.b===b.b||!(a.dyn||b.dyn))continue;const x=b.x[0]-a.x[0],y=b.x[1]-a.x[1],z=b.x[2]-a.x[2],r2=x*x+y*y+z*z;if(r2>64)continue;const s=r2+E,k=KM*a.g*b.g/(s*Math.sqrt(s));a.f[0]-=k*x;a.f[1]-=k*y;a.f[2]-=k*z;b.f[0]+=k*x;b.f[1]+=k*y;b.f[2]+=k*z}
  for(const o of this.iron){const c=av(o.body.translation()),B=this.fieldAt(c);let F=[0,0,0];const m=V.mul(B,o.al);if(V.len(B)<.3)continue;
   for(const p of L){const r=V.sub(c,p.x),s=V.dot(r,r)+E,s3=s*Math.sqrt(s),f=V.mul(V.sub(m,V.mul(r,3*V.dot(r,m)/s)),p.g/s3);F=V.add(F,f);p.f=V.sub(p.f,f)}const l=V.len(F);if(l>MX)F=V.mul(F,MX/l);if(o.o)o.o.mf=l;if(l>.01)o.body.applyImpulse(v3(V.mul(F,dt)),true)}
  for(const p of L){const l=V.len(p.f);if(l>MX)p.f=V.mul(p.f,MX/l);if(p.dyn&&l>1e-4)p.b.applyImpulseAtPoint(v3(V.mul(p.f,dt)),v3(p.x),true)}
  for(const m of this.mags){let f=[0,0,0];for(const p of L)if(p.m===m)f=V.add(f,p.f);(m.o||m.n).mf=V.len(f)}}
 fieldAt(c){return fieldOf(this.fields,c)}
 // ---------- 彈弓 ----------
 slingStep(n,dt){const p=n.part,P=p.p,q=n.q0,at=V.add(p.pos,Q.rot(q,[n.s,0,0])),qi=Q.inv(q),on=[];for(const b of[...this.balls,...this.props]){const l=Q.rot(qi,V.sub(av(b.body.translation()),at));if(Math.abs(l[0])<.5&&Math.abs(l[2])<P.w/2&&l[1]>-.05&&l[1]<.6)on.push(b)}
  const X_=Q.rot(q,X);
  if(n.st===0){n.arm=on.length&&this.sig(p)?n.arm+dt:0;if(n.arm>P.wait){n.st=1;n.v=0;n.m=on.reduce((a,b)=>a+b.m,0)}}
  else if(n.st===1){n.v+=-P.k*n.s/n.m*dt;n.s+=n.v*dt;if(n.s>=0){n.s=0;const v=Math.sqrt(P.k/n.m)*P.x;for(const b of on)b.body.setLinvel(v3(V.mul(X_,v)),true);n.lastV=v;n.st=2;n.arm=0;this.ev.push(['spring',at])}else for(const b of on)b.body.setLinvel(v3(V.mul(X_,n.v)),true)}
  else{n.arm+=dt;if(n.arm>1){n.s=Math.max(-P.x,n.s-dt*1.5);if(n.s<=-P.x){n.st=0;n.arm=0}}}
  n.pouch.setNextKinematicTranslation(v3(V.add(p.pos,Q.rot(q,[n.s,0,0]))))}
 squeeze(n){const b=n.baseBody===this.ground?null:n.baseBody,d=V.sub(av(n.body.translation()),b?V.add(av(b.translation()),Q.rot(aq(b.rotation()),n.a0??=Q.rot(Q.inv(n.bq),V.sub(n.part.pos,this.n[n.part.host].root.part.pos)))):n.part.pos);return Math.max(0,-V.dot(d,Q.rot(aq(n.body.rotation()),n.ax)))}
 springStep(n,dt){const P=n.part.p,q=this.pose(n),qi=Q.inv(q.q),on=[];n.fire=Math.max(0,n.fire-dt);
  const all=[...this.balls,...this.props];for(const b of all){const l=Q.rot(qi,V.sub(av(b.body.translation()),q.p)),r=b.r||b.h[1]/2;if(Math.abs(l[0])<P.w/2&&Math.abs(l[2])<P.w/2&&l[1]>-.05&&l[1]<r+.12)on.push(b)}
  n.arm=on.length&&this.sig(n.part)?n.arm+dt:0;
  if(on.length&&n.arm>P.wait&&n.fire<=0){const m=on.reduce((a,b)=>a+b.m,0),v=Math.sqrt(P.k*P.x*P.x/m),d=Q.rot(q.q,Y);for(const b of on)b.body.setLinvel(v3(V.mul(d,v)),true);n.fire=.8;n.arm=0;n.lastV=v;this.ev.push(['spring',q.p])}}
 won(){const g=Object.values(this.n).filter(n=>n.part.t==='goal');return g.length>0&&g.every(n=>n.hold>.6)}

 // ---------- 量測 ----------
 info(id){const n=this.n[id];if(!n)return null;const p=n.part,P=p.p,o=[],g=this.env.g,f=(x,d=2)=>Number(x).toFixed(d);
  if(n.ball&&!n.ball.dead)return this.ballInfo(n.ball);
  if(p.t==='lever'){const q=this.pose(n),ax=this.axisW(n),dir=Q.rot(q.q,Q.rot(n.sw,X));let L=0,R_=0;const put=(c,m)=>{const t=V.dot(V.cross(V.sub(c,q.p),[0,-m*g,0]),ax);t>0?L+=t:R_-=t};
    const[a,b]=leverEnds(P);const at=x=>V.add(q.p,V.mul(dir,x));put(at((a+b)/2),P.m);if(P.wl)put(at(a+.1),P.wl);if(P.wr)put(at(b-.1),P.wr);
    for(const x of this.loads(n.root))put(av(x.body.translation()),x.m);for(const k in this.n){const c=this.n[k];if(c.weld&&c.root===n)put(this.pose(c).p,P_mass(c.part))}
    o.push(['逆時針力矩',f(L,1)+' N·m',L],['順時針力矩',f(R_,1)+' N·m',R_],['角度',Math.round(this.angle(n)/D2R+P.a0)+0+'°'],['左力臂',f(-a)+' 格'],['右力臂',f(b)+' 格'])}
  else if(p.t==='gear'||p.t==='cam'||p.t==='wheel'||p.t==='motor'){const w=V.dot(av(n.body.angvel()),this.axisW(n))*60/TAU;o.push(['轉速',f(w,1)+' rpm']);if(P.mot===2)o.push(['橡皮筋剩餘力量',Math.round((n.pow??1)*100)+'%']);if(p.t==='gear'){o.push(['齒數',P.N]);const m=this.pairs.filter(x=>x.a.n===n||x.b?.n===n).map(x=>x.rk?'齒條':(x.a.n===n?x.b:x.a).N+' 齒');o.push(['咬合對象',m.join('、')||'沒有'])}}
  else if(p.t==='tray'){let load=0;for(const x of this.loads(n))load+=x.m;const m=n.body.mass();let k=0,T=0;for(const r of this.ropes)r.w.forEach((w,i)=>{if(w.n===n){const c=i===0||i===r.w.length-1?1:2;k+=c;T+=c*r.T}});
    o.push(['盤子＋重物',f(m+load,1)+' kg'],['總重力',f((m+load)*g,1)+' N'],['繩子段數',k],['繩子拉力合計',f(T,1)+' N'],['每段張力',k?f(T/k,1)+' N':'—'],['高度',f(this.pose(n).p[1])+' 格'])}
  else if(n.rope){const r=n.rope;if(r.part.p.kind)o.push(['拉力 F',f(r.T,1)+' N'],['伸長量 x',f(Math.max(0,-r.slack))+' 格'],['k × x',f(Math.max(0,-r.slack)*r.part.p.k,1)+' N'],['彈力位能',f(.5*r.part.p.k*Math.max(0,-r.slack)**2,1)+' J']);else o.push(['張力',f(r.T,1)+' N'],['繩長',f(r.L0)+' 格'],['狀態',r.slack>.02?'鬆弛':'拉緊'])}
  else if(p.t==='rack'||p.t==='foll')o.push(['速度',f(V.len(av(n.body.linvel())))+' 格/秒'],['位移',f(V.dot(V.sub(this.pose(n).p,p.pos),Q.rot(n.bq,n.ax)))+' 格']);
  else if(p.t==='btn'){const b=this.btn[p.id];o.push(['目前重量',f(b.load,1)+' kg'],['狀態',b.on?'已觸發':'未觸發'])}
  else if(p.t==='goal')o.push(['籃內球數',(n.count||0)+' / '+P.need]);
  else if(p.t==='conv')o.push(['皮帶速度',f(n.vel)+' 格/秒']);
  else if(p.t==='bell')o.push(['頻率',f(bellF(P),1)+' Hz'],['鐵片長度',f(bellL(P))+' 格'],['敲響次數',(n.cnt||0)+' 次'],['最近一次撞擊速度',n.dv?f(n.dv)+' m/s':'還沒敲到']);
  else if(p.t==='pad'){const e=Math.min(Math.max(1,P.e),P.e*this.env.re);o.push(['彈力',f(e)+' 倍'],['離開速度 / 撞擊速度',f(e)],['理論反彈高度','落下高度的 '+Math.round(e*e*100)+'%'])}
  else if(p.t==='coil'){const x=this.squeeze(n);o.push(['壓縮量 x',f(x)+' 格'],['彈力 kx',f(P.k*x,1)+' N'],['彈力位能 ½kx²',f(.5*P.k*x*x,1)+' J'],['狀態',n.held?'壓住中':x>.02?'壓縮':'放鬆'])}
  else if(p.t==='sling')o.push(['彈力能量 ½kx²',f(.5*P.k*P.x*P.x,1)+' J'],['上次發射速度',n.lastV?f(n.lastV)+' 格/秒':'—']);
  else if(n.fallen)o.push(['狀態','沒有支架，掉下去了']);
  else if(extra.info(this,n,o,f));
  else if(p.t==='mag'||p.t==='emag')o.push(['磁性強弱',P.str],...(p.t==='emag'?[['狀態',n.on?'通電':'斷電']]:[]),['受到的磁力',f(n.mf||0,1)+' N']);
  else if(p.t==='reed')o.push(['目前磁場',f(this.btn[p.id].load,1)],['狀態',this.btn[p.id].on?'已觸發':'未觸發']);
  else if(p.t==='spring')o.push(['彈簧能量 ½kx²',f(.5*P.k*P.x*P.x,1)+' J'],['上次發射速度',n.lastV?f(n.lastV)+' 格/秒':'—']);
  else if(p.t==='ramp'&&!n.weld){const a=Math.abs(Math.asin(Math.max(-1,Math.min(1,Q.rot(n.q0,X)[1]))));o.push(['傾斜角',f(a/D2R,0)+'°'],['下滑力 / 重力（sinθ）',f(Math.sin(a))],['臨界摩擦係數（tanθ）',f(Math.tan(a))])}
  else if(p.t==='disp')o.push(['剩餘球數',n.left===Infinity?'無限':n.left]);
  return o}
 ballInfo(b){const v=V.len(av(b.body.linvel())),h=b.body.translation().y-b.r,f=(x,d=2)=>x.toFixed(d),g=this.env.g,w=V.len(av(b.body.angvel())),kr=.2*b.m*b.r*b.r*w*w;
  return[['重量',f(b.m,1)+' kg'],['密度',f(b.m/(4.18879*b.r**3),1)+' kg/格³'],...(b.mat?[['材質',['','鐵','磁鐵 N 極','磁鐵 S 極','磁鐵 N/S'][b.mat]],['受到的磁力',f(b.mf||0,1)+' N']]:[]),['速率',f(v)+' 格/秒'],['離地高度',f(h)+' 格'],['位能 mgh',f(b.m*g*Math.max(0,h),1)+' J'],['動能（移動＋轉動）',f(.5*b.m*v*v+kr,1)+' J']]}
 loads(root){const out=new Set(),qu=[];for(const id in this.n){const c=this.n[id];if(c.root===root&&c.cl)qu.push(...c.cl)}
  const by=new Map();for(const o of this.balls)by.set(o.body.handle,o);for(const o of this.props)by.set(o.body.handle,o);
  while(qu.length){const c=qu.pop(),self=c.parent()?.handle,sy=by.get(self);this.w.contactPairsWith(c,k=>{const b=k.parent();if(!b)return;const o=by.get(b.handle);if(!o||out.has(o))return;const y=o.body.translation().y,y0=sy?sy.body.translation().y:-1e9;if(y<y0)return;let hit=false;this.w.contactPair(c,k,m=>{if(m.numContacts()>0)hit=true});if(!hit)return;out.add(o);qu.push(o.body.collider(0))})}
  return out}
}
export const fieldOf=(L,c)=>{let x=0,y=0,z=0;for(const p of L){const a=c[0]-p.x[0],b=c[1]-p.x[1],d=c[2]-p.x[2],s=a*a+b*b+d*d+.0144,k=p.g/(s*Math.sqrt(s));x+=k*a;y+=k*b;z+=k*d}return[x,y,z]};
// 編輯畫面用：由零件直接算出磁極位置
export function editPoles(parts){const L=[],put=(p,o,g)=>L.push({x:V.add(p.pos,Q.rot(rotQ(p.rot),o)),g});for(const p of parts){const P=p.p;if(p.t==='mag'){const d=Math.max(.05,P.L/2-.1);put(p,[d,0,0],P.str);put(p,[-d,0,0],-P.str)}else if(p.t==='emag'&&P.on!==1){const s=P.pol?-1:1;put(p,[0,-.3,0],s*P.str);put(p,[0,.3,0],-s*P.str)}else if(p.t==='ball'&&P.mat>1){if(P.mat===4){put(p,[0,P.r*.65,0],P.str);put(p,[0,-P.r*.65,0],-P.str)}else put(p,[0,0,0],P.mat===2?P.str:-P.str)}}return L}
Object.assign(Machine.prototype,extra.methods);
const P_mass=p=>p.p.mass??p.p.m??.3;
export const HUES=['#e63b2e','#2b59c3','#ffffff','#f08a24','#1fa39a','#d94f8c','#1d2433'];
export function meshGG(a,b){const d=Math.abs(V.dot(a.ax,b.ax));if(d<.99)return 0;const r=V.sub(b.c,a.c),z=V.dot(r,a.ax),l=V.len(V.sub(r,V.mul(a.ax,z)));return Math.abs(z)<(a.n.part.p.th+b.n.part.p.th)/2&&Math.abs(l-a.r-b.r)<.07?Math.sign(V.dot(a.ax,b.ax)):0}
export function meshGR(g,r){const zz=Q.rot(r.q,Z);if(Math.abs(V.dot(g.ax,zz))<.99)return false;const d=V.sub(g.c,r.pos),y=V.dot(d,Q.rot(r.q,Y)),x=V.dot(d,Q.rot(r.q,X)),z=V.dot(d,zz);return Math.abs(z)<.3&&y>0&&Math.abs(y-g.r)<.07&&Math.abs(x)<r.L/2+3}
