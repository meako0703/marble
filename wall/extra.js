// 電路、光、風、水、擺錘、液壓、升降台
import {V,Q,DT} from './sim.js';
import {terms} from './support.js';
const TAU=Math.PI*2,D2R=Math.PI/180;
let K; // sim.js 傳進來的常數
export const extra={
 build(M,n,p,k){K=k;const{R,I,X,Y,G,F,grp,v3,q4,dyn,q,hm}=k,P=p.p,box=(c,h,o)=>M.box(n,c,h,{mu:.5,e:.1,...o,...(dyn?{m:o?.m??.3}:{})});
  const kin=()=>{M.w.removeRigidBody(n.body);n.body=M.w.createRigidBody(R.RigidBodyDesc.kinematicPositionBased().setTranslation(...p.pos).setRotation(q4(q)))};
  switch(p.t){
   case'psu':box([0,.02,0],[.55,.36,.32]);n.on=!!P.on;M.elec.push({n,k:'V',V:P.V,r:.15});return 1;
   case'motor':{if(n.fallen||n.dead)return 1;M.add(n,R.ColliderDesc.cylinder(.2,.09),[0,0,.4],K.zcyl,{m:.4,mu:.6});M.hinge(n,Q.rot(n.rq,K.Z));n.j.configureMotorModel(R.MotorModel.ForceBased);n.j.setMotorMaxForce(P.tq);n.body.setAngularDamping(.1);n.mot=P.pw?1:4;if(!hm){const d=R.ColliderDesc.cuboid(.3,.35,.24).setTranslation(...V.add(p.pos,Q.rot(q,[0,-.03,-.22]))).setRotation(q4(q));M.col(d,M.ground,{mu:.4,e:.1,g:grp(G.STATIC,G.BALL|G.PROP)})}return 1}
   case'batt':box([0,0,0],[.5,.22,.22]);M.elec.push({n,k:'V',V:P.V,r:.2});return 1;
   case'lamp':box([0,-.15,0],[.25,.12,.25]);M.add(n,R.ColliderDesc.ball(.24),[0,.32,0],I,{mu:.4,e:.2,...(dyn?{m:.1}:{})});M.elec.push({n,k:'R',r:P.R});M.btn[p.id]={on:false,load:0,n,ext:1};return 1;
   case'buzz':box([0,0,0],[.26,.13,.26]);M.elec.push({n,k:'R',r:P.R});M.btn[p.id]={on:false,load:0,n,ext:1};return 1;
   case'sw':box([0,-.05,0],[P.w/2,.05,P.w/2]);n.sens=M.add(n,R.ColliderDesc.cuboid(P.w/2*.9,.07,P.w/2*.9),[0,.07,0],I,{sens:true,g:grp(G.SENS,F.SENS),...(dyn?{m:0}:{})});n.on=P.md===2;M.elec.push({n,k:'S'});return 1;
   case'cont':box([0,-.05,0],[P.w/2,.05,P.w/2]);for(const s of[-1,1])box([0,.06,s*P.w/2],[P.w/2,.08,.03],{mu:.2});n.on=false;M.elec.push({n,k:'S'});return 1;
   case'fan':box([0,-P.r-.05,0],[.3,.05,.3]);M.add(n,R.ColliderDesc.cylinder(.1,P.r*.94),[0,0,0],Q.ax([0,0,1],Math.PI/2),{mu:.3,...(dyn?{m:.5}:{})});n.spin=0;if(P.on===1)M.elec.push({n,k:'R',r:12});return 1;
   case'laser':box([0,0,0],[.35,.15,.15]);return 1;
   case'mirror':box([0,0,0],[P.w/2,P.h/2,.04],{mu:.2});return 1;
   case'lsen':box([0,0,0],[.25,.25,.08]);M.btn[p.id]={on:false,load:0,n,ext:1};n.lit=0;return 1;
   case'tank':{const t=.07,x=P.w/2,z=P.d/2,h=P.h/2;for(const[c,s]of[[[0,-t/2,0],[x,t/2,z]],[[-x+t/2,h,0],[t/2,h,z]],[[x-t/2,h,0],[t/2,h,z]],[[0,h,z-t/2],[x,h,t/2]],[[0,h,-z+t/2],[x,h,t/2]]])box(c,s,{mu:.2});M.buoy.push(n);return 1}
   case'lift':kin();M.box(n,[0,-.06,0],[P.w/2,.06,P.d/2],{mu:P.mu});n.s=0;n.dirn=1;n.tw=0;n.moving=true;n.bq=q;n.rq=I;return 1;
   case'pend':{M.w.removeRigidBody(n.body);n.moving=true;n.bq=I;n.rq=Q.mul(q,Q.ax(K.Z,P.a0*D2R));n.baseBody=M.ground;n.body=M.w.createRigidBody(R.RigidBodyDesc.dynamic().setTranslation(...p.pos).setCanSleep(false).setAngularDamping(P.damp).setCcdEnabled(true));n.grp=grp(G.MECH,G.BALL|G.PROP|G.MECH|G.SENS);M.add(n,R.ColliderDesc.ball(P.r),[0,-P.L,0],I,{m:P.m,mu:.3,e:.6});M.hinge(n,Q.rot(q,K.Z));if(P.trig){n.body.setBodyType(R.RigidBodyType.Fixed,false);n.held=true}return 1}
   case'newton':{const w=P.n*P.r+.35;n.bobs=[];const ax=Q.rot(q,K.Z),up=Math.min(P.up,P.n-1);for(let i=0;i<P.n;i++){const x=(i-(P.n-1)/2)*(P.r*2+.003),piv=V.add(p.pos,Q.rot(q,[x,0,0])),a=i<up?-P.a0*D2R:0,bq=Q.mul(q,Q.ax(K.Z,a)),b=M.w.createRigidBody(R.RigidBodyDesc.dynamic().setTranslation(...piv).setRotation(q4(bq)).setCanSleep(false).setAngularDamping(0).setCcdEnabled(true));
      M.col(R.ColliderDesc.ball(P.r).setTranslation(0,-P.L,0),b,{m:1,mu:0,e:0,g:grp(G.MECH,G.BALL|G.PROP)});const anc=M.w.createRigidBody(R.RigidBodyDesc.fixed().setTranslation(...piv).setRotation(q4(bq)));const j=M.w.createImpulseJoint(R.JointData.revolute({x:0,y:0,z:0},{x:0,y:0,z:0},{x:0,y:0,z:1}),anc,b,true);n.bobs.push({b,x,w:0})}n.nax=ax;return 1}
   case'hydr':{const mx=Math.max(P.r1,P.r2);M.box(n,[0,-.2,0],[P.gap/2+mx+.1,.15,mx+.1],{mu:.5});M.w.removeRigidBody;const A1=P.r1*P.r1,A2=P.r2*P.r2,d=P.trav,s2=Math.min(d,d*A1/A2),s1=Math.min(d,s2*A2/A1),mkP=(x,r,y)=>{const b=M.w.createRigidBody(R.RigidBodyDesc.dynamic().setTranslation(...V.add(p.pos,Q.rot(q,[x,y,0]))).setRotation(q4(q)).setCanSleep(false).setLinearDamping(.6).lockRotations()),c=M.col(R.ColliderDesc.cylinder(.06,r),b,{m:.3,mu:.6,e:0,g:grp(G.MECH,G.BALL|G.PROP|G.MECH|G.SENS)});return[b,c]};
     // 左活塞起始在最高，右活塞在最低
     const[a,ca]=mkP(-P.gap/2,P.r1,.2+s1),[b,cb]=mkP(P.gap/2,P.r2,.2),ax=Q.rot(q,Y),jo=(body,x,y,lo,hi)=>{const j=M.w.createImpulseJoint(R.JointData.prismatic(v3(V.add(p.pos,Q.rot(q,[x,y,0]))),{x:0,y:0,z:0},v3(Y)),M.ground,body,true);j.setLimits(lo,hi);return j};
     // 導軌只允許沿軸向移動
     const g=M.w.createRigidBody(R.RigidBodyDesc.fixed().setTranslation(...p.pos).setRotation(q4(q))),J=(body,x,y,lo,hi)=>{const j=M.w.createImpulseJoint(R.JointData.prismatic({x,y,z:0},{x:0,y:0,z:0},v3(Y)),g,body,true);j.setLimits(lo,hi)};J(a,-P.gap/2,.2+s1,-s1,.001);J(b,P.gap/2,.2,-.001,s2);
     n.p1=a;n.p2=b;n.c1=ca;n.c2=cb;const h={a,b,ax,A1,A2,err:0,lam:0};M.hyd.push(h);n.h=h;return 1}
  }return 0},
 info(M,n,o,f){const p=n.part,P=p.p,A=()=>o.push(['電流',f(Math.abs(n.I||0))+' A']);
  switch(p.t){
   case'psu':case'batt':if(p.t==='psu')o.push(['開關',n.on?'開':'關']);o.push(['電壓',f(P.V,1)+' V']);A();o.push(['狀態',n.short?'短路！中間沒有電器':Math.abs(n.I)>.01?'電流流通中':'電路沒有接通']);return 1;
   case'lamp':case'buzz':A();o.push(['兩端電壓',f(Math.abs((n.I||0)*P.R),1)+' V'],['功率',f((n.I||0)**2*P.R,1)+' W'],['狀態',M.btn[p.id].on?(p.t==='lamp'?'發光中':'發聲中'):'沒有通電']);return 1;
   case'sw':case'cont':o.push(['開關',n.on?'接通':'斷開']);A();return 1;
   case'fan':o.push(['狀態',n.on?'轉動中':'停止']);return 1;
   case'tank':o.push(['液體密度',P.rho+' kg/格³'],['水裡的物體',(n.inw||0)+' 個'],['浮力合計',f(n.Fb||0,1)+' N']);return 1;
   case'pend':{const T=TAU*Math.sqrt(P.L/Math.max(.01,M.env.g));o.push(['擺長',f(P.L)+' 格'],['理論週期（小角度）',f(T)+' 秒'],['角速度',f(V.len(K.av(n.body.angvel())))+' rad/s']);return 1}
   case'newton':o.push(['球數',P.n],['拉起',Math.min(P.up,P.n-1)+' 顆']);return 1;
   case'laser':o.push(['狀態',n.on?'發光中':'關閉'],['反射次數',Math.max(0,(n.path?.length||2)-2)]);return 1;
   case'lsen':o.push(['光線',n.lit?'照到了':'沒有照到'],['狀態',M.btn[p.id].on?'已觸發':'未觸發']);return 1;
   case'lift':o.push(['目前高度',f(p.pos[1]+n.s)+' 格'],['終點高度',f(p.pos[1]+P.up)+' 格']);return 1;
   case'hydr':{const w=c=>{let m=0;const seen=new Set();M.w.contactPairsWith(c,k=>{const b=k.parent();if(b&&b.isDynamic()&&!seen.has(b.handle)&&b.translation().y>c.translation().y){seen.add(b.handle);m+=b.mass()}});return m*M.env.g},a=w(n.c1),b=w(n.c2);o.push(['面積比（右：左）',f(P.r2**2/P.r1**2,1)+' : 1'],['左邊重力',f(a,1)+' N'],['右邊重力',f(b,1)+' N'],['左壓力 F/A',f(a/(Math.PI*P.r1**2),1)],['右壓力 F/A',f(b/(Math.PI*P.r2**2),1)]);return 1}
  }return 0},
 methods:{
  // ---------- 電路：節點電壓法 ----------
  initElec(){for(const id in this.n){const n=this.n[id];if(n.mot>2)this.elec.push({n,k:n.mot===3?'G':'R',r:n.mot===3?1:8});if(n.part.t==='emag'&&n.part.p.on===3)this.elec.push({n,k:'R',r:8})}
   this.elec=this.elec.filter(e=>!e.n.dead);const at=new Map(),pa=[];const f=i=>pa[i]===i?i:pa[i]=f(pa[i]);this.elec.forEach((e,i)=>{at.set(e.n.part.id,i);e.t=[pa.length,pa.length+1];pa.push(pa.length,pa.length+1)});
   this.wv=[];for(const w of this.wires){const[a,ta,b,tb]=w.p.ends,i=at.get(a),j=at.get(b);if(i===undefined||j===undefined)continue;const u=this.elec[i].t[ta],v=this.elec[j].t[tb];this.wv.push({w,a:this.elec[i],ta,b:this.elec[j],tb,I:0});pa[f(u)]=f(v)}
   const no=new Map();for(const e of this.elec){e.nd=e.t.map(x=>{const r=f(x);if(!no.has(r))no.set(r,no.size);return no.get(r)});e.wd=[0,1].map(t=>this.wv.some(w=>(w.a===e&&w.ta===t)||(w.b===e&&w.tb===t)))}this.nodes=no.size;this.et=0},
  solveElec(){const N=this.nodes;if(!this.elec.length)return;const A=Array.from({length:N},(_,i)=>{const r=new Float64Array(N+1);r[i]=1e-7;return r});
   for(const e of this.elec){let r=e.r,V0=0;if(e.k==='S')r=e.n.on?.02:1e9;if(e.k==='V'){V0=e.V;if(e.n.part.t==='psu'&&!e.n.on){V0=0;r=1e9}}if(e.k==='G'){const ax=this.axisW(e.n);V0=1.5*V.dot(K.av(e.n.body.angvel()),ax)}e.R=r;e.E=V0;const[a,b]=e.nd,g=1/r;if(a===b)continue;A[a][a]+=g;A[b][b]+=g;A[a][b]-=g;A[b][a]-=g;A[a][N]+=V0*g;A[b][N]-=V0*g}
   for(let i=0;i<N;i++){let m=i;for(let r=i+1;r<N;r++)if(Math.abs(A[r][i])>Math.abs(A[m][i]))m=r;[A[i],A[m]]=[A[m],A[i]];const d=A[i][i];if(Math.abs(d)<1e-14)continue;for(let r=0;r<N;r++){if(r===i)continue;const k=A[r][i]/d;if(k)for(let c=i;c<=N;c++)A[r][c]-=k*A[i][c]}}
   const U=A.map((r,i)=>Math.abs(r[i])<1e-14?0:r[N]/r[i]);
   for(const e of this.elec){const v=U[e.nd[0]]-U[e.nd[1]],src=e.k==='V'||e.k==='G';e.I=src?(e.E-v)/e.R:v/e.R;if(e.nd[0]===e.nd[1])e.I=src&&e.wd[0]?e.E/e.R:0;if(Math.abs(e.I)<1e-4)e.I=0;e.out=src?e.I:-e.I;e.n.I=e.I;if(e.k==='V')e.n.short=Math.abs(e.I)>10}
   for(const w of this.wv){const a=w.a.out*(w.ta?-1:1),b=-w.b.out*(w.tb?-1:1);w.I=Math.sign(a)===Math.sign(b)?Math.sign(a)*Math.min(Math.abs(a),Math.abs(b)):0;w.w._I=w.I}},
  elecGear(n,P){const I=n.I||0,ax=this.axisW(n),w=V.dot(K.av(n.body.angvel()),ax);if(n.mot===4){const s=Math.min(1.5,Math.abs(I)/.7);n.j.setMotorMaxForce(Math.max(3,P.tq*s));n.j.configureMotorVelocity(I?Math.sign(I)*P.rpm*s*TAU/60:0,P.tq*6)}
   else{n.j.setMotorMaxForce(Math.min(P.tq,Math.abs(I)*1.6+.02));n.j.configureMotorVelocity(0,P.tq*6)}},
  stepExtra(dt){if(!K)return;const{R,X,Y,av,aq,v3}=K;
   for(const id in this.n){const n=this.n[id];if(n.dead)continue;const p=n.part,P=p.p;
    switch(p.t){
     case'sw':{let m=0;const seen=new Set();this.w.intersectionPairsWith(n.sens,c=>{const o=c.parent();if(!o||seen.has(o.handle)||o.handle===n.body.handle)return;seen.add(o.handle);if(o.isDynamic())m+=o.mass()});const pr=m>=P.min-1e-6;if(pr&&!n.pr)this.ev.push(['btn',null]);n.pr=pr;n.on=P.md===2?!pr:P.md===1?n.on||pr:pr;break}
     case'cont':{const q=this.pose(n),qi=Q.inv(q.q);let on=false;for(const b of this.balls){if(!b.mat)continue;const l=Q.rot(qi,V.sub(av(b.body.translation()),q.p));if(Math.abs(l[0])<P.w/2+.05&&Math.abs(l[2])<P.w/2&&l[1]>0&&l[1]<b.r+.15)on=true}for(const b of this.props)if(b.n?.part.p.mat){const l=Q.rot(qi,V.sub(av(b.body.translation()),q.p));if(Math.abs(l[0])<P.w/2&&Math.abs(l[2])<P.w/2&&l[1]>0&&l[1]<b.h[1]+.1)on=true}if(on&&!n.on)this.ev.push(['btn',null]);n.on=on;break}
     case'lamp':case'buzz':{const b=this.btn[id],w=(n.I||0)**2*P.R;n.lum=Math.min(1.4,w/3.4);const on=n.lum>.03;if(on&&!b.on)this.ev.push(['lamp',null]);b.on=on;b.load=w;break}
     case'fan':{const on=P.on===1?Math.abs(n.I||0)>.05:this.sig(p);n.on=on;n.pw=P.on===1?Math.min(1.5,Math.abs(n.I||0)/.5):on?1:0;n.spin+=n.pw*dt*28;if(!on)break;const q=this.pose(n),d=Q.rot(q.q,X);for(const o of[...this.balls,...this.props]){const r=V.sub(av(o.body.translation()),q.p),x=V.dot(r,d);if(x<.05||x>P.len)continue;const s=V.len(V.sub(r,V.mul(d,x))),rr=o.r||Math.max(...o.h)/2;if(s>P.r+x*.12+rr*.5)continue;const f=P.F*n.pw*(1-x/P.len)*Math.min(4,(rr/.25)**2);o.body.applyImpulse(v3(V.mul(d,f*dt)),true)}break}
     case'pend':if(n.held&&this.sig(p)){n.held=false;n.body.setBodyType(R.RigidBodyType.Dynamic,true)}break;
     case'lift':{const on=this.sig(p);if(P.md===0){if(P.trig&&!on)break;if(n.tw>0)n.tw-=dt;else{n.s+=n.dirn*P.v*dt;if(n.s>=P.up){n.s=P.up;n.dirn=-1;n.tw=P.wait}if(n.s<=0){n.s=0;n.dirn=1;n.tw=P.wait}}}else{const up=P.md===1?(n.go=n.go||(on&&(P.trig||true))):on&&P.trig;n.s=Math.max(0,Math.min(P.up,n.s+(up?1:-1)*P.v*dt))}n.body.setNextKinematicTranslation(v3(V.add(p.pos,[0,n.s,0])));break}
     case'tank':{const q=this.pose(n),qi=Q.inv(q.q),top=P.h*P.lv;n.inw=0;n.Fb=0;for(const o of[...this.balls,...this.props]){const l=Q.rot(qi,V.sub(av(o.body.translation()),q.p)),r=o.r||o.h[1]/2;if(Math.abs(l[0])>P.w/2||Math.abs(l[2])>P.d/2||l[1]<-.2||l[1]-r>top){if(o.wet){o.wet=0;o.body.setLinearDamping(this.env.drag);o.fl=null}continue}
       const h=Math.max(0,Math.min(2*r,top-(l[1]-r))),vol=o.r?Math.PI*h*h*(r-h/3):o.h[0]*o.h[2]*h,f=P.rho*vol*this.env.g;n.inw++;n.Fb+=f;if(!o.wet){o.wet=1;o.body.setLinearDamping(1.8);if(V.len(av(o.body.linvel()))>2)this.ev.push(['splash',null])}o.body.applyImpulse({x:0,y:f*dt,z:0},true)}break}
     case'newton':this.newton(n,P);break;
     case'laser':n.on=this.sig(p);break}
   }
   if((this.et=(this.et+1)%4)===0){this.solveElec();this.lasers()}
  },
  // 牛頓擺：等質量彈性碰撞直接交換速度，避免多球接觸時能量散失
  newton(n,P){const B=n.bobs,ax=n.nax;for(const o of B)o.w=V.dot(K.av(o.b.angvel()),ax);const an=o=>{const q=K.aq(o.b.rotation()),d=Q.rot(q,[0,-1,0]),r=Q.rot(n.q0,[1,0,0]);return Math.asin(Math.max(-1,Math.min(1,V.dot(d,r))))};const a=B.map(an);let ch=false;for(let k=0;k<B.length;k++)for(let i=0;i<B.length-1;i++)if(a[i+1]-a[i]<.004&&B[i].w>B[i+1].w+1e-4){const t=B[i].w;B[i].w=B[i+1].w;B[i+1].w=t;ch=true}if(ch)for(const o of B){const w=V.mul(ax,o.w);o.b.setAngvel(K.v3(w),true);o.b.setLinvel(K.v3(V.cross(w,Q.rot(K.aq(o.b.rotation()),[0,-P.L,0]))),true)}
   if(ch&&Math.max(...B.map(o=>Math.abs(o.w)))>.4)this.ev.push(['hit',null,3,1,P.r])},
  lasers(){for(const id in this.n){const n=this.n[id];if(n.part.t==='lsen')n.hitNow=0}
   for(const id in this.n){const n=this.n[id];if(n.part.t!=='laser'||n.dead)continue;if(!n.on){n.path=null;continue}const q=this.pose(n);let d=Q.rot(q.q,[1,0,0]),o=V.add(q.p,V.mul(d,.42));n.path=[o];
    for(let i=0;i<10;i++){const h=this.w.castRayAndGetNormal(new K.R.Ray(K.v3(o),K.v3(d)),50,true,K.R.QueryFilterFlags.EXCLUDE_SENSORS,((0xffff<<16)|(0xffff&~256))>>>0);if(!h){n.path.push(V.add(o,V.mul(d,50)));break}const t=h.timeOfImpact??h.toi,e=V.add(o,V.mul(d,t));n.path.push(e);const m=this.owner.get(h.collider.handle),N=[h.normal.x,h.normal.y,h.normal.z];if(m?.part.t==='lsen')m.hitNow=1;if(m?.part.t!=='mirror')break;d=V.sub(d,V.mul(N,2*V.dot(d,N)));o=V.add(e,V.mul(d,.002))}}
   for(const id in this.n){const n=this.n[id],P=n.part.p;if(n.part.t!=='lsen'||n.dead)continue;n.lit=n.hitNow;const now=P.md?!n.lit:!!n.lit,b=this.btn[id];if(this.t<.1)continue;if(now&&!b.on)this.ev.push(['btn',null]);b.on=P.latch?b.on||now:now}},
 }};
