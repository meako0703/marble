import {bellL} from './parts.js';
// 支架判定、連接點、電路接頭：編輯器與物理共用
import {V,Q,rotQ,leverEnds,gearR,rampBoxes,trayBoxes} from './sim.js';
const FREE=new Set(['ball','box','domi','tray','rope','wire']);
export const isFree=p=>FREE.has(p.t)||(p.t==='mag'&&p.p.free);
// 每種零件的外框（零件座標）；機關只算固定的軸座部分
export function box3(p,full){const P=p.p,b=(x,y0,y1,z)=>[[-x,y0,-z],[x,y1,z]];
 switch(p.t){
  case'ball':return b(P.r,-P.r,P.r,P.r);case'box':return b(P.w/2,-P.w/2,P.w/2,P.w/2);
  case'disp':return b(P.r*2+.2,-.25,.7,P.r*2+.2);
  case'ramp':return b(P.L/2,-.12,P.rail?P.rh:.02,P.w/2+.06);
  case'curve':{const r=P.R+P.w/2+.06;return b(r,-P.drop-.12,P.rh,r)}
  case'funnel':return b(P.R+.08,-P.h/2-.05,P.h/2,P.R+.08);
  case'board':return b(P.L/2,-P.h/2,P.h/2,P.w/2);
  case'cup':return b(P.w/2,-.07,P.h,P.d/2);case'goal':return b(P.w/2,-.07,P.h,P.d/2);
  case'conv':return b(P.L/2+.16,-.2,P.cl?P.ch+.16:.2,P.w/2+.08);
  case'pad':return b(P.L/2,-.16,0,P.w/2);case'spring':return b(P.w/2,-.22,0,P.w/2);
  case'post':{const h=P.auto?Math.max(.2,p.pos[1]):P.h;return b(P.w/2,-h,0,P.w/2)}
  case'gantry':{const h=P.auto?Math.max(.2,p.pos[1]):P.h;return b(P.L/2,-h,P.w/2,.25)}
  case'beam':return b(P.L/2,-P.w/2,P.w/2,P.w/2);
  case'lever':if(full){const[a,c]=leverEnds(P),m=Math.max(-a,c);return Math.abs(P.a0)>45&&!P.axis?b(P.w/2,-m,m,P.w/2):b(m,-.3,.15,P.axis?m:P.w/2)}return b(.15,-.15,.15,P.axis?.15:P.w/2+.3);
  case'pulley':return[[-P.r,-P.r,-.2],[P.r,P.r+.35,.2]];
  case'tray':return b(P.w/2,-.07,P.H,P.d/2);
  case'gear':{const r=gearR(P)+(P.pad&&full?P.pl:0);return full?(P.pad?[[-r,-r,-P.th/2],[r,r,P.th/2+.82]]:b(r,-r,r,P.th/2)):b(.25,-.25,.25,P.th/2+.42)}
  case'bell':return b(bellL(P)/2,-.26,.035,P.w/2);
  case'wheel':return full?b(P.R,-P.R,P.R,P.w/2):b(.25,-.25,.25,P.w/2+.3);
  case'cam':{const r=P.R+P.lift;return full?b(r,-r,r,P.th/2):b(.25,-.25,.25,P.th/2+.42)}
  case'rack':return full?b(P.L/2,-.33,.05,.2):[[-P.L/2-P.lo,-.4,-.35],[P.L/2+P.hi,-.2,.2]];
  case'foll':return full?b(P.pw/2,0,P.L+.05,P.pd/2):[[-.2,P.L*.55-.15,-.4],[.2,P.L*.55+.15,.2]];
  case'coil':return b(P.w/2,-.1,full?P.L:.02,P.w/2);
  case'sling':return b(.3,-1.2,.5,P.w/2+.1);
  case'domi':return[[0,0,-P.w/2],[P.n*P.gap,P.h,P.w/2]];
  case'wall':return b(P.L/2,0,P.H,P.w/2);case'base':return b(P.w/2,-P.h,0,P.d/2);case'joint':return b(P.s/2,-P.s/2,P.s/2,P.th/2);
  case'btn':case'sw':case'cont':return b(P.w/2,-.12,.12,P.w/2);
  case'reed':return b(.35,-.1,.12,.2);case'gate':return b(.1,0,P.h,P.w/2+.1);
  case'mag':return b(P.L/2,-P.h/2,P.h/2,P.w/2);case'emag':return b(.35,-.42,.65,.35);
  case'batt':return b(.55,-.25,.3,.28);case'psu':return b(.6,-.35,.4,.35);case'motor':return[[-.32,-.38,-.5],[.32,.32,full?.62:.3]];case'lamp':return b(.28,-.3,.62,.28);case'buzz':return b(.3,-.15,.25,.3);
  case'fan':return b(.35,-P.r-.1,P.r+.1,P.r+.1);case'tank':return b(P.w/2,-.08,P.h,P.d/2);
  case'pend':return full?b(P.r,-P.L-P.r,.1,P.r):b(.2,-.15,.35,.3);
  case'newton':{const w=P.n*P.r+.6;return b(w,-P.L-P.r-.35,.1,.7)}
  case'laser':return b(.4,-.2,.2,.2);case'mirror':return b(P.w/2,-P.h/2,P.h/2,.06);case'lsen':return b(.3,-.3,.3,.12);
  case'hydr':return b(P.gap/2+Math.max(P.r1,P.r2)+.12,-.35,P.trav+.3,Math.max(P.r1,P.r2)+.12);
  case'lift':return b(P.w/2,-.12,.02,P.d/2)}
 return b(.2,-.2,.2,.2)}
export const corners=(p,full)=>{const[a,b]=box3(p,full),q=rotQ(p.rot),o=[];for(let i=0;i<8;i++)o.push(V.add(p.pos,Q.rot(q,[i&1?b[0]:a[0],i&2?b[1]:a[1],i&4?b[2]:a[2]])));return o};
export const bottom=(p,full)=>Math.min(...corners(p,full).map(c=>c[1]));
// 零件最低會碰到的高度：把轉動一圈、滑動行程和裝在上面的零件都算進去
export function lowest(p,parts=[]){const P=p.p,kid=parts.filter(q=>q.host===p.id&&q!==p),q=rotQ(p.rot);if(p.t==='rope'||p.t==='wire'||p.t==='joint')return 9;
 if(p.t==='gear'||p.t==='cam'||p.t==='wheel'||p.t==='pulley'||p.t==='ball'){const ax=Q.rot(q,[0,0,1]),t=p.t==='pulley'?.1:p.t==='ball'?0:(P.th||P.w)/2;let r=p.t==='gear'?gearR(P)+(P.pad?P.pl:0):p.t==='wheel'?P.R:p.t==='cam'?P.R+P.lift:P.r,a=-t,b=t;if(p.t==='ball')return p.pos[1]-P.r;
  const all=[],go=x=>{for(const k of parts)if(k.host===x.id&&k!==x&&!all.includes(k)){all.push(k);go(k)}};if(p.t!=='pulley')go(p);for(const k of all){if(k.t==='rope'||k.t==='wire')continue;const c=k.t==='gear'||k.t==='cam'?null:corners(k,true);if(!c){const d=V.sub(k.pos,p.pos),z=V.dot(d,ax);r=Math.max(r,V.len(V.sub(d,V.mul(ax,z)))+(k.t==='gear'?gearR(k.p)+(k.p.pad?k.p.pl:0):k.p.R+k.p.lift));a=Math.min(a,z-k.p.th/2);b=Math.max(b,z+k.p.th/2)}else for(const w of c){const d=V.sub(w,p.pos),z=V.dot(d,ax);r=Math.max(r,V.len(V.sub(d,V.mul(ax,z))));a=Math.min(a,z);b=Math.max(b,z)}}
  return p.pos[1]-r*Math.sqrt(Math.max(0,1-ax[1]**2))+Math.min(a*ax[1],b*ax[1])}
 let l;if(p.t==='post'||p.t==='gantry')l=P.auto?9:p.pos[1]-P.h;else if(p.t==='rack')l=Math.min(...[-P.L/2-P.lo,P.L/2+P.hi].flatMap(x=>[-.4,.05].map(y=>V.add(p.pos,Q.rot(q,[x,y,0]))[1])));
 else if(p.t==='conv'){const r=.16+(P.cl?P.ch:0);l=Math.min(...[-1,1].map(s=>V.add(p.pos,Q.rot(q,[s*P.L/2,0,0]))[1]))-r}
 else if(p.t==='pend')l=p.pos[1]-P.L-P.r;else if(p.t==='lever'){l=1e9;for(const b of solid(p)){const k=b.r||[0,0,0,1],c=b.r?Q.rot(b.r,b.c):b.c;for(let i=0;i<8;i++)l=Math.min(l,V.add(p.pos,Q.rot(q,V.add(c,Q.rot(k,[i&1?b.h[0]:-b.h[0],i&2?b.h[1]:-b.h[1],i&4?b.h[2]:-b.h[2]]))))[1])}}
 else if(p.t==='domi')l=p.pos[1];else l=bottom(p,true);
 for(const k of kid)l=Math.min(l,lowest(k,parts));return l}
function obb(p){const[a,b]=box3(p),q=rotQ(p.rot);return{c:V.add(p.pos,Q.rot(q,V.mul(V.add(a,b),.5))),h:V.mul(V.sub(b,a),.5),x:[[1,0,0],[0,1,0],[0,0,1]].map(v=>Q.rot(q,v))}}
function near(A,B,gap){const d=V.sub(B.c,A.c),t=[...A.x,...B.x];for(const a of A.x)for(const b of B.x){const c=V.cross(a,b);if(V.len(c)>1e-3)t.push(V.norm(c))}
 for(const n of t){const r=o=>o.x.reduce((s,x,i)=>s+Math.abs(V.dot(x,n))*o.h[i],0);if(Math.abs(V.dot(d,n))>r(A)+r(B)+gap)return false}return true}
export const RACK=new Set(['wall']); // 有圓孔的支架
export const PITCH=.5; // 圓孔間距
// ---------- 洞洞牆 ----------
const wallN=p=>[2*Math.max(1,Math.floor(p.p.L/2/PITCH+.01)),Math.max(1,Math.floor(p.p.H/PITCH+.01))];
export const wallHole=(r,x,y)=>{const[n,m]=wallN(r),c=(v,k)=>Math.max(0,Math.min(k-1,Math.round(v)));return[(c(x/PITCH+(n-1)/2,n)-(n-1)/2)*PITCH,(c(y/PITCH-.5,m)+.5)*PITCH,0]};
export const pinY=p=>p.t==='foll'?p.p.L*.55:0;
export const onWall=p=>p.p.sup===2&&Array.isArray(p.p.wn);
const kidsOf=(parts,p)=>{const o=[],go=x=>{for(const k of parts)if(k.host===x.id&&!o.includes(k)&&k!==p){o.push(k);go(k)}};go(p);return o};
// 牆上結合軸的末端（世界座標），掛好時會剛好落在圓孔口
const pinEnd=p=>V.add(p.pos,Q.rot(rotQ(p.rot),V.add([0,pinY(p),0],V.mul(p.p.wn,p.p.wd))));
// 所有機關的中心都對齊在離牆 1.15 格的同一個平面，球才會一路接得上
export const PLANE=1.15,ZP=1.3;
export function wallPlug(p,r){if(!onWall(p))return false;if(p.lock||p.p.fx)return true;const l=Q.rot(Q.inv(rotQ(r.rot)),V.sub(pinEnd(p),r.pos)),h=wallHole(r,l[0],l[1]);return Math.abs(Math.abs(l[2])-r.p.w/2)<.05&&Math.hypot(l[0]-h[0],l[1]-h[1])<.05}
// 算出零件掛在牆上某個圓孔時的位置。side：1 正面、-1 背面
export function hangAt(parts,p,r,h,side,rot=p.rot){const q=rotQ(rot),n=V.mul(Q.rot(rotQ(r.rot),[0,0,1]),side),at={...p,rot},d=Q.mul(q,Q.inv(rotQ(p.rot)));let ext=0;
 for(const c of[...corners(at),...corners(at,true)])ext=Math.max(ext,-V.dot(V.sub(c,p.pos),n));for(const k of kidsOf(parts,p))if(k.t!=='rope'&&k.t!=='wire')for(const c of corners(k,true))ext=Math.max(ext,-V.dot(Q.rot(d,V.sub(c,p.pos)),n));
 const lead=p.t==='curve'?-V.dot(Q.rot(q,[p.p.R,0,0]),n):0; // 彎道以入口對齊球的平面
 const wd=Math.max(ext+.03,PLANE+lead)+(p.p.off||0),face=V.add(r.pos,Q.rot(rotQ(r.rot),[h[0],h[1],side*r.p.w/2])),R=v=>+v.toFixed(3);return{pos:V.sub(V.add(face,V.mul(n,wd)),Q.rot(q,[0,pinY(p),0])).map(R),rot,wn:Q.rot(Q.inv(q),V.mul(n,-1)).map(v=>+v.toFixed(5)),wd:+wd.toFixed(4),face}}
// 內建範例用：直接把零件掛到牆的第 (x,y) 個位置
export function hung(r,p,x,y){const o=hangAt([],p,r,wallHole(r,x,y),1);p.pos=o.pos;p.p.sup=2;p.p.wn=o.wn;p.p.wd=o.wd;p.p.ws=1;p.p.stand=0;return p}
// 關卡固定零件：掛在指定的精確位置
export function fixed(r,p){const o=hangAt([],p,r,[p.pos[0],p.pos[1]+pinY(p),0],1);p.pos=o.pos;Object.assign(p.p,{sup:2,wn:o.wn,wd:o.wd,ws:1,fx:1});if(p.p.stand)p.p.stand=0;return p}
// 支架圓孔位置（零件座標，孔的方向是前後 Z）
export function holes(p){const P=p.p,o=[];if(p.t==='post'){const h=P.auto?Math.max(.2,p.pos[1]):P.h;for(let y=.25;y<h-.3;y+=PITCH)o.push([0,-y,0])}
 else if(p.t==='wall'){const[n,m]=wallN(p);for(let j=0;j<m;j++)for(let i=0;i<n;i++)o.push([(i-(n-1)/2)*PITCH,(j+.5)*PITCH,0])}
 else if(p.t==='beam'){const n=Math.max(1,Math.floor((P.L-.1)/PITCH));for(let i=0;i<n;i++)o.push([(i-(n-1)/2)*PITCH,0,0])}
 else if(p.t==='gantry'){const n=Math.floor((P.L-P.w*2-.1)/PITCH),h=P.auto?Math.max(.2,p.pos[1]):P.h;for(let i=0;i<n;i++)o.push([(i-(n-1)/2)*PITCH,0,0]);for(const s of[-1,1])for(let y=1;y<h-.3;y+=PITCH)o.push([s*(P.L/2-P.w/2),-y,0])}return o}
// 底座插槽（零件座標）：和圓孔同樣是 0.5 格間距
export function sockets(p){const f=(L,m)=>{const n=2*Math.floor(L/2/PITCH-.01);if(n<2||L<m)return[0];return Array.from({length:n},(_,i)=>(i-(n-1)/2)*PITCH)},o=[];for(const z of f(p.p.d,1.45))for(const x of f(p.p.w,.9))o.push([x,0,z]);return o}
const zOf=p=>Q.rot(rotQ(p.rot),[0,0,1]),wOf=(p,o)=>V.add(p.pos,Q.rot(rotQ(p.rot),o));
// 結合鍵有沒有準確插進支架的某個圓孔；有就回傳孔的位置
export function plugged(j,r){const az=zOf(r);if(Math.abs(V.dot(az,zOf(j)))<.995)return null;const jl=r.t==='wall'&&Q.rot(Q.inv(rotQ(r.rot)),V.sub(j.pos,r.pos));for(const h of jl?[wallHole(r,jl[0],jl[1])]:holes(r)){const w=wOf(r,h),d=V.sub(j.pos,w),a=V.dot(d,az);if(V.len(V.sub(d,V.mul(az,a)))<.05&&Math.abs(Math.abs(a)-r.p.w/2-j.p.th/2)<.05)return w}return null}
// 兩個零件之間的接合點
export function link(a,b){if(b.t==='joint'&&a.t!=='joint')[a,b]=[b,a];if(a.t==='joint')return RACK.has(b.t)?plugged(a,b)&&a.pos:null;
 if(b.t==='base')[a,b]=[b,a];if(a.t==='base')return(b.t==='post'||b.t==='gantry')&&near(obb(a),obb(b),.06)?[b.pos[0],a.pos[1],b.pos[2]]:null;
 if(RACK.has(b.t))[a,b]=[b,a];if(a.t==='wall')return!b.host&&wallPlug(b,a)?pinEnd(b):null;if(onWall(b))return null;if(RACK.has(a.t)&&b.p.sup===2&&!RACK.has(b.t)&&!b.host&&near(obb(a),axle(b),.06))return b.pos;return null}
export const linksOf=(parts,p)=>{const o=[];for(const q of parts){if(q===p||q.t==='rope'||q.t==='wire'||isFree(q))continue;const w=link(p,q);if(w)o.push({q,w})}return o};
export function assembly(parts,p){const seen=new Set([p]),st=[p];while(st.length)for(const l of linksOf(parts,st.pop()))if(!seen.has(l.q)){seen.add(l.q);st.push(l.q)}return[...seen]}
const REST=new Set(['wall','base','post','gantry','beam','board','ramp','cup','goal','conv','curve','funnel','pad','spring','btn','sw','cont','reed','mag','batt','psu','motor','tank','lamp','coil','lift','emag','hydr','fan','bell']);
// 結合軸：從零件背面伸出去的短軸
const axle=p=>{const[a]=box3(p),q=rotQ(p.rot),z=a[2]-.16,o=p.t==='pulley'||p.t==='pend'?[[0,p.t==='pulley'?p.p.r*.6:0,z],[.1,p.p.r*.4+.25,.3]]:p.t==='emag'?[[0,.5,0],[.1,.25,.1]]:p.t==='foll'?[[0,p.p.L*.55,z],[.1,.1,.2]]:p.t==='rack'?[[0,-.3,z],[p.p.L/2,.1,.2]]:[[0,0,z],[.1,.1,.22]];return{c:V.add(p.pos,Q.rot(q,o[0])),h:o[1],x:[[1,0,0],[0,1,0],[0,0,1]].map(v=>Q.rot(q,v))}};
// sup：0 直接擺放（下面要有東西撐著）、1 附底座支架、2 結合軸插進支架圓孔；沒有 sup 的舊資料視為已固定
export function unsupported(parts){const L=parts.filter(p=>!isFree(p)),by=new Map(parts.map(p=>[p.id,p])),ok=new Set(),q=[],put=p=>{if(!ok.has(p.id)){ok.add(p.id);q.push(p)}},ob=new Map(L.map(p=>[p.id,obb(p)])),ax=new Map(L.filter(p=>p.p.sup===2).map(p=>[p.id,axle(p)])),lo=new Map(L.map(p=>[p.id,bottom(p)])),stand=p=>p.t==='post'||p.t==='gantry';
 for(const p of L){if(by.has(p.host))continue;const P=p.p;if(P.sup===undefined||P.sup===1||(p.t==='lever'&&P.stand)||p.t==='newton'&&lo.get(p.id)<=.3||(!stand(p)&&P.sup!==2&&lo.get(p.id)<=.16))put(p)}
 while(q.length){const a=q.pop(),A=ob.get(a.id);for(const p of L){if(ok.has(p.id))continue;if(p.host===a.id){put(p);continue}if(by.has(p.host))continue;
   if(p.t==='joint'){if((RACK.has(a.t)&&plugged(p,a))||(!RACK.has(a.t)&&REST.has(a.t)&&near(A,ob.get(p.id),.05)&&A.c[1]<p.pos[1]))put(p);continue}
   if(a.t==='joint'){if(RACK.has(p.t)&&plugged(a,p))put(p);continue}
   if(p.p.sup===2&&(a.t==='wall'||onWall(p))){if(a.t==='wall'&&wallPlug(p,a))put(p);continue}
   if(p.p.sup===2){if(RACK.has(a.t)&&near(A,ax.get(p.id),.06))put(p);continue}
   if(stand(p)){if(a.t==='base'&&near(A,ob.get(p.id),.06))put(p);continue}
   if(REST.has(a.t)&&near(A,ob.get(p.id),.07)&&Math.max(...corners(a).map(c=>c[1]))>=lo.get(p.id)-.1&&(!RACK.has(a.t)||Math.max(...corners(a).map(c=>c[1]))<=lo.get(p.id)+.12)&&A.c[1]<ob.get(p.id).c[1]+.05)put(p)}}
 const out=new Set();for(const p of L)if(!ok.has(p.id)&&!by.has(p.host))out.add(p.id);return out}
// 舊作品與內建關卡：自動判斷每個零件原本靠什麼固定
export function migrate(parts){const need=parts.filter(p=>!isFree(p)&&p.p.sup===undefined);if(!need.length)return parts;const R=parts.filter(p=>RACK.has(p.t)&&p.t!=='wall');
 for(const p of need){if(p.t==='post'||p.t==='gantry')p.p.sup=1;else if(!p.host&&!RACK.has(p.t)&&!(p.t==='lever'&&p.p.stand)&&bottom(p)>.16&&R.some(r=>near(obb(r),axle(p),.22)&&['gear','cam','wheel','pulley','pend','foll','rack','emag','lever'].includes(p.t)))p.p.sup=2;else p.p.sup=0}
 for(let i=0;i<2;i++)for(const id of unsupported(parts)){const p=parts.find(x=>x.id===id);if(p&&need.includes(p))p.p.sup=1}return parts}
// 支架腳的位置：回傳 [頂點, 地面點]
const BACK=new Set(['gear','cam','wheel','pulley','pend','foll','rack','emag','mirror','lsen','laser','lever']);
export function legs(p){if(p.t==='post'||p.t==='joint')return[];const[a,b]=box3(p),q=rotQ(p.rot),W=v=>V.add(p.pos,Q.rot(q,v)),o=[];
 if(p.t==='mirror'||p.t==='lsen'||p.t==='laser')return[{t:V.add(p.pos,[0,0,-.5]),j:[...p.pos]}];
 if(BACK.has(p.t)){const z=p.t==='emag'?-.6:p.t==='mirror'||p.t==='lsen'?-.1:p.t==='laser'?0:a[2]-.02,y=p.t==='foll'?(a[1]+b[1])/2:p.t==='emag'?.45:p.t==='pulley'?0:0,xs=p.t==='rack'?[a[0]+.2,b[0]-.2]:[0];return xs.map(x=>({t:W([x,p.t==='rack'?-.3:y,z]),j:W([x,p.t==='rack'?-.3:y,0])}))}
 const w=b[0]-a[0],d=b[2]-a[2],y=p.t==='curve'?null:a[1];
 if(p.t==='curve'){const P=p.p,n=Math.max(2,Math.min(8,Math.round(P.ang/120)+1)),s=P.dir?-1:1;for(let i=0;i<n;i++){const t=P.ang*(i/(n-1)*.96+.02),A=s*t*Math.PI/180,r=P.R+P.w/2+.1;o.push({t:W([Math.cos(A)*r,-P.drop*t/P.ang-.05,-Math.sin(A)*r])})}return o}
 if(p.t==='funnel'){for(let i=0;i<3;i++){const A=i*2.094+.5;o.push({t:W([Math.cos(A)*b[0],p.p.h/2-.05,Math.sin(A)*b[0]])})}return o}
 if(w<.9&&d<.9){o.push({t:W([0,y,0])});return o}
 for(const x of w<.9?[0]:[a[0]+Math.min(.3,w*.12),b[0]-Math.min(.3,w*.12)])for(const z of d<.7?[0]:[a[2]+.04,b[2]-.04])o.push({t:W([x,y,z])});return o}
// 繩索可以綁的點（零件座標）
export function anchors(p){const P=p.p,row=(L,y=0)=>{const n=Math.max(2,Math.min(9,Math.round(L/.6)+1)),o=[];for(let i=0;i<n;i++)o.push([-L/2+.12+(L-.24)*i/(n-1),y,0]);return o};
 switch(p.t){case'pulley':return[[0,0,0]];case'tray':return[[0,P.H,0]];case'wall':return row(P.L,P.H-.25);case'gantry':return row(P.L,-P.w/2);case'beam':return row(P.L);case'board':return row(P.L,P.h/2);case'ramp':return row(P.L);case'post':return[[0,0,0]];
  case'lever':{const[a,b]=leverEnds(P),t=P.a0*Math.PI/180;return[a+.12,b-.12,(a+b)/2].filter(x=>Math.abs(x)>.2).map(x=>P.axis?[Math.cos(t)*x,.06,-Math.sin(t)*x]:[Math.cos(t)*x,Math.sin(t)*x,0])}
  case'rack':return[[-P.L/2,-.12,0],[P.L/2,-.12,0]];case'gear':return[[gearR(P)*.8,0,P.th/2]];case'cup':return[[0,0,0],[-P.w/2,P.h,0],[P.w/2,P.h,0]];case'coil':return[[0,P.L,0]];case'foll':return[[0,P.L,0]];case'gate':return[[0,P.h,0]];case'pend':return[[0,-P.L,0]];
  case'domi':case'rope':case'wire':case'conv':case'curve':case'btn':case'goal':case'newton':case'disp':return[];default:return[[0,0,0]]}}
// 電路接頭：每個電器兩個
export function terms(p){const P=p.p;switch(p.t){case'batt':return[[.62,.05,0],[-.62,.05,0]];case'psu':return[[.32,-.12,.4],[.08,-.12,.4]];case'motor':return P.pw?[]:[[.38,-.2,-.25],[-.38,-.2,-.25]];case'sw':case'cont':return[[P.w/2+.14,0,P.w/2-.1],[-P.w/2-.14,0,P.w/2-.1]];case'lamp':return[[.3,-.2,.12],[-.3,-.2,.12]];case'buzz':return[[.34,-.05,.1],[-.34,-.05,.1]];
 case'gear':return P.mot>2?[[.3,-.3,-P.th/2-.35],[-.3,-.3,-P.th/2-.35]]:[];case'emag':return P.on===3?[[.4,.4,.15],[-.4,.4,.15]]:[];case'fan':return P.on===1?[[-.3,-P.r-.05,.2],[-.3,-P.r-.05,-.2]]:[]}return[]}

// ---------- 實體與重疊 ----------
// 零件的實心方塊（零件座標）：[中心, 半長, 繞 Z 或 Y 的角度]
export function solid(p){const P=p.p,B=(c,h,q)=>({c,h,q}),bb=()=>{const[a,b]=box3(p,true);return[B(V.mul(V.add(a,b),.5),V.mul(V.sub(b,a),.5))]},disc=(r,z,c=[0,0,0])=>[0,1,2,3].map(i=>B(c,[r*.93,r*.36,z],Q.ax([0,0,1],i*Math.PI/4)));
 switch(p.t){case'ramp':return rampBoxes(P).map(b=>B(b[0],b[1]));case'cup':case'goal':case'tank':return trayBoxes(P.w,P.d,P.h,P.open||0).map(b=>B(b[0],b[1]));case'tray':return trayBoxes(P.w,P.d,P.rim,P.open).map(b=>B(b[0],b[1]));
  case'gear':return P.pad?[...disc(gearR(P),P.th/2),...disc(gearR(P)+P.pl,.4,[0,0,P.th/2+.42])]:disc(gearR(P),P.th/2);case'cam':return disc(P.R,P.th/2);case'wheel':return disc(P.R,P.w/2);case'pulley':return disc(P.r,.1);
  case'gantry':{const h=P.auto?Math.max(.2,p.pos[1]):P.h,w=P.w/2;return[B([0,0,0],[P.L/2,w,w]),...[-1,1].map(s=>B([s*(P.L/2-w),-h/2,0],[w,h/2,w]))]}
  case'curve':{const n=Math.max(4,Math.ceil(P.ang/30)),o=[],s=P.dir?-1:1;for(let i=0;i<n;i++){const t=(i+.5)/n,a=s*P.ang*t*Math.PI/180,l=P.R*P.ang*Math.PI/180/n;o.push(B([Math.cos(a)*P.R,-P.drop*t,-Math.sin(a)*P.R],[P.w/2,.1,l/2],Q.ax([0,1,0],a)))}return o}
  case'funnel':{const o=[];for(let i=0;i<8;i++){const a=i*Math.PI/4,m=(P.R+P.r)/2;o.push(B([Math.cos(a)*m,0,-Math.sin(a)*m],[.06,P.h/2*.9,m*.36],Q.mul(Q.ax([0,1,0],a),Q.ax([0,0,1],-Math.atan2(P.R-P.r,P.h)))))}return o}
  case'lever':{const[a,b]=leverEnds(P);return[B([0,0,0],[.1,.1,P.w/2]),{c:P.axis?[(a+b)/2,.06,0]:[(a+b)/2,.06,0],h:[P.L/2,.06,P.w/2],q:null,r:P.axis?Q.ax([0,1,0],P.a0*Math.PI/180):Q.ax([0,0,1],P.a0*Math.PI/180)}]}
  case'domi':case'rope':case'wire':return[];
  case'newton':return[];case'pend':{const a=P.a0*Math.PI/180;return[B([Math.sin(a)*P.L,-Math.cos(a)*P.L,0],[P.r*.75,P.r*.75,P.r*.75])]}
  case'conv':return[B([0,0,0],[P.L/2+.1,.16,P.w/2])];case'ball':return[B([0,0,0],[P.r*.72,P.r*.72,P.r*.72])];case'rack':return[B([0,-.12,0],[P.L/2,.08,.12])];case'foll':return[B([0,P.L*.6,0],[.05,P.L*.4,.05]),B([0,P.L,0],[P.pw/2,.05,P.pd/2])];
  case'hydr':return[B([0,-.2,0],[P.gap/2+Math.max(P.r1,P.r2)+.1,.14,Math.max(P.r1,P.r2)+.1])];
  case'joint':return[B([0,0,0],[P.s/2,P.s/2,P.th/2])];
  case'sling':return[B([0,-.4,0],[.06,.7,.06])];case'fan':case'emag':default:return bb()}}
const wb=p=>{const q=rotQ(p.rot);return solid(p).map(b=>{let c=b.c,k=b.q||[0,0,0,1];if(b.r){c=Q.rot(b.r,c);k=b.r}const Z=Q.mul(q,k);return{c:V.add(p.pos,Q.rot(q,c)),h:b.h,x:[[1,0,0],[0,1,0],[0,0,1]].map(v=>Q.rot(Z,v))}})};
const pair=(a,b,...t)=>t.some(([x,y])=>(a.t===x&&b.t===y)||(a.t===y&&b.t===x));
export function clash(parts,p,tol=.035){const A=wb(p);if(!A.length)return null;const by=new Map(parts.map(q=>[q.id,q])),root=q=>{let n=0;while(by.has(q.host)&&n++<20)q=by.get(q.host);return q.id},rp=root(p);
 for(const q of parts){if(q===p||q.id===p.id||root(q)===rp)continue;if(pair(p,q,['gear','gear'],['gear','rack'],['cam','foll'],['post','base'],['gantry','base'],['post','gantry'],['joint','post'],['joint','gantry'],['joint','beam'],['joint','base'],['joint','wall'],['btn','goal'],['btn','cup'],['sw','goal'],['sw','cup'],['base','base']))continue;if((p.p.sup===2&&RACK.has(q.t)&&q.t!=='wall')||(q.p.sup===2&&RACK.has(p.t)&&p.t!=='wall'))continue;
  for(const b of wb(q))for(const a of A)if(near(a,b,-tol))return q}return null}
