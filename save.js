// 6 碼存檔：作品存在雲端（或這個瀏覽器），用 6 個數字叫回
import {SAVE_URL} from './config.js';
const KEY='marble-codes',MAX=200000;
const wait=(p,ms)=>Promise.race([p,new Promise((_,r)=>setTimeout(()=>r(new Error('timeout')),ms))]);
const local=()=>{try{return JSON.parse(localStorage.getItem(KEY))||{}}catch{return{}}};
const keep=(code,g,p)=>{try{const o=local();o[code]={g,p,t:Date.now()};const k=Object.keys(o).sort((a,b)=>o[b].t-o[a].t);for(const x of k.slice(60))delete o[x];localStorage.setItem(KEY,JSON.stringify(o));return true}catch{return false}};
const rnd=()=>{const a=new Uint32Array(1);crypto.getRandomValues(a);return String(100000+a[0]%900000)};
let dbp;const db=()=>dbp??=window.claude?.use?window.claude.use('db').catch(()=>null):Promise.resolve(null);
if(!SAVE_URL)db();
// 傳回 {code,cloud}；cloud 為 true 時換裝置也能用
export async function put(g,parts){const p=JSON.stringify(parts);if(p.length>MAX)throw new Error('big');
 if(SAVE_URL)try{const r=await wait(fetch(SAVE_URL,{method:'POST',body:JSON.stringify({g,p})}).then(r=>r.json()),20000);if(/^\d{6}$/.test(r.code)){keep(r.code,g,p);return{code:r.code,cloud:true}}}catch(e){console.warn(e)}
 else try{const d=await wait(db(),8000);if(d)for(let i=0;i<8;i++){const code=rnd(),ref=d.doc('works/'+code);if((await wait(ref.get(),10000)).exists)continue;await wait(ref.set({g,p,t:Date.now()}),10000);keep(code,g,p);return{code,cloud:true}}}catch(e){console.warn(e)}
 let code;const o=local();do code=rnd();while(o[code]);if(!keep(code,g,p))throw new Error('store');return{code,cloud:false}}
// 傳回 {g,parts}；找不到時傳回 null，連不上時丟出錯誤
export async function get(code){const open=x=>{if(!x||(x.g!=='workshop'&&x.g!=='wall')||typeof x.p!=='string')return null;const parts=JSON.parse(x.p);return Array.isArray(parts)?{g:x.g,parts}:null};
 const l=local()[code];if(l)return open(l);
 if(SAVE_URL){const r=await wait(fetch(SAVE_URL+'?code='+code).then(r=>r.json()),20000);return r.error?null:open(r)}
 const d=await wait(db(),8000).catch(()=>null);if(!d)return null;const s=await wait(d.doc('works/'+code).get(),10000);return s.exists?open(s.data()):null}
