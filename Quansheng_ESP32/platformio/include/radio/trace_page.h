// trace_page.h – page web /trace : forme d'onde des lignes TXESP32 et RXESP32, octets décodés (8N1, vitesse de la liaison), déclenchement
#pragma once
const char TRACE_PAGE[] PROGMEM = R"HTML(<!DOCTYPE html><html lang="fr"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Quansheng_ESP32 – trace des lignes</title>
<style>body{font-family:sans-serif;background:#111419;color:#e6e8eb;margin:12px}h1{font-size:19px;color:#ffb224;margin:4px 0 10px}
button{background:#2a2f37;color:#e6e8eb;border:1px solid #555;border-radius:6px;padding:7px 12px;margin:2px;cursor:pointer}
canvas{width:100%;height:300px;background:#07090c;border:1px solid #333;border-radius:6px;cursor:grab;display:block}
#info{color:#8a919b;margin:6px 0}table{border-collapse:collapse;font-family:monospace;font-size:13px}
td,th{padding:2px 10px;border-bottom:1px solid #222;text-align:right}th{color:#8a919b}.tx{color:#ffb224}.rx{color:#46d483}.err{color:#ff5a4e}
h2{margin:12px 0 4px}.box{max-height:45vh;overflow:auto}.hx{font-family:monospace;font-size:13px;white-space:pre}</style></head><body>
<h1>Trace des lignes TXESP32 → RXPoste et TXPoste → RXESP32</h1>
<button onclick="charge()">Recharger la dernière trace</button>
<button onclick="arme(5)">Capturer 5 s maintenant</button>
<button onclick="tout()">Vue entière</button>
<button onclick="zoom(2)">Zoom +</button><button onclick="zoom(.5)">Zoom −</button>
<button onclick="csv()">Télécharger (CSV)</button>
<button onclick="efface()">Effacer la trace</button>
<span id="info"></span>
<div style="margin:6px 0;padding:6px 8px;border:1px solid #333;border-radius:6px">Déclencher sur les octets (hexadécimal)
<input id="pat" value="AB CD" size="26" style="background:#07090c;color:#ffb224;border:1px solid #555;border-radius:4px;padding:5px;font-family:monospace">
<select id="dir" style="background:#2a2f37;color:#e6e8eb;border:1px solid #555;border-radius:4px;padding:5px"><option value="1">reçus</option><option value="0">envoyés</option><option value="2">reçus ou envoyés</option></select>
garder <input id="post" value="300" size="5" style="background:#07090c;color:#e6e8eb;border:1px solid #555;border-radius:4px;padding:5px"> ms après
<button onclick="declenche()">Armer</button><button onclick="annule()">Annuler</button> <span id="tst" style="color:#8a919b"></span></div>
<canvas id="c"></canvas>
<div style="display:flex;gap:24px;flex-wrap:wrap">
<div><h2 style="font-size:15px;color:#ffb224">Octets envoyés / reçus par le programme (hexadécimal)</h2><div id="hex" class="box"></div></div>
<div><h2 style="font-size:15px;color:#ffb224">Octets décodés sur les lignes</h2><div id="tbl" class="box"></div></div></div>
<p style="color:#8a919b">Au démarrage de la carte, la trace couvre tout, du démarrage jusqu'à la première lecture réussie (ou aux 3 essais). Ensuite, elle est prise automatiquement pendant chaque échange avec le poste (Lire, réglage…).
Déclenchement : la capture tourne en continu une fois armée et s'arrête peu après la suite d'octets cherchée, lue ou envoyée par le programme (l'avant est gardé) ; elle reste ensuite figée jusqu'à « Annuler » ou une capture manuelle.
Molette : zoom ; glisser : déplacer. En rouge sur TXESP32 : ligne basse plus de 1,2 ms (alternat possible).
Octets en rouge : bit d'arrêt absent (parasite ou décalage).</p>
<script>
const BIT=1e6/9600;let ev=[],init=[1,1],dur=1,t0=0,t1=1,bytes=[],lows=[],trig=-1,suivi=null;
// message : en jaune tant qu'une capture est en cours, en gris sinon
function msg(id,t,enCours){const e=document.getElementById(id);e.textContent=t;e.style.color=enCours?'#ffe14a':'#8a919b';e.style.fontWeight=enCours?'bold':'normal'}
function efface(){clearInterval(suivi);fetch('/trace/effacer').then(r=>r.text()).then(t=>{ev=[[],[]];bytes=[];lows=[];trig=-1;dur=1;
 document.getElementById('hex').innerHTML='<p style="color:#8a919b">aucun octet</p>';document.getElementById('tbl').innerHTML='';msg('tst','',false);msg('info',' '+t,false);tout()})}
function declenche(){const q='pat='+encodeURIComponent(document.getElementById('pat').value)+'&dir='+document.getElementById('dir').value+'&post='+document.getElementById('post').value;
 fetch('/trace/trig?'+q).then(r=>r.text()).then(t=>{const ok=t.startsWith('armé');msg('tst',t,ok);if(ok){clearInterval(suivi);suivi=setInterval(etat,500)}})}
function annule(){clearInterval(suivi);fetch('/trace/trig?off=1').then(r=>r.text()).then(t=>msg('tst',t,false))}
function etat(){fetch('/trace/etat').then(r=>r.json()).then(j=>{
 if(j.etat==1)msg('tst','armé : capture en cours, en attente de la suite…',true);else if(j.etat==2)msg('tst','déclenché : fin de la capture en cours…',true);
 else{clearInterval(suivi);if(j.etat==3){msg('tst','déclenché à '+(j.t/1000).toFixed(3)+' ms',false);charge()}else msg('tst','',false)}})}
const c=document.getElementById('c'),g=c.getContext('2d');
function chargeHex(){fetch('/trace.hex').then(r=>r.arrayBuffer()).then(b=>{const d=new DataView(b),n=d.getUint32(0,true);
 const L=[];for(let i=0;i<n;i++){const v=d.getUint32(4+4*i,true);L.push({dir:v>>>30,t:((v>>>8)&0x3fffff)*16,b:v&255})}
 let h='<table><tr><th>t (ms)</th><th>sens</th><th style="text-align:left">octets</th></tr>',g=null;
 const flush=()=>{if(!g)return;h+=`<tr class="${g.dir?'rx':'tx'}"><td>${(g.t/1000).toFixed(3)}</td><td>${g.dir?'reçu':'envoyé'}</td><td class="hx" style="text-align:left">${g.bs.join(' ')}</td></tr>`;g=null};
 for(const x of L){const hx=x.b.toString(16).toUpperCase().padStart(2,'0');
  if(g&&g.dir===x.dir&&x.t-g.last<12000&&g.bs.length<24){g.bs.push(hx);g.last=x.t}else{flush();g={dir:x.dir,t:x.t,last:x.t,bs:[hx]}}}
 flush();document.getElementById('hex').innerHTML=n?h+'</table>':'<p style="color:#8a919b">aucun octet</p>'})}
function charge(){chargeHex();fetch('/trace.bin').then(r=>r.arrayBuffer()).then(b=>{const d=new DataView(b);
 const n=d.getUint32(0,true);dur=d.getUint32(4,true);const ini=d.getUint8(8),full=d.getUint8(9),ta=d.getUint32(12,true);trig=ta===0xFFFFFFFF?-1:ta;
 init=[ini&1,(ini>>1)&1];ev=[[],[]];for(let i=0;i<n;i++){const v=d.getUint32(16+4*i,true);ev[v>>>31].push([v&0x3fffffff,(v>>>30)&1]);}
 decode();tout();msg('info',` ${n} changements d'état, ${(dur/1000).toFixed(1)} ms`+(full?' (mémoire pleine : fin tronquée)':'')+(trig>=0?` – déclenchement à ${(trig/1000).toFixed(3)} ms (trait rouge)`:''),false);
 if(trig>=0){t0=Math.max(0,trig-5000);t1=trig+5000;draw()}});}
function arme(s){fetch('/trace/arm?s='+s).then(r=>r.text()).then(t=>{const ok=t.startsWith('capture');msg('info',' '+t,ok);if(ok)setTimeout(charge,s*1000+800);});}
function lvl(l,t){const e=ev[l];let lo=0,hi=e.length-1,v=init[l];while(lo<=hi){const m=(lo+hi)>>1;if(e[m][0]<=t){v=e[m][1];lo=m+1}else hi=m-1}return v}
function decode(){bytes=[];lows=[];for(let l=0;l<2;l++){const e=ev[l];let busyUntil=-1;
  for(let i=0;i<e.length;i++){const [t,v]=e[i];if(v!==0||t<busyUntil)continue;
   if(lvl(l,t-BIT*0.5)!==1&&i>0)continue;
   // bits reconstitués à partir des fronts suivants, chacun ramené au bit le plus proche
   // (insensible au retard variable de l'interruption qui horodate les fronts)
   const bit=new Array(10).fill(0);let cur=0,pos=0;
   for(let j=i+1;j<e.length;j++){const k=Math.round((e[j][0]-t)/BIT);if(k>=10)break;for(let q=pos;q<k;q++)bit[q]=cur;pos=Math.max(pos,k);cur=e[j][1]}
   for(let q=pos;q<10;q++)bit[q]=cur;
   let b=0;for(let k=0;k<8;k++)b|=bit[1+k]<<k;const stop=bit[9];
   bytes.push({l,t,b,ok:stop===1});busyUntil=t+BIT*(stop?9.5:9)}
  if(l===0){let s=null;let lv=init[0];for(const [t,v] of e){if(v===0&&lv===1)s=t;if(v===1&&lv===0&&s!==null){if(t-s>1200)lows.push([s,t]);s=null}lv=v}}}
 bytes.sort((a,b)=>a.t-b.t);let h='<table><tr><th>t (ms)</th><th>ligne</th><th>octet</th><th>car.</th><th>écart (ms)</th></tr>';let last={};
 for(const x of bytes){const gap=last[x.l]!==undefined?((x.t-last[x.l])/1000).toFixed(2):'';last[x.l]=x.t;
  const ch=x.b>=32&&x.b<127?String.fromCharCode(x.b):'';h+=`<tr class="${x.ok?(x.l?'rx':'tx'):'err'}"><td>${(x.t/1000).toFixed(3)}</td><td>${x.l?'RXESP32':'TXESP32'}</td><td>${x.b.toString(16).toUpperCase().padStart(2,'0')}</td><td>${ch}</td><td>${gap}</td></tr>`}
 document.getElementById('tbl').innerHTML=h+'</table>'}
function tout(){t0=0;t1=Math.max(dur,1000);draw()}
function zoom(k){const m=(t0+t1)/2,w=(t1-t0)/k/2;t0=Math.max(0,m-w);t1=m+w;draw()}
function draw(){const W=c.width=c.clientWidth*devicePixelRatio,H=c.height=c.clientHeight*devicePixelRatio,s=devicePixelRatio;
 g.fillStyle='#07090c';g.fillRect(0,0,W,H);const X=t=>(t-t0)/(t1-t0)*W;g.font=(11*s)+'px monospace';
 const span=t1-t0;let step=1;for(const k of [1,2,5,10,20,50,100,200,500,1e3,2e3,5e3,1e4,2e4,5e4,1e5,2e5,5e5,1e6,2e6])if(span/k<12){step=k;break}
 g.strokeStyle='#1c2128';g.fillStyle='#8a919b';for(let t=Math.ceil(t0/step)*step;t<t1;t+=step){const x=X(t);g.beginPath();g.moveTo(x,0);g.lineTo(x,H);g.stroke();
  g.fillText(step>=1000?(t/1000).toFixed(step>=1e4?0:1)+' ms':t+' µs',x+3,H-4)}
 for(const [a,b] of lows){g.fillStyle='rgba(255,90,78,.25)';g.fillRect(X(a),H*0.08,Math.max(2,X(b)-X(a)),H*0.36)}
 for(let l=0;l<2;l++){const y0=l?H*0.88:H*0.42,y1=l?H*0.58:H*0.12;g.strokeStyle=l?'#46d483':'#ffb224';g.lineWidth=1.5*s;g.beginPath();
  let v=lvl(l,t0);g.moveTo(0,v?y1:y0);for(const [t,nv] of ev[l]){if(t<t0)continue;if(t>t1)break;const x=X(t);g.lineTo(x,v?y1:y0);g.lineTo(x,nv?y1:y0);v=nv}
  g.lineTo(W,v?y1:y0);g.stroke();g.fillStyle=l?'#46d483':'#ffb224';g.fillText(l?'RXESP32 ← TXPoste':'TXESP32 → RXPoste (alternat)',6*s,y1-6*s)}
 if(span<60000)for(const x of bytes){if(x.t<t0||x.t>t1)continue;g.fillStyle=x.ok?(x.l?'#46d483':'#ffb224'):'#ff5a4e';
  g.fillText(x.b.toString(16).toUpperCase().padStart(2,'0'),X(x.t+BIT*4),(x.l?H*0.58:H*0.12)-18*s)}
 if(trig>=0&&trig>=t0&&trig<=t1){const x=X(trig);g.strokeStyle='#ff5a4e';g.lineWidth=2*s;g.setLineDash([6*s,4*s]);g.beginPath();g.moveTo(x,0);g.lineTo(x,H);g.stroke();g.setLineDash([]);
  g.fillStyle='#ff5a4e';g.fillText('déclenchement',x+4*s,14*s)}}
let drag=null;c.onmousedown=e=>drag=[e.clientX,t0,t1];window.onmouseup=()=>drag=null;
window.onmousemove=e=>{if(!drag)return;const dt=(e.clientX-drag[0])/c.clientWidth*(drag[2]-drag[1]);t0=Math.max(0,drag[1]-dt);t1=t0+(drag[2]-drag[1]);draw()};
c.onwheel=e=>{e.preventDefault();const r=c.getBoundingClientRect(),f=(e.clientX-r.left)/r.width,tm=t0+f*(t1-t0),k=e.deltaY<0?1.5:1/1.5;
 const w=(t1-t0)/k;t0=Math.max(0,tm-f*w);t1=t0+w;draw()};window.onresize=draw;
function csv(){let s='t_us;ligne;niveau\n';for(let l=0;l<2;l++)for(const [t,v] of ev[l])s+=`${t};${l?'RXESP32':'TXESP32'};${v}\n`;
 const a=document.createElement('a');a.href=URL.createObjectURL(new Blob([s]));a.download='trace_quansheng_esp32.csv';a.click()}
charge();</script></body></html>)HTML";
