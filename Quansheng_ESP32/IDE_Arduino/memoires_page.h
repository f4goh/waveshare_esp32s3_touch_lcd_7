// memoires_page.h – page web /memoires : éditeur des mémoires des canaux (lecture du poste, modification,
// écriture dans le poste, sauvegarde et ouverture de fichiers sur le PC)
#pragma once
const char PAGE_MEMOIRES[] PROGMEM = R"HTML(<!DOCTYPE html><html lang="fr"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Mémoires des canaux</title>
<style>
body{margin:0;background:#16181c;color:#e8e6e1;font-family:sans-serif;font-size:14px}
header{position:sticky;top:0;z-index:3;background:#16181c;padding:10px 12px 6px;border-bottom:1px solid #333}
h1{font-size:18px;color:#f2a623;margin:0 0 8px}
button,label.b{background:#2a2e35;color:#e8e6e1;border:1px solid #555;border-radius:6px;padding:7px 11px;margin:2px;font-size:14px;cursor:pointer;display:inline-block}
button.p{background:#f2a623;color:#16181c;border-color:#f2a623;font-weight:bold}
button:disabled{opacity:.45;cursor:default}
#m{margin:6px 2px 0;min-height:18px}
#bar{height:5px;background:#2a2e35;border-radius:3px;margin-top:4px;overflow:hidden;display:none}#bar i{display:block;height:100%;background:#f2a623;width:0}
table{border-collapse:collapse;margin:8px 12px 30px}
th{position:sticky;top:0;background:#20242a;color:#9aa0a8;font-weight:normal;padding:5px 4px;text-align:left;font-size:12px}
td{padding:2px 3px;border-bottom:1px solid #2a2e35}
input,select{background:#0f1114;color:#e8e6e1;border:1px solid #3a3f47;border-radius:4px;padding:4px;font-size:14px}
input.c{width:46px}input.n{width:110px;text-transform:uppercase}input.f{width:92px}
input.err{border-color:#ff6b5a;background:#3a1714}
tr.mod td{background:#1f2a1f}
td.x button{padding:3px 8px;margin:0}
.n2{color:#8a919b;font-size:12px;margin:0 12px 6px}
</style></head><body>
<header><h1>Mémoires des canaux · <span id="po">poste ?</span></h1>
<div>
<button class="p" onclick="lire()" id="bl">Lire le poste</button>
<button class="p" onclick="ecrire()" id="be">Écrire dans le poste</button>
<button onclick="carte()" id="bc">Enregistrer sur la carte</button>
<button onclick="dl('json')">Sauver sur le PC (.json)</button>
<button onclick="dl('csv')">Exporter (.csv, tableur)</button>
<label class="b">Ouvrir un fichier du PC…<input type="file" accept=".json" style="display:none" onchange="ouvrir(this)"></label>
<button onclick="ajout()">+ Ajouter un canal</button>
</div>
<div id="m"></div><div id="bar"><i></i></div>
</header>
<p class="n2">« Lire le poste » remplace le tableau par les canaux du poste. « Écrire dans le poste » programme le tableau entier : les canaux absents du tableau sont effacés dans le poste (une sauvegarde est faite avant, sur la carte). TX vide = même fréquence que RX (simplex) ; « RX seul » interdit l'émission. Les modifications non écrites sont sur fond vert.</p>
<table><thead><tr><th>Canal</th><th>Nom</th><th>RX (MHz)</th><th>TX (MHz)</th><th>RX seul</th><th>CTCSS émis</th><th>CTCSS reçu</th><th>Puissance</th><th>Largeur</th><th>Scan</th><th></th></tr></thead><tbody id="t"></tbody></table>
<script>
var CT=[670,693,719,744,770,797,825,854,885,915,948,974,1000,1035,1072,1109,1148,1188,1230,1273,1318,1365,1413,1462,1514,1567,1598,1622,1655,1679,1713,1738,1773,1799,1835,1862,1899,1928,1966,1995,2035,2065,2107,2181,2257,2291,2336,2418,2503,2541];
var E={nb:200,nomlen:10,modele:'?'},L=[],seq=-1,attend=0,sale=false,T=document.getElementById('t'),M=document.getElementById('m');
function dit(t,c){M.style.color=c||'#9aa0a8';M.textContent=t;}
function h(){return new Date().toLocaleTimeString('fr-FR');}
function bande(f){return (f>=136&&f<=174)||(f>=400&&f<=520);}
function tonOpts(v){var o='<option value="0"'+(v==0?' selected':'')+'>aucun</option>';
 if(v&&v<600)o+='<option value="'+v+'" selected>DCS (code '+v+', gardé)</option>';
 else if(v&&CT.indexOf(v)<0)o+='<option value="'+v+'" selected>'+(v/10).toFixed(1)+'</option>';
 CT.forEach(function(c){o+='<option value="'+c+'"'+(c==v?' selected':'')+'>'+(c/10).toFixed(1)+'</option>';});return o;}
function esc(s){return String(s).replace(/&/g,'&amp;').replace(/"/g,'&quot;').replace(/</g,'&lt;');}
function ligne(x,i){
 return '<tr data-i="'+i+'"'+(x.mod?' class="mod"':'')+'><td><input class="c" type="number" min="0" max="'+(E.nb-1)+'" value="'+x.canal+'" onchange="ch(this,\'canal\')"></td>'+
 '<td><input class="n" maxlength="'+E.nomlen+'" value="'+esc(x.nom)+'" onchange="ch(this,\'nom\')"></td>'+
 '<td><input class="f" value="'+x.rx.toFixed(5)+'" onchange="ch(this,\'rx\')"></td>'+
 '<td><input class="f" value="'+(x.tx==null||x.tx==x.rx?'':x.tx.toFixed(5))+'" placeholder="= RX"'+(x.tx==null?' disabled':'')+' onchange="ch(this,\'tx\')"></td>'+
 '<td><input type="checkbox"'+(x.tx==null?' checked':'')+' onchange="ch(this,\'rxseul\')"></td>'+
 '<td><select onchange="ch(this,\'txtone\')">'+tonOpts(x.txtone)+'</select></td>'+
 '<td><select onchange="ch(this,\'rxtone\')">'+tonOpts(x.rxtone)+'</select></td>'+
 '<td><select onchange="ch(this,\'puissance\')"><option'+(x.puissance=='Haute'?' selected':'')+'>Haute</option><option'+(x.puissance=='Basse'?' selected':'')+'>Basse</option></select></td>'+
 '<td><select onchange="ch(this,\'largeur\')"><option'+(x.largeur!='Étroite'?' selected':'')+'>Large</option><option'+(x.largeur=='Étroite'?' selected':'')+'>Étroite</option></select></td>'+
 '<td><input type="checkbox"'+(x.scan?' checked':'')+' onchange="ch(this,\'scan\')"></td>'+
 '<td class="x"><button title="Supprimer" onclick="suppr('+i+')">✕</button></td></tr>';}
function aff(){L.sort(function(a,b){return a.canal-b.canal;});T.innerHTML=L.map(ligne).join('');verifier();}
function num(v){v=String(v).trim().replace(',','.');return v===''?NaN:+v;}
function ch(el,k){var i=+el.closest('tr').dataset.i,x=L[i];
 if(k=='canal')x.canal=parseInt(el.value,10);
 else if(k=='nom')x.nom=el.value.toUpperCase().replace(/[^\x20-\x7e]/g,'').slice(0,E.nomlen);
 else if(k=='rx'){var o=x.rx,f=num(el.value);if(!isNaN(f)){if(x.tx!=null&&x.tx==o)x.tx=f;x.rx=f;}else x.rx=NaN;}
 else if(k=='tx'){var t=num(el.value);x.tx=isNaN(t)?x.rx:t;}
 else if(k=='rxseul')x.tx=el.checked?null:x.rx;
 else if(k=='txtone'||k=='rxtone')x[k]=+el.value;
 else if(k=='scan')x.scan=el.checked;
 else x[k]=el.value;
 x.mod=true;sale=true;aff();}
function suppr(i){L.splice(i,1);sale=true;aff();dit('Canal retiré du tableau (pas encore du poste).');}
function ajout(){var u={};L.forEach(function(x){u[x.canal]=1;});var c=0;while(u[c]&&c<E.nb)c++;
 if(c>=E.nb){dit('Plus de canal libre.','#ff8a7a');return;}
 L.push({canal:c,nom:'',rx:145.5,tx:145.5,rxtone:0,txtone:0,scan:true,puissance:'Haute',largeur:'Large',mod:true});sale=true;aff();}
function verifier(){var err=[],vu={};
 [].forEach.call(T.rows,function(r){var x=L[+r.dataset.i],c=r.cells,bad=function(k,m){c[k].firstChild.classList.add('err');err.push('canal '+x.canal+' : '+m);};
  if(!(x.canal>=0&&x.canal<E.nb))bad(0,'numéro hors de 0-'+(E.nb-1));else if(vu[x.canal])bad(0,'numéro en double');vu[x.canal]=1;
  if(!bande(x.rx))bad(2,'réception hors bandes (136-174 / 400-520 MHz)');
  if(x.tx!=null&&!bande(x.tx))bad(3,'émission hors bandes');});
 document.getElementById('be').disabled=document.getElementById('bc').disabled=err.length>0||attend;
 if(err.length)dit(err.length+' erreur(s) : '+err[0],'#ff8a7a');return !err.length;}
function json(){return '[\n'+L.map(function(x){return '  {"canal": '+x.canal+', "nom": '+JSON.stringify(x.nom)+', "rx": '+x.rx.toFixed(5)+', "tx": '+(x.tx==null?'null':x.tx.toFixed(5))+
 ', "rxtone": '+x.rxtone+', "txtone": '+x.txtone+', "scan": '+(x.scan?'true':'false')+', "puissance": "'+x.puissance+'", "largeur": "'+x.largeur+'"}';}).join(',\n')+'\n]\n';}
function charger(txt){var a=JSON.parse(txt);if(!Array.isArray(a))throw 0;
 L=a.map(function(x){var rx=num(x.rx),tx=x.tx==null||String(x.tx).toLowerCase()=='rx seul'?null:(String(x.tx).trim()===''?rx:num(x.tx));
  return {canal:+x.canal,nom:String(x.nom||'').toUpperCase().slice(0,E.nomlen),rx:rx,tx:tx,rxtone:+x.rxtone||0,txtone:+x.txtone||0,
          scan:x.scan!==false&&x.scan!=='non',puissance:x.puissance=='Basse'?'Basse':'Haute',largeur:/^[ée]/i.test(x.largeur||'')?'Étroite':'Large'};});aff();}
function etat(){return fetch('/mem/etat').then(function(r){return r.json();}).then(function(e){E=e;
 document.getElementById('po').textContent=e.modele+' · '+e.nb+' canaux, noms de '+e.nomlen+' caractères';
 var b=document.getElementById('bar');b.style.display=e.occupe?'':'none';b.firstChild.style.width=(e.pct||0)+'%';
 if(attend&&e.occupe)dit((e.phase||'Échange avec le poste')+'… '+(e.pct||0)+' %','#c9c9c9');
 if(attend&&!e.occupe&&e.seq!=seq){var a=attend;attend=0;seq=e.seq;
  if(e.res==2){if(a==1)return fetch('/memoires.json').then(function(r){return r.text();}).then(function(t){charger(t);sale=false;dit(e.msg+' ('+h()+').','#7fd88f');});
   L.forEach(function(x){x.mod=false;});sale=false;aff();dit(e.msg+' ('+h()+').','#7fd88f');}
  else dit('Échec : '+e.msg+' ('+h()+').','#ff8a7a');}
 return e;});}
function lire(){if(sale&&!confirm('Le tableau a des modifications non écrites. Les remplacer par les canaux du poste ?'))return;
 dit('');fetch('/mem/lire').then(function(r){return r.text();}).then(function(t){if(t!='OK'){dit(t,'#ff8a7a');return;}
 return etat().then(function(e){seq=e.seq;attend=1;dit('Lecture des canaux du poste…','#c9c9c9');});}).catch(function(){dit('Pas de réponse de la carte.','#ff8a7a');});}
function ecrire(){if(!verifier())return;
 if(!confirm('Écrire les '+L.length+' canaux du tableau dans le poste ?\nLes canaux absents du tableau seront EFFACÉS dans le poste.\nUne sauvegarde du poste est faite avant, sur la carte.'))return;
 dit('');etat().then(function(e){seq=e.seq;return fetch('/mem/ecrire',{method:'POST',headers:{'Content-Type':'text/plain'},body:json()});})
 .then(function(r){return r.text();}).then(function(t){if(t.indexOf('OK')!=0){dit(t,'#ff8a7a');return;}attend=2;dit('Écriture dans le poste…','#c9c9c9');})
 .catch(function(){dit('Pas de réponse de la carte.','#ff8a7a');});}
function carte(){if(!verifier())return;dit('');
 fetch('/import',{method:'POST',headers:{'Content-Type':'text/plain'},body:json()}).then(function(r){return r.text();})
 .then(function(t){dit(t.split('\n')[0]+' sur la carte ('+h()+'), pas encore dans le poste.',/importée/.test(t)?'#7fd88f':'#ff8a7a');}).catch(function(){dit('Pas de réponse de la carte.','#ff8a7a');});}
function dl(f){var d=new Date(),j=d.getFullYear()+('0'+(d.getMonth()+1)).slice(-2)+('0'+d.getDate()).slice(-2),t,ty;
 if(f=='json'){t=json();ty='application/json';}
 else{t='﻿Canal;Nom;RX (MHz);TX (MHz);CTCSS émis;CTCSS reçu;Puissance;Largeur;Scan\r\n'+L.map(function(x){var tn=function(v){return v==0?'':v<600?'DCS '+v:(v/10).toFixed(1).replace('.',',');};
  return [x.canal,x.nom,x.rx.toFixed(5).replace('.',','),x.tx==null?'RX seul':x.tx.toFixed(5).replace('.',','),tn(x.txtone),tn(x.rxtone),x.puissance,x.largeur,x.scan?'oui':'non'].join(';');}).join('\r\n')+'\r\n';ty='text/csv';}
 var a=document.createElement('a');a.href=URL.createObjectURL(new Blob([t],{type:ty}));a.download='memoires_'+(E.modele||'poste').toLowerCase()+'_'+j+'.'+f;
 document.body.appendChild(a);a.click();a.remove();dit('Fichier '+a.download+' enregistré dans les téléchargements du PC.','#7fd88f');}
function ouvrir(inp){var f=inp.files[0];if(!f)return;var r=new FileReader();
 r.onload=function(){try{charger(r.result);L.forEach(function(x){x.mod=true;});sale=true;aff();dit(f.name+' : '+L.length+' canal(aux) chargé(s) dans le tableau. « Écrire dans le poste » pour les programmer.','#7fd88f');}
  catch(e){dit(f.name+' : ce n\'est pas un fichier de mémoires (.json).','#ff8a7a');}inp.value='';};r.readAsText(f);}
window.onbeforeunload=function(){return sale?'Modifications non écrites':undefined;};
etat().then(function(e){seq=e.seq;return fetch('/memoires.json');}).then(function(r){return r.text();}).then(function(t){charger(t);
 dit(L.length+' canal(aux) gardé(s) sur la carte. « Lire le poste » pour repartir du poste.');}).catch(function(){dit('Pas de réponse de la carte.','#ff8a7a');});
setInterval(function(){if(attend||document.getElementById('bar').style.display=='')etat();},700);
</script></body></html>
)HTML";
