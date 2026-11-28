// Página web del robot (servida en "/"). Autocontenida: funciona sin internet.
#pragma once

const char PAGINA[] PROGMEM = R"html(<!doctype html>
<html lang="es"><head>
<meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Equilibrista</title>
<style>
:root{--bg:#f4f5f7;--card:#fff;--tx:#1d2330;--sub:#667085;--bd:#e3e6eb;--ac:#2563eb;--ok:#16a34a;--ko:#dc2626;--warn:#d97706;--a1:#2563eb;--a2:#f59e0b}
@media (prefers-color-scheme:dark){:root{--bg:#111418;--card:#1a1f26;--tx:#e6e9ee;--sub:#9aa4b2;--bd:#2a313b;--ac:#60a5fa;--a1:#60a5fa;--a2:#fbbf24}}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--tx);font:15px/1.4 system-ui,-apple-system,Segoe UI,Roboto,sans-serif}
main{max-width:900px;margin:0 auto;padding:16px;display:grid;gap:14px}
h1{font-size:20px;margin:0}h2{font-size:14px;margin:0 0 10px;color:var(--sub);font-weight:600;text-transform:uppercase;letter-spacing:.04em}
.card{background:var(--card);border:1px solid var(--bd);border-radius:12px;padding:14px}
.top{display:flex;flex-wrap:wrap;align-items:center;gap:8px;justify-content:space-between}
.pills{display:flex;flex-wrap:wrap;gap:6px}.pill{padding:3px 10px;border-radius:99px;font-size:13px;border:1px solid var(--bd)}
.pill.ok{color:var(--ok);border-color:var(--ok)}.pill.ko{color:var(--ko);border-color:var(--ko)}.pill.warn{color:var(--warn);border-color:var(--warn)}
.nums{display:grid;grid-template-columns:repeat(4,1fr);gap:8px}.num b{display:block;font-size:24px;font-variant-numeric:tabular-nums}.num span{color:var(--sub);font-size:12px}
canvas{width:100%;height:180px;display:block;margin-top:10px}
.ley{display:flex;gap:14px;font-size:12px;color:var(--sub);margin-top:4px}.ley i{display:inline-block;width:12px;height:3px;vertical-align:middle;margin-right:4px}
.btns{display:flex;flex-wrap:wrap;gap:8px}
button{font:inherit;padding:8px 14px;border-radius:8px;border:1px solid var(--bd);background:var(--bg);color:var(--tx);cursor:pointer}
button.pri{background:var(--ac);border-color:var(--ac);color:#fff}button.dan{color:var(--ko);border-color:var(--ko)}
.params{display:grid;grid-template-columns:repeat(auto-fill,minmax(190px,1fr));gap:10px}
label{display:block;font-size:13px}label small{display:block;color:var(--sub);font-size:11px}
input{font:inherit;width:100%;padding:7px 9px;border-radius:8px;border:1px solid var(--bd);background:var(--bg);color:var(--tx);margin-top:3px}
input.cambiado{border-color:var(--warn)}
pre{margin:0;height:180px;overflow:auto;background:var(--bg);border:1px solid var(--bd);border-radius:8px;padding:8px;font-size:12px;white-space:pre-wrap}
.con{display:flex;gap:8px;margin-top:8px}.con input{margin:0}
table.pf{width:100%;border-collapse:collapse}table.pf th,table.pf td{padding:4px;text-align:left;vertical-align:middle}
table.pf th{font-size:13px;color:var(--sub);font-weight:600;border-bottom:2px solid var(--bd)}
table.pf th.act{color:var(--ac);border-bottom-color:var(--ac)}
table.pf td:first-child{font-size:13px;width:34%}table.pf td:first-child small{display:block;color:var(--sub);font-size:11px}
table.pf input{margin:0}table.pf input:disabled{opacity:.35}
select{font:inherit;padding:7px;border-radius:8px;border:1px solid var(--bd);background:var(--bg);color:var(--tx)}
@media (max-width:560px){.nums{grid-template-columns:repeat(2,1fr)}}
</style></head><body><main>
<div class="top"><h1>Equilibrista</h1><div class="pills">
<span id="pEst" class="pill">—</span><span id="pModo" class="pill">—</span><span id="pRc" class="pill" title="Canales CH1..CH6 de la emisora">—</span><span id="pArm" class="pill">—</span><span id="pDrv" class="pill">—</span><span id="pWifi" class="pill">—</span><span id="pLazo" class="pill" title="Mayor separación entre ciclos de control en los últimos 2 s (ideal ~5 ms)">—</span>
<span id="pRst" class="pill" title="Motivo del último reinicio">—</span>
<span id="pBat" class="pill" title="Tensión de la batería (se desarma a vbmin)">—</span>
</div></div>

<section class="card"><h2>Telemetría</h2>
<div class="nums">
<div class="num"><b id="nAng">—</b><span>Ángulo (°)</span></div>
<div class="num"><b id="nObj">—</b><span>Objetivo (°)</span></div>
<div class="num"><b id="nGiro">—</b><span>Giro (°/s)</span></div>
<div class="num"><b id="nVel">—</b><span>Ruedas (pasos/s)</span></div>
</div>
<canvas id="graf"></canvas>
<div class="ley"><span><i style="background:var(--a1)"></i>Ángulo</span><span><i style="background:var(--a2)"></i>Objetivo</span><span>últimos 20 s · ±20°</span></div>
</section>

<section class="card"><h2>Mapa (odometría)</h2>
<div class="nums">
<div class="num"><b id="nX">—</b><span>x (m)</span></div>
<div class="num"><b id="nY">—</b><span>y (m)</span></div>
<div class="num"><b id="nRumbo">—</b><span>Rumbo (°)</span></div>
<div class="num"><b id="nDist">—</b><span>Recorrido (m)</span></div>
</div>
<canvas id="mapa" style="height:320px"></canvas>
<form class="con" onsubmit="event.preventDefault();const i=$('rIn');if(i.value)cmd('ruta '+i.value)">
<input id="rIn" placeholder="Ruta: a2 g90 a1 g-90 p2 a-1 (metros, grados, pausa en s)" autocomplete="off"><button class="pri">Ejecutar ruta</button><button type="button" class="dan" onclick="cmd('x')">Parar</button></form>
<div class="btns" style="margin-top:8px;align-items:center"><button id="bGrab" onclick="cmd(robot&&robot.grabando?'grabar fin':'grabar')">Grabar recorrido</button><button onclick="cmd('repetir')">Repetir grabado</button></div>
<div class="btns" style="margin-top:8px;align-items:center"><button onclick="cmd('odo 0')">Poner a cero aquí</button><span class="ley" style="margin:0">cuadrícula 0,5 m · ● origen</span></div>
</section>

<section class="card"><h2>Acciones</h2><div class="btns">
<button class="pri" onclick="cmd('on')">Armar</button><button class="dan" onclick="cmd('off')">Desarmar</button>
<button onclick="cmd('levantar')">Levantarse</button>
<button onclick="cmd('normal')">Perfil normal</button><button onclick="cmd('sport')">Perfil sport</button>
<button onclick="cmd('testi')">Probar izquierda</button><button onclick="cmd('testd')">Probar derecha</button>
<button onclick="cmd('tmc')">Configurar drivers</button><button onclick="cmd('pita')">Probar zumbador</button>
</div></section>

<section class="card"><h2>Perfiles de estabilización</h2>
<table class="pf"><thead><tr><th>Parámetro</th><th id="h_r">Reposo</th><th id="h_n">Normal</th><th id="h_s">Sport</th></tr></thead>
<tbody id="perfiles"></tbody></table>
<div class="btns" style="margin-top:12px;align-items:center">Copiar
<select id="cpDe"><option value="r">reposo</option><option value="n">normal</option><option value="s" selected>sport</option></select> en
<select id="cpA"><option value="r">reposo</option><option value="n" selected>normal</option><option value="s">sport</option></select>
<button onclick="if(confirm('¿Sobrescribir el perfil destino?'))cmd('copiar '+$('cpDe').value+' '+$('cpA').value)">Copiar</button></div>
</section>

<section class="card"><h2>Comunes</h2><div id="params" class="params"></div>
<div class="btns" style="margin-top:12px"><button onclick="cmd('autotrim')" title="Con el robot equilibrando y quieto: corrige el trim al punto de equilibrio real">Autotrim</button><button class="pri" onclick="cmd('save')">Guardar en la placa</button><button onclick="if(confirm('¿Volver a los valores por defecto?'))cmd('reset')">Valores por defecto</button></div>
</section>

<section class="card"><h2>Consola</h2><pre id="log"></pre>
<form class="con" onsubmit="event.preventDefault();const i=document.getElementById('cIn');if(i.value){cmd(i.value);i.value=''}">
<input id="cIn" placeholder="Comando (help para la lista)" autocomplete="off"><button>Enviar</button></form>
</section>
</main>
<script>
const AYUDA={kp:'Fuerza de corrección (pasos/s² por °)',kd:'Amortiguación (pasos/s² por °/s)',sp:'Lazo de velocidad, proporcional',si:'Lazo de velocidad, integral',
angmax:'Inclinación máx. para acelerar/frenar (°)',vmarcha:'Avance con el mando a fondo (pasos/s)',vgiro:'Giro con el mando a fondo (pasos/s)',
rampa:'Aceleración con el mando (pasos/s²)',frenada:'Frenada al soltar el mando (pasos/s²)',fd:'Filtro del giroscopio en kd (Hz, 0 = sin filtro)',
trim:'Ángulo de equilibrio (°)',vmax:'Velocidad máx. ruedas (pasos/s)',
ma:'Corriente motores (mA RMS)',invi:'1 = invertir motor izquierdo',invd:'1 = invertir motor derecho',
lacel:'Levantarse: aceleración del impulso (pasos/s²)',lt:'Levantarse: tiempo máximo (ms)',
lmax:'Levantarse: no intentarlo si está más tumbado (°)',rueda:'Odometría: diámetro de rueda (mm)',kyaw:'Odometría: escala del giro (1 = sin corregir)',kbat:'Batería: corrección de la lectura (polímetro ÷ web)',vbmin:'Batería: desarmar por debajo (V; 3S = 9.9)',zumb:'Zumbador: 0 silencio, 1 activo, 2 pasivo',avel:'avanza: velocidad (pasos/s; 1600 ≈ 0,28 m/s)',aacel:'avanza: frenada al llegar (pasos/s²)',agiro:'gira: velocidad de giro (pasos/s)',gcomp:'gira: grados extra por giro (si se queda corto)',via:'Odometría: distancia entre ruedas (mm, se aprende al girar)',ta:'Trim automático: segundos para volver a su sitio (0 = apagado)'};
const SOLO_MARCHA=['vmarcha','vgiro','rampa','frenada'];   // no se usan en reposo
const $=id=>document.getElementById(id);
let pos=null,hist=[],creados=false,creadosPf=false,ruta=[],rutaN=0,robot=null;
function entrada(id,nombre){
 const i=document.createElement('input');i.id=id;i.inputMode='decimal';
 i.addEventListener('input',()=>i.classList.add('cambiado'));
 i.addEventListener('change',()=>{cmd(nombre+' '+i.value);i.classList.remove('cambiado')});
 return i;
}
function crearPerfiles(pf){
 const tb=$('perfiles');
 for(const k in pf.s){
  const tr=document.createElement('tr');
  tr.innerHTML=`<td><b>${k}</b><small>${AYUDA[k]||''}</small></td>`;
  for(const p of['r','n','s']){
   const td=document.createElement('td'),i=entrada(`pf_${p}_${k}`,`${p}.${k}`);
   if(p=='r'&&SOLO_MARCHA.includes(k)){i.disabled=true;i.title='No se usa en reposo'}
   td.appendChild(i);tr.appendChild(td);
  }
  tb.appendChild(tr);
 }
 creadosPf=true;
}
function rellenar(i,v){if(i&&document.activeElement!==i&&!i.classList.contains('cambiado'))i.value=v}
function cmd(c){fetch('/cmd?c='+encodeURIComponent(c)).then(()=>setTimeout(leerLog,150))}
function pill(el,txt,cls){el.textContent=txt;el.className='pill '+(cls||'')}
function crearParams(p){
 const cont=$('params');
 for(const k in p){
  const l=document.createElement('label');
  l.innerHTML=`<b>${k}</b><small>${AYUDA[k]||''}</small>`;
  l.appendChild(entrada('in_'+k,k));
  cont.appendChild(l);
 }
 creados=true;
}
async function leerEstado(){
 try{
  const e=await (await fetch('/estado')).json();
  pill($('pEst'),e.estado,e.estado=='equilibrando'?'ok':e.estado=='prueba'?'warn':'');
  pill($('pArm'),e.armado?'armado':'desarmado',e.armado?'warn':'');
  const enReposo=e.mezcla<0.5;
  pill($('pModo'),'perfil '+(enReposo?'reposo ('+e.perfil+' listo)':e.perfil),e.perfil=='sport'?'warn':'ok');
  for(const p of['r','n','s'])$('h_'+p).className=(p=='r'?enReposo:!enReposo&&e.perfil[0]==p)?'act':'';
  pill($('pRc'),'emisora '+e.rc+(e.rc!='sin senal'?' · '+e.ch.join(' '):''),e.rc!='sin senal'?'ok':'');
  pill($('pDrv'),e.drivers?'drivers OK':'drivers FALLO',e.drivers?'ok':'ko');
  pill($('pWifi'),e.rssi+' dBm',e.rssi>-70?'ok':'warn');
  pill($('pLazo'),'lazo '+e.lazo.toFixed(1)+' ms',e.lazo<8?'ok':e.lazo<20?'warn':'ko');
  pill($('pRst'),e.reinicio,/FALLO|PERRO|CAIDA/.test(e.reinicio)?'ko':'');
  pill($('pBat'),e.bat>0?'batería '+e.bat.toFixed(1)+' V'+(e.batbaja?' AGOTADA':''):'batería sin medida',
   e.bat<=0?'':e.batbaja||e.bat<e.g.vbmin?'ko':e.bat<e.g.vbmin+0.6?'warn':'ok');
  $('nAng').textContent=e.ang.toFixed(1);$('nObj').textContent=e.obj.toFixed(1);
  $('nGiro').textContent=e.giro.toFixed(0);$('nVel').textContent=e.vel.toFixed(0);
  if(!creados)crearParams(e.g);
  if(!creadosPf)crearPerfiles(e.pf);
  for(const k in e.g)rellenar($('in_'+k),e.g[k]);
  for(const p in e.pf)for(const k in e.pf[p])rellenar($(`pf_${p}_${k}`),e.pf[p][k]);
  hist.push([e.ang,e.obj]);if(hist.length>100)hist.shift();dibujar();
  $('nX').textContent=e.x.toFixed(2);$('nY').textContent=e.y.toFixed(2);
  $('nRumbo').textContent=e.rumbo.toFixed(0);$('nDist').textContent=e.dist.toFixed(1);
  robot=e;if(e.ruta!=rutaN)leerRuta();dibujarMapa();
  $('bGrab').textContent=e.grabando?'● Terminar grabación':'Grabar recorrido';$('bGrab').className=e.grabando?'dan':'';
 }catch(err){pill($('pWifi'),'sin conexión','ko')}
}
function dibujar(){
 const c=$('graf'),r=devicePixelRatio||1,w=c.clientWidth,h=c.clientHeight;
 if(c.width!=w*r){c.width=w*r;c.height=h*r}
 const x=c.getContext('2d');x.setTransform(r,0,0,r,0,0);x.clearRect(0,0,w,h);
 const st=getComputedStyle(document.documentElement),y=v=>h/2-Math.max(-20,Math.min(20,v))*h/40;
 x.strokeStyle=st.getPropertyValue('--bd');x.lineWidth=1;
 for(const v of[-10,0,10]){x.beginPath();x.moveTo(0,y(v));x.lineTo(w,y(v));x.stroke()}
 [[0,'--a1'],[1,'--a2']].forEach(([n,col])=>{
  x.strokeStyle=st.getPropertyValue(col);x.lineWidth=2;x.beginPath();
  hist.forEach((p,i)=>{const px=w-(hist.length-1-i)*w/99;i?x.lineTo(px,y(p[n])):x.moveTo(px,y(p[n]))});x.stroke()});
}
async function leerRuta(){
 try{
  const r=await fetch('/ruta?d='+rutaN),t=await r.text(),total=+r.headers.get('X-Total');
  if(total<rutaN||total-rutaN>1000)ruta=[];
  for(const p of t.split(';'))if(p){const[a,b]=p.split(',');ruta.push([a/100,b/100])}
  if(ruta.length>1000)ruta=ruta.slice(-1000);
  rutaN=total;
 }catch(err){}
}
// x hacia arriba (hacia donde miraba al poner a cero), y hacia la izquierda
function dibujarMapa(){
 const c=$('mapa'),r=devicePixelRatio||1,w=c.clientWidth,h=c.clientHeight;
 if(c.width!=w*r){c.width=w*r;c.height=h*r}
 const g=c.getContext('2d');g.setTransform(r,0,0,r,0,0);g.clearRect(0,0,w,h);
 const st=getComputedStyle(document.documentElement),col=n=>st.getPropertyValue(n);
 const pts=ruta.concat(robot?[[robot.x,robot.y]]:[]).concat([[0,0]]);
 let x0=Math.min(...pts.map(p=>p[0])),x1=Math.max(...pts.map(p=>p[0])),y0=Math.min(...pts.map(p=>p[1])),y1=Math.max(...pts.map(p=>p[1]));
 const esc=Math.min(h/Math.max(x1-x0+0.6,1),w/Math.max(y1-y0+0.6,1)),cx=(x0+x1)/2,cy=(y0+y1)/2;
 const P=(x,y)=>[w/2-(y-cy)*esc,h/2-(x-cx)*esc];
 g.strokeStyle=col('--bd');g.lineWidth=1;
 for(let v=Math.floor((cx-h/2/esc)/0.5)*0.5;v<cx+h/2/esc;v+=0.5){const[,py]=P(v,0);g.beginPath();g.moveTo(0,py);g.lineTo(w,py);g.stroke()}
 for(let v=Math.floor((cy-w/2/esc)/0.5)*0.5;v<cy+w/2/esc;v+=0.5){const[px]=P(0,v);g.beginPath();g.moveTo(px,0);g.lineTo(px,h);g.stroke()}
 g.fillStyle=col('--sub');const[ox,oy]=P(0,0);g.beginPath();g.arc(ox,oy,4,0,7);g.fill();
 g.strokeStyle=col('--a1');g.lineWidth=2;g.beginPath();
 ruta.forEach((p,i)=>{const[px,py]=P(p[0],p[1]);i?g.lineTo(px,py):g.moveTo(px,py)});
 if(robot&&ruta.length){const[px,py]=P(robot.x,robot.y);g.lineTo(px,py)}
 g.stroke();
 if(robot){
  const[px,py]=P(robot.x,robot.y),a=robot.rumbo*Math.PI/180;
  g.save();g.translate(px,py);g.rotate(-a);g.fillStyle=col('--a2');
  g.beginPath();g.moveTo(0,-11);g.lineTo(7,8);g.lineTo(0,4);g.lineTo(-7,8);g.closePath();g.fill();g.restore();
 }
}
async function leerLog(){
 try{
  const r=await fetch('/log'+(pos===null?'':'?d='+pos));
  const t=await r.text();pos=+r.headers.get('X-Total');
  if(t){const l=$('log'),abajo=l.scrollTop+l.clientHeight>=l.scrollHeight-5;l.textContent=(l.textContent+t).slice(-8000);if(abajo)l.scrollTop=l.scrollHeight}
 }catch(err){}
}
setInterval(leerEstado,200);setInterval(leerLog,700);leerEstado();leerLog();
</script></body></html>)html";
