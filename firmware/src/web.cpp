// Interfaz web para sintonizar el PID desde la computadora o el celular.
//
// Red: el ESP32 SIEMPRE crea su propia red WiFi "Pendulo-ESP32" (abrir http://192.168.4.1). Si en
// config.h se pone el WiFi de casa (WIFI_CASA_NOMBRE), también se conecta a él: así la computadora
// no pierde internet y la página está en http://pendulo.local o en la IP que imprime el Serial.
//
// La página (PAGINA, abajo) no usa librerías ni fuentes externas: funciona sin internet. Pide
// /datos unas 10 veces por segundo y calcula en el navegador las métricas, el diagnóstico con
// sugerencias de ganancias y el análisis del empujón de prueba.
//
// Rutas:
//   GET /                           página
//   GET /datos?desde=N              JSON con el estado y las muestras nuevas desde el índice N
//   GET /cmd?c=g|x|h|k|a|b|r|p|l|d|s  iniciar, paro, home, empujón, auto-sintonía on/off, control
//                                     REF/PID/LQR, ganancias por defecto, guardar en la flash
//   GET /pid?kp=..&ki=..&kd=..&bias=..  ganancias del control activo (bias solo en REF)
//
// El servidor corre en su propia tarea en el núcleo 0 (junto al WiFi); el lazo de control está en
// el núcleo 1 con prioridad más alta, así que la web no le quita tiempo.
#include <Arduino.h>
#include <ESPmDNS.h>
#include <WebServer.h>
#include <WiFi.h>

#include "app.h"
#include "config.h"

namespace {

WebServer g_servidor(80);
char g_direccion[160] = "http://192.168.4.1";

const char PAGINA[] PROGMEM = R"HTML(<!doctype html>
<html lang="es"><head>
<meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Sintonía PID</title>
<style>
:root{--bg:#000;--card:#0b0b0b;--card2:#121212;--line:#232323;--line2:#333;--txt:#f2f2f2;--sub:#8c8c8c;--dim:#4a4a4a;
--rojo:#ff3b30;--ok:#f2f2f2;--mono:ui-monospace,"SF Mono",Menlo,Consolas,"Roboto Mono",monospace}
*{box-sizing:border-box}
html,body{margin:0;background:var(--bg);color:var(--txt)}
body{font:14px/1.45 system-ui,-apple-system,"Segoe UI",Roboto,sans-serif;
 background-image:radial-gradient(#161616 1px,transparent 1.2px);background-size:16px 16px}
.wrap{max-width:1280px;margin:0 auto;padding:16px}
header{display:flex;align-items:center;justify-content:space-between;gap:12px;margin:2px 2px 14px}
.marca{font:600 13px var(--mono);letter-spacing:.32em;text-transform:uppercase}
.marca b{color:var(--rojo)}
.con{font:12px var(--mono);letter-spacing:.12em;text-transform:uppercase;color:var(--sub);display:flex;align-items:center;gap:8px}
.punto{width:8px;height:8px;border-radius:50%;background:var(--dim)}
.punto.on{background:var(--txt)} .punto.err{background:var(--rojo);animation:lat 1s infinite}
@keyframes lat{50%{opacity:.25}}
.grid{display:grid;grid-template-columns:minmax(0,1fr) 380px;gap:14px}
@media(max-width:980px){.grid{grid-template-columns:minmax(0,1fr)}}
.col{display:flex;flex-direction:column;gap:14px;min-width:0}
.card{background:var(--card);border:1px solid var(--line);border-radius:22px;padding:16px}
.et{font:11px var(--mono);letter-spacing:.2em;text-transform:uppercase;color:var(--sub)}
.fila-sup{display:flex;justify-content:space-between;align-items:center;gap:10px;flex-wrap:wrap}
.lect{display:grid;grid-template-columns:repeat(4,minmax(0,1fr));gap:10px;margin-top:12px}
@media(max-width:620px){.lect{grid-template-columns:repeat(2,minmax(0,1fr))}}
.lec{background:var(--card2);border:1px solid var(--line);border-radius:16px;padding:12px 12px 10px}
.lec canvas{display:block;width:100%;height:34px;margin:8px 0 2px}
.modo{font:600 12px var(--mono);letter-spacing:.24em;text-transform:uppercase;padding:6px 12px;border-radius:99px;border:1px solid var(--line2);display:inline-flex;align-items:center;gap:8px}
.modo.m2{background:var(--txt);color:#000;border-color:var(--txt)}
.modo.m3{border-color:var(--rojo);color:var(--rojo)}
.modo.m1{border-color:var(--txt)}
.modo.m4{border-color:var(--rojo)}
details.card summary{cursor:pointer;list-style:none;display:flex;justify-content:space-between;align-items:center}
details.card summary::-webkit-details-marker{display:none}
details.card summary::after{content:'+';font:16px var(--mono);color:var(--sub)}
details[open].card summary::after{content:'−'}
.chk{margin:12px 0 0;padding:0;list-style:none;counter-reset:c}
.chk li{counter-increment:c;display:grid;grid-template-columns:26px 1fr;gap:8px;padding:10px 0;border-top:1px dashed var(--line)}
.chk li::before{content:counter(c,decimal-leading-zero);font:12px var(--mono);color:var(--rojo);padding-top:2px}
.chk button{padding:8px 14px;font-size:12px;margin-top:8px;margin-right:6px}
.ver{font:600 15px var(--mono);margin-top:8px;padding:8px 10px;border-radius:10px;background:var(--card2);border:1px solid var(--line)}
.ver.ok{border-color:var(--txt)} .ver.mal{border-color:var(--rojo);color:var(--rojo)}
.seg{display:inline-flex;border:1px solid var(--line2);border-radius:99px;padding:3px;gap:2px}
.seg button{border:0;background:transparent;color:var(--sub);padding:6px 12px;border-radius:99px;font:12px var(--mono);letter-spacing:.1em}
.seg button.on{background:var(--txt);color:#000}
button{font:inherit;color:var(--txt);background:var(--card2);border:1px solid var(--line2);border-radius:99px;padding:11px 14px;cursor:pointer;transition:transform .08s,background .15s}
button:hover{background:#1a1a1a} button:active{transform:scale(.96)} button:disabled{opacity:.35;cursor:default}
.bp{background:var(--txt);color:#000;border-color:var(--txt);font-weight:600} .bp:hover{background:#fff}
.br{background:var(--rojo);border-color:var(--rojo);color:#fff;font-weight:700;letter-spacing:.12em}
.br:hover{background:#ff5247}
.acc{display:grid;grid-template-columns:1fr 1.4fr 1fr 1.2fr;gap:8px}
.acc button{padding:14px 6px;font:600 12px var(--mono);letter-spacing:.14em;text-transform:uppercase}
#graf{display:block;width:100%;height:340px}
@media(max-width:620px){#graf{height:240px}}
.ley{display:flex;gap:16px;flex-wrap:wrap;font:11px var(--mono);letter-spacing:.1em;color:var(--sub);text-transform:uppercase;margin-top:8px}
.ley label{display:flex;gap:6px;align-items:center;cursor:pointer}
.ley i{width:14px;height:2px;display:inline-block}
.met{display:grid;grid-template-columns:repeat(5,minmax(0,1fr));gap:8px;margin-top:12px}
@media(max-width:620px){.met{grid-template-columns:repeat(2,minmax(0,1fr))}}
.met div{border-top:1px dashed var(--line2);padding-top:8px}
.met b{display:block;font:600 18px var(--mono);margin-top:2px}
.gan{display:grid;gap:12px;margin-top:12px}
.g{background:var(--card2);border:1px solid var(--line);border-radius:16px;padding:12px}
.g .top{display:flex;justify-content:space-between;align-items:baseline}
.g input[type=number]{width:120px;background:transparent;border:0;color:var(--txt);font:600 26px var(--mono);text-align:right;padding:0;outline:none}
.g input[type=number]:focus{color:var(--rojo)}
.nud{display:grid;grid-template-columns:repeat(4,1fr);gap:6px;margin-top:8px}
.nud button{padding:7px 0;font:12px var(--mono)}
input[type=range]{width:100%;margin:10px 0 0;accent-color:#f2f2f2;height:4px}
.dos{display:grid;grid-template-columns:1fr 1fr;gap:8px;margin-top:10px}
.dos button{font-size:13px}
.sug{border:1px solid var(--line2);border-radius:16px;padding:12px;margin-top:10px;background:var(--card2)}
.sug p{margin:6px 0 10px}
.sug.alerta{border-color:var(--rojo)}
.pasos{margin:10px 0 0;padding:0;list-style:none;counter-reset:p}
.pasos li{counter-increment:p;display:grid;grid-template-columns:26px 1fr;gap:8px;padding:7px 0;border-top:1px dashed var(--line);color:var(--sub)}
.pasos li::before{content:counter(p,decimal-leading-zero);font:12px var(--mono);color:var(--dim);padding-top:1px}
.pasos li.act{color:var(--txt)} .pasos li.act::before{color:var(--rojo)}
.pasos b{color:var(--txt);font-weight:600}
table{width:100%;border-collapse:collapse;font:12px var(--mono);margin-top:10px}
th{color:var(--sub);font-weight:400;text-align:right;letter-spacing:.08em;padding:6px 4px;border-bottom:1px solid var(--line)}
td{text-align:right;padding:7px 4px;border-bottom:1px dashed var(--line)}
th:first-child,td:first-child{text-align:left}
tr.mejor td{color:var(--rojo)}
td button{padding:3px 9px;font:11px var(--mono)}
.res{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;margin-top:10px}
.res div{background:var(--card2);border:1px solid var(--line);border-radius:14px;padding:10px}
.res b{display:block;font:600 20px var(--mono)}
.msg{font:12px var(--mono);color:var(--sub);margin-top:8px;min-height:1.3em}
.prog{height:4px;background:#1b1b1b;border-radius:2px;overflow:hidden;margin-top:10px}
.prog div{height:100%;width:0;background:var(--rojo);transition:width .3s}
.atajos{font:11px var(--mono);color:var(--dim);letter-spacing:.06em;margin-top:10px;line-height:1.9}
kbd{border:1px solid var(--line2);border-bottom-width:2px;border-radius:5px;padding:0 5px;color:var(--sub);font:inherit}
@media(hover:none){.atajos{display:none}}
.gr{text-transform:none}
@media(max-width:980px){.col{display:contents}.o0{order:0}.o1{order:1}.o2{order:2}.o3{order:3}.o4{order:4}.o5{order:5}.o6{order:6}.o7{order:7}.o8{order:8}}
</style></head><body><div class="wrap">

<header>
 <div class="marca">Péndulo <b>●</b> Sintonía PID</div>
 <div class="con"><span class="punto" id="pCon"></span><span id="tCon">conectando</span></div>
</header>

<div class="grid">
<div class="col">

 <details class="card o0" id="pm" open>
  <summary><span class="et">Puesta en marcha · revisa esto primero</span></summary>
  <ol class="chk">
   <li><div><b>Cero.</b> Deja el péndulo colgando quieto y pulsa HOME. α debe marcar ±180°.
    <div><button onclick="cmd('h')">Home</button></div><div class="ver" id="v1">α = —</div></div></li>
   <li><div><b>Encoder.</b> Da una vuelta completa al péndulo con la mano: α debe recorrer los 360° y volver al mismo valor.</div></li>
   <li><div><b>Motor.</b> Pulsa “Probar motor”: el brazo gira unos 30°, se detiene y regresa. <b>Fíjate hacia qué lado gira primero</b>.
    Si no se mueve: revisa los 12 V, el puente RESET–SLEEP, ENABLE (GPIO 27) y el Vref del A4988.
    <div><button onclick="cmd('t')">Probar motor</button></div></div></li>
   <li><div><b>Signo (lo más importante).</b> Sostén el péndulo vertical (α cerca de 0) e inclínalo un poco <b>hacia el lado al que giró primero el brazo</b>. α debe volverse <b>positivo</b>.
    <div class="ver" id="v4">Sostén el péndulo vertical…</div>
    <div><button id="bInv" onclick="invertir()">Invertir sentido del encoder</button></div></div></li>
   <li><div><b>Listo.</b> Con todo ✓, sostenlo vertical y pulsa INICIAR. Si el brazo empuja <i>en contra</i> y lo tira más rápido, el signo está mal: vuelve al paso 4.</div></li>
  </ol>
 </details>

 <div class="card o1">
  <div class="fila-sup">
   <span class="modo" id="modo">—</span>
   <div class="seg"><button id="bC0" onclick="cmd('r')">REF</button><button id="bC1" onclick="cmd('p')">PID</button><button id="bC2" onclick="cmd('l')">LQR</button></div>
  </div>
  <div class="lect">
   <div class="lec"><div class="et"><span class="gr">α</span> péndulo °</div><canvas id="dAlfa"></canvas></div>
   <div class="lec"><div class="et"><span class="gr">θ</span> brazo °</div><canvas id="dTheta"></canvas></div>
   <div class="lec"><div class="et">RMS <span class="gr">α</span> °</div><canvas id="dRms"></canvas></div>
   <div class="lec"><div class="et">Calidad /100</div><canvas id="dCal"></canvas></div>
  </div>
 </div>

 <div class="card o2 acc">
  <button class="bp" onclick="cmd('g')">Iniciar</button>
  <button class="br" onclick="cmd('x')">Paro</button>
  <button onclick="cmd('h')">Home</button>
  <button id="bEmp" onclick="cmd('k')">Empujón</button>
 </div>

 <div class="card o3">
  <div class="fila-sup">
   <span class="et">Respuesta en vivo</span>
   <div style="display:flex;gap:8px;flex-wrap:wrap">
    <div class="seg" id="segV"><button data-v="5">5 s</button><button data-v="10" class="on">10 s</button><button data-v="30">30 s</button></div>
    <div class="seg"><button id="bPausa" onclick="pausa()">Pausa</button><button onclick="csv()">CSV</button></div>
   </div>
  </div>
  <canvas id="graf" style="margin-top:10px"></canvas>
  <div class="ley">
   <label><input type="checkbox" id="vA" checked><i style="background:#f2f2f2"></i><span class="gr">α</span> péndulo (eje izq.)</label>
   <label><input type="checkbox" id="vT" checked><i style="background:#7a7a7a"></i><span class="gr">θ</span> brazo (eje der.)</label>
   <label><input type="checkbox" id="vU"><i style="background:#ff3b30"></i>u acel. brazo</label>
   <span>┆ <span style="color:#ff3b30">rojo</span> = empujón</span>
  </div>
  <div class="met">
   <div><span class="et">Pico |<span class="gr">α</span>|</span><b id="mPico">—</b></div>
   <div><span class="et">Media <span class="gr">α</span></span><b id="mMed">—</b></div>
   <div><span class="et">Oscilación</span><b id="mFrec">—</b></div>
   <div><span class="et">Motor al tope</span><b id="mSat">—</b></div>
   <div><span class="et">Balanceando</span><b id="mT">—</b></div>
  </div>
 </div>

 <div class="card o7">
  <div class="fila-sup"><span class="et">Pruebas guardadas</span>
   <div style="display:flex;gap:8px"><button onclick="marcar()" style="padding:7px 12px;font-size:12px">+ Marcar actual</button><button onclick="borrar()" style="padding:7px 12px;font-size:12px">Borrar</button></div></div>
  <table><thead><tr><th>#</th><th>Ctrl</th><th>Kp</th><th>Ki</th><th>Kd</th><th>RMS°</th><th>Pico emp.°</th><th>Asent. s</th><th></th></tr></thead><tbody id="tabla"></tbody></table>
  <div class="msg" id="msgTabla">Cada empujón se guarda solo. En rojo: la mejor (menor asentamiento).</div>
 </div>

</div>
<div class="col">

 <div class="card o4">
  <div class="fila-sup"><span class="et" id="titGan">Ganancias</span><span class="et" id="estGan"></span></div>
  <div class="msg" id="uniGan" style="margin-top:4px"></div>
  <div class="gan" id="gan"></div>
  <div class="dos"><button onclick="cmd('d')">Valores por defecto</button><button onclick="cmd('s')">Guardar en ESP32</button></div>
  <div class="msg" id="msgPid"></div>
  <div class="atajos"><kbd>Espacio</kbd> paro · <kbd>G</kbd> iniciar · <kbd>K</kbd> empujón · <kbd>H</kbd> home<br>
   <kbd>Q</kbd>/<kbd>A</kbd> Kp ±5% · <kbd>W</kbd>/<kbd>S</kbd> Ki ±5% · <kbd>E</kbd>/<kbd>D</kbd> Kd ±5%</div>
 </div>

 <div class="card o5">
  <span class="et">Asistente</span>
  <div class="sug" id="sug"><span class="et" id="sugT">Diagnóstico</span><p id="sugP">Esperando datos…</p><button class="bp" id="sugB" style="display:none" onclick="aplicarSug()">Aplicar</button></div>
  <ol class="pasos" id="pasos"></ol>
 </div>

 <div class="card o6">
  <span class="et">Último empujón</span>
  <div class="res"><div><span class="et">Pico</span><b id="eP">—</b></div><div><span class="et">Asienta en</span><b id="eA">—</b></div><div><span class="et">Rebotes</span><b id="eR">—</b></div></div>
  <div class="msg" id="eMsg">Con el péndulo balanceando, pulsa EMPUJÓN (o K).</div>
 </div>

 <div class="card o8">
  <span class="et">Auto-sintonía</span>
  <button class="bp" id="bAuto" style="width:100%;margin-top:10px" onclick="autoBtn()">Auto-sintonizar PID</button>
  <div class="prog"><div id="prog"></div></div>
  <div class="msg" id="msgAuto">Con el péndulo balanceando en REF o PID. Tarda 1–2 min; ten a mano PARO.</div>
 </div>

</div>
</div>
</div>
<script>
const $=id=>document.getElementById(id);
const MODOS=['ESPERA','SWING-UP','BALANCEO','FALLO','PRUEBA MOTOR'], FS=50, MAXB=FS*30, UMAX=120;
let desde=0, buf=[], st={}, ventana=10, pausado=false, fallos=0, editando={}, sug=null, emp=null, tBal=0;

/* ---------- números en matriz de puntos ---------- */
const GL={'0':'01110100011001110101110011000101110','1':'00100011000010000100001000010001110','2':'01110100010000100010001000100011111',
'3':'11111000100010000010000011000101110','4':'00010001100101010010111110001000010','5':'11111100001111000001000011000101110',
'6':'00110010001000011110100011000101110','7':'11111000010001000100010000100001000','8':'01110100011000101110100011000101110',
'9':'01110100011000101111000010001001100','-':'00000000000000011111000000000000000','+':'00000001000010011111001000010000000',
'.':'00000000000000000000000000110001100',' ':'00000000000000000000000000000000000'};
function dm(id,txt,col){const c=$(id),d=devicePixelRatio||1,W=c.clientWidth,H=c.clientHeight;
 if(c.width!=Math.round(W*d)){c.width=Math.round(W*d);c.height=Math.round(H*d)}
 const g=c.getContext('2d');g.setTransform(d,0,0,d,0,0);g.clearRect(0,0,W,H);
 const p=H/7, r=p*0.36; let x=0;
 for(const ch of txt){const s=GL[ch]||GL[' '];const w=ch=='.'?3:5,o=ch=='.'?1:0;
  for(let i=0;i<7;i++)for(let j=0;j<w;j++){const on=s[i*5+j+o]=='1';
   g.fillStyle=on?(col||'#f2f2f2'):'#1b1b1b';g.beginPath();g.arc(x+j*p+p/2,i*p+p/2,r,0,7);g.fill()}
  x+=(w+1)*p; if(x>W)break}}
const fmt=(v,n=1)=>(v>=0?'+':'')+v.toFixed(n);

/* ---------- ganancias ---------- */
/* Cada controlador usa otras unidades. REF = algoritmo del proyecto de referencia (salida = grados
   que se mueve el brazo por ciclo): su Ki da la FUERZA y su Kp la AMORTIGUACIÓN. PID = aceleración. */
const CTRL={
 0:{n:'REF',t:'Ganancias REF',u:'Unidades del proyecto de referencia: error en grados, salida = grados que avanza el brazo por ciclo.',
    r:{kp:[0,1,.005],ki:[0,10,.05],kd:[0,.2,.001],bias:[-2,2,.01]},fuerza:'ki',amort:'kp',cero:{kp:.05,ki:1,kd:.005},
    pasos:['<b>Ki (fuerza):</b> con Kp bajo y Kd = 0, sube Ki hasta que el péndulo se sostenga, aunque se meza.',
     '<b>Kp (amortiguación):</b> súbelo hasta que deje de mecerse. Si vibra rápido o zumba, bájalo.',
     '<b>Kd:</b> déjalo en 0; en este algoritmo amplifica mucho el ruido.',
     '<b>Empujón:</b> pulsa EMPUJÓN tras cada cambio y quédate con la fila roja.']},
 1:{n:'PID',t:'Ganancias PID',u:'Unidades de la simulación: error en radianes, salida = aceleración del brazo (rad/s²).',
    r:{kp:[0,1000,1],ki:[0,400,1],kd:[0,100,.5]},fuerza:'kp',amort:'kd',cero:{kp:150,ki:10,kd:2},
    pasos:['<b>Kp (fuerza):</b> pon Ki = 0 y Kd bajo. Sube Kp hasta que se sostenga, aunque oscile.',
     '<b>Kd (amortiguación):</b> súbelo hasta que la oscilación se calme. Si vibra rápido, bájalo.',
     '<b>Ki:</b> súbelo poco a poco hasta que la media de α quede en 0.',
     '<b>Empujón:</b> pulsa EMPUJÓN tras cada cambio y quédate con la fila roja.']},
 2:{n:'LQR',t:'LQR',u:'El LQR usa las ganancias calculadas en la simulación; no se ajusta aquí.',r:{},pasos:['El LQR no tiene ganancias que ajustar. Cambia a REF o PID para sintonizar.']}};
let ctrlActual=-1;
const GAN=[['kp','Kp'],['ki','Ki'],['kd','Kd'],['bias','Bias']];
$('gan').innerHTML=GAN.map(([k,L])=>`<div class="g" id="g${k}"><div class="top"><span class="et">${L}</span>
 <input type="number" id="n${k}" step="any"></div>
 <div class="nud">${(k=='bias'?[-.1,-.02,.02,.1]:[-10,-2,2,10]).map(p=>`<button onclick="nudge('${k}',${p})">${p>0?'+':''}${p}${k=='bias'?'':'%'}</button>`).join('')}</div>
 <input type="range" id="r${k}"></div>`).join('');
function cambiarControl(c){
 if(c==ctrlActual)return;ctrlActual=c;const C=CTRL[c];
 $('titGan').textContent=C.t;$('uniGan').textContent=C.u;
 for(const [k] of GAN){const R=C.r[k];$('g'+k).style.display=R?'':'none';
  if(R){const r=$('r'+k);r.min=R[0];r.max=R[1];r.step=R[2]}}
 $('pasos').innerHTML=C.pasos.map(t=>`<li><span>${t}</span></li>`).join('');
}
for(const [k] of GAN){
 const n=$('n'+k),r=$('r'+k);
 n.onfocus=()=>editando[k]=1; n.onblur=()=>{editando[k]=0};
 n.onkeydown=e=>{if(e.key=='Enter'){n.blur();enviar()}};
 n.onchange=()=>{r.value=n.value};
 r.oninput=()=>{n.value=r.value;editando[k]=1};
 r.onchange=()=>{editando[k]=0;enviar()};
}
function val(k){return parseFloat($('n'+k).value)||0}
function redondear(v){const a=Math.abs(v);return +v.toFixed(a>=100?1:a>=10?2:a>=1?3:4)}
function poner(k,v){if(k!='bias')v=Math.max(0,v);v=redondear(v);$('n'+k).value=v;$('r'+k).value=v}
async function enviar(){
 try{const j=await (await fetch(`/pid?kp=${val('kp')}&ki=${val('ki')}&kd=${val('kd')}&bias=${val('bias')}`)).json();
  $('msgPid').textContent=j.ok?`Aplicado: Kp ${val('kp')} · Ki ${val('ki')} · Kd ${val('kd')}`+(ctrlActual==0?` · Bias ${val('bias')}`:''):j.msg}catch(e){}
}
function nudge(k,p){let v=val(k);
 if(k=='bias')v+=p;else if(v==0&&p>0)v=(CTRL[ctrlActual].cero||{})[k]||1;else v*=1+p/100;
 poner(k,v);enviar()}

async function cmd(c){
 try{const j=await (await fetch('/cmd?c='+c)).json();if(!j.msg)return;
  const dest={a:'msgAuto',b:'msgAuto',k:'eMsg'}[c]||'msgPid';$(dest).textContent=j.msg}catch(e){}
}
function autoBtn(){cmd(st.af==1?'b':'a')}
async function invertir(){
 if(!(st.modo==0||st.modo==3)){$('v4').textContent='Primero pulsa PARO.';return}
 try{const j=await (await fetch('/cmd?c=i')).json();$('v4').textContent=j.msg}catch(e){}
}
function verificar(u){
 if(!u)return;const a=u[1];
 const v1=$('v1');v1.textContent=`α = ${fmt(a,1)}°`+(Math.abs(a)>170?'  ✓ colgando':'  (debe ser ±180° colgando)');v1.className='ver'+(Math.abs(a)>170?' ok':'');
 const v4=$('v4');
 if(Math.abs(a)>30){v4.className='ver';v4.textContent=`α = ${fmt(a,1)}° · sostenlo más vertical (cerca de 0°)`}
 else if(Math.abs(a)<1.5){v4.className='ver';v4.textContent=`α = ${fmt(a,1)}° · ahora inclínalo hacia el lado al que giró primero el brazo`}
 else if(a>0){v4.className='ver ok';v4.textContent=`α = ${fmt(a,1)}° · ✓ positivo: si lo inclinaste hacia donde giró el brazo, el signo es correcto`}
 else{v4.className='ver mal';v4.textContent=`α = ${fmt(a,1)}° · ✗ negativo: si lo inclinaste hacia donde giró el brazo, pulsa “Invertir sentido del encoder” y repite HOME`}
}

/* ---------- gráfica ---------- */
document.querySelectorAll('#segV button').forEach(b=>b.onclick=()=>{ventana=+b.dataset.v;
 document.querySelectorAll('#segV button').forEach(x=>x.classList.toggle('on',x==b));dibujar()});
['vA','vT','vU'].forEach(id=>$(id).onchange=dibujar);
function pausa(){pausado=!pausado;$('bPausa').classList.toggle('on',pausado);$('bPausa').textContent=pausado?'Seguir':'Pausa'}
function csv(){let s='t_ms,alfa_deg,theta_deg,u,modo,empujon\n'+buf.map(m=>m.join(',')).join('\n');
 const a=document.createElement('a');a.href=URL.createObjectURL(new Blob([s],{type:'text/csv'}));a.download='pendulo.csv';a.click()}

function dibujar(){
 const c=$('graf'),d=devicePixelRatio||1,W=c.clientWidth,H=c.clientHeight;
 if(c.width!=Math.round(W*d)){c.width=Math.round(W*d);c.height=Math.round(H*d)}
 const g=c.getContext('2d');g.setTransform(d,0,0,d,0,0);g.clearRect(0,0,W,H);
 const n=ventana*FS, D=buf.slice(-n), L=36, R=40, w=W-L-R, y0=H/2, h=H/2-12;
 let la=5,lt=20; for(const m of D){la=Math.max(la,Math.abs(m[1]));lt=Math.max(lt,Math.abs(m[2]))}
 la=Math.ceil(la/5)*5; lt=Math.ceil(lt/20)*20;
 g.fillStyle='#1d1d1d';for(let xx=L;xx<=L+w;xx+=14)for(let yy=12;yy<=H-12;yy+=14){g.fillRect(xx,yy,1.2,1.2)}
 g.strokeStyle='#2c2c2c';g.lineWidth=1;g.beginPath();g.moveTo(L,y0);g.lineTo(L+w,y0);g.stroke();
 g.font='11px ui-monospace,Menlo,Consolas,monospace';g.textAlign='right';
 for(const f of [-1,-.5,.5,1]){const yy=y0-f*h;g.fillStyle='#5a5a5a';g.fillText((f*la).toFixed(f%1?1:0)+'°',L-6,yy+4)}
 g.textAlign='left';for(const f of [-1,1]){g.fillStyle='#3d3d3d';g.fillText((f*lt)+'°',L+w+6,y0-f*h+4)}
 g.fillStyle='#5a5a5a';g.fillText('0',L-14,y0+4);
 const X=i=>L+(i+n-D.length)/(n-1)*w;
 D.forEach((m,i)=>{if(m[5]){g.strokeStyle='#ff3b30';g.setLineDash([2,4]);g.beginPath();g.moveTo(X(i),12);g.lineTo(X(i),H-12);g.stroke();g.setLineDash([])}});
 const traza=(k,esc,col,lw)=>{g.strokeStyle=col;g.lineWidth=lw;g.beginPath();
  D.forEach((m,i)=>{const yy=y0-m[k]/esc*h;i?g.lineTo(X(i),yy):g.moveTo(X(i),yy)});g.stroke()};
 if($('vU').checked)traza(3,UMAX,'rgba(255,59,48,.55)',1);
 if($('vT').checked)traza(2,lt,'#7a7a7a',1.5);
 if($('vA').checked)traza(1,la,'#f2f2f2',2);
 g.fillStyle='#3d3d3d';g.textAlign='right';g.fillText('−'+ventana+' s',L+40,H-2);g.fillText('ahora',L+w,H-2);
}

/* ---------- métricas y asistente ---------- */
function metricas(){
 const D=buf.slice(-ventana*FS).filter(m=>m[4]==2);
 if(D.length<FS)return null;
 let s=0,s2=0,pk=0,sat=0,cr=0;const med=D.reduce((a,m)=>a+m[1],0)/D.length;
 D.forEach((m,i)=>{const a=m[1];s2+=a*a;pk=Math.max(pk,Math.abs(a));if(Math.abs(m[3])>=.95*UMAX)sat++;
  if(i&&(D[i-1][1]-med)*(a-med)<0&&Math.abs(a-med)>.05)cr++});
 const rms=Math.sqrt(s2/D.length),T=D.length/FS;
 return{rms,pk,med,sat:100*sat/D.length,frec:cr/2/T,T,
  cal:Math.round(100*Math.exp(-rms/0.6)*(1-Math.min(.5,sat/D.length)))};
}
function diagnostico(M){
 const C=CTRL[st.ctrl],F=C.fuerza,A=C.amort,nom=k=>({kp:'Kp',ki:'Ki',kd:'Kd'})[k];
 if(st.ctrl==2)return{t:'Modo LQR',p:'El asistente es para REF y PID. Cambia de controlador arriba.'};
 if(st.af==1)return{t:'Auto-sintonía en curso',p:'No toques el péndulo. Las ganancias cambian solas.'};
 if(st.modo==3){const rap=tBal>0&&tBal<1.5;return{t:'Se cayó',a:1,p:rap?`Cayó casi de inmediato: le falta fuerza. Sube ${nom(F)} un 20 %.`:
   'Pulsa HOME con el péndulo colgando quieto, sostenlo vertical y pulsa INICIAR.',c:rap?{[F]:1.2}:null}}
 if(st.modo!=2||!M)return{t:'Esperando balanceo',p:'Sostén el péndulo vertical y pulsa INICIAR. Cuando diga BALANCEO aparecerá el diagnóstico.'};
 if(M.sat>15)return{t:'Motor al tope',a:1,p:`El motor pasa ${M.sat.toFixed(0)} % del tiempo en su aceleración máxima. Baja ${nom(F)} y ${nom(A)} un 15 %.`,c:{[F]:.85,[A]:.85}};
 if(M.frec>4&&M.rms>.15){const c={[A]:.8};if(st.kd>0)c.kd=.5;return{t:'Vibración rápida',a:1,p:`Oscila a ${M.frec.toFixed(1)} Hz: demasiada amortiguación amplifica el ruido del encoder. Baja ${nom(A)} un 20 %`+(st.kd>0?' y Kd a la mitad.':'.'),c}}
 if(M.rms>.6&&M.frec<=4)return{t:'Oscilación amplia y lenta',a:1,p:`Se mece ±${M.pk.toFixed(1)}° a ${M.frec.toFixed(1)} Hz: falta amortiguación. Sube ${nom(A)} un 20 %.`,c:{[A]:1.2}};
 if(Math.abs(M.med)>.3){
  if(st.ctrl==0)return{t:'α no se centra',p:`La media de α es ${fmt(M.med,2)}°. Revisa HOME (cero con el péndulo colgando quieto). Si sigue, corrige con Bias: prueba ${fmt(-M.med*0.05,2)}.`,c:{biasAdd:-M.med*0.05}};
  return{t:'α no se centra',p:`La media de α es ${fmt(M.med,2)}°. Sube Ki un 20 % (o revisa que HOME se hizo con el péndulo quieto).`,c:{ki:st.ki>0?1.2:0,kiAbs:st.ki>0?0:20}}}
 if(M.rms>.25)return{t:'Casi',p:`Balancea pero con algo de movimiento. Prueba subir ${nom(F)} un 10 % y compara con EMPUJÓN.`,c:{[F]:1.1}};
 return{t:'Bien sintonizado',p:`RMS ${M.rms.toFixed(2)}°. Pulsa EMPUJÓN para medirlo y prueba ±10 % en ${nom(A)} para ver si se asienta más rápido.`};
}
function aplicarSug(){if(!sug||!sug.c)return;
 for(const k of ['kp','ki','kd']){if(sug.c[k])poner(k,val(k)*sug.c[k])}
 if(sug.c.kiAbs)poner('ki',sug.c.kiAbs);if(sug.c.biasAdd)poner('bias',val('bias')+sug.c.biasAdd);enviar()}

/* ---------- empujón: análisis de la respuesta ---------- */
function analizarEmpujon(m){
 if(m[5]&&m[4]==2){const pre=buf.slice(-FS).filter(x=>x[4]==2);
  const base=Math.sqrt(pre.reduce((a,x)=>a+x[1]*x[1],0)/Math.max(1,pre.length));
  emp={t0:m[0],D:[],umbral:Math.max(.5,3*base)};$('eMsg').textContent='Midiendo la respuesta…';return}
 if(!emp)return;
 if(m[4]!=2){$('eMsg').textContent='Se cayó durante el empujón: ganancias muy bajas o Kd insuficiente.';emp=null;return}
 emp.D.push(m);
 if(m[0]-emp.t0<3000)return;
 let pk=0,ult=0,reb=0,ip=0;emp.D.forEach((x,i)=>{if(Math.abs(x[1])>pk){pk=Math.abs(x[1]);ip=i}if(Math.abs(x[1])>emp.umbral)ult=x[0]-emp.t0});
 for(let i=ip+1;i<emp.D.length;i++){if(emp.D[i-1][1]*emp.D[i][1]<0&&Math.abs(emp.D[i][1])>.1)reb++}
 const asent=ult/1000;$('eP').textContent=pk.toFixed(1)+'°';$('eA').textContent=asent.toFixed(2)+'s';$('eR').textContent=reb;
 $('eMsg').textContent=asent<1?'Muy buena respuesta.':asent<2?'Aceptable. Prueba subir Kd un poco.':'Lenta: sube Kd; si rebota mucho, baja Kp.';
 const M=metricas();guardar({kp:st.kp,ki:st.ki,kd:st.kd,rms:M?M.rms:null,pico:pk,asent});emp=null;
}

/* ---------- tabla de pruebas ---------- */
let pruebas=[];try{pruebas=JSON.parse(localStorage.getItem('pruebasPID')||'[]')}catch(e){}
function guardar(p){p.c=CTRL[st.ctrl].n;p.bias=st.bias;pruebas.push(p);if(pruebas.length>30)pruebas.shift();try{localStorage.setItem('pruebasPID',JSON.stringify(pruebas))}catch(e){}tabla()}
function marcar(){const M=metricas();if(!M){$('msgTabla').textContent='Primero tiene que estar balanceando.';return}
 guardar({kp:st.kp,ki:st.ki,kd:st.kd,rms:M.rms,pico:null,asent:null})}
function borrar(){pruebas=[];try{localStorage.removeItem('pruebasPID')}catch(e){}tabla()}
function usar(i){const p=pruebas[i];const c={REF:'r',PID:'p'}[p.c];
 if(p.c&&p.c!=CTRL[st.ctrl].n){if(c)cmd(c);$('msgTabla').textContent=`Cambiando a ${p.c}; pulsa Usar otra vez.`;return}
 poner('kp',p.kp);poner('ki',p.ki);poner('kd',p.kd);if(p.bias!=null)poner('bias',p.bias);enviar()}
function tabla(){
 let mejor=-1,mv=1e9;pruebas.forEach((p,i)=>{const v=p.asent!=null?p.asent:(p.rms!=null?100+p.rms:1e9);if(v<mv){mv=v;mejor=i}});
 const f=(v,n)=>v==null?'—':v.toFixed(n),g=v=>v==null?'—':String(redondear(v));
 $('tabla').innerHTML=pruebas.map((p,i)=>`<tr class="${i==mejor?'mejor':''}"><td>${i+1}</td><td>${p.c||'PID'}</td><td>${g(p.kp)}</td><td>${g(p.ki)}</td><td>${g(p.kd)}</td>
  <td>${f(p.rms,2)}</td><td>${f(p.pico,1)}</td><td>${f(p.asent,2)}</td><td><button onclick="usar(${i})">Usar</button></td></tr>`).reverse().join('');
}
tabla();

/* ---------- atajos de teclado ---------- */
document.addEventListener('keydown',e=>{
 if(e.target.tagName=='INPUT'&&e.target.type=='number')return;
 const k=e.key.toLowerCase();
 if(e.code=='Space'){e.preventDefault();cmd('x');return}
 const m={g:()=>cmd('g'),h:()=>cmd('h'),k:()=>cmd('k'),q:()=>nudge('kp',5),a:()=>nudge('kp',-5),
  w:()=>nudge('ki',5),s:()=>nudge('ki',-5),e:()=>nudge('kd',5),d:()=>nudge('kd',-5)}[k];
 if(m&&!e.ctrlKey&&!e.metaKey){e.preventDefault();m()}
});

/* ---------- ciclo principal ---------- */
let previoModo=0,tIni=0;
function actualizar(j){
 st=j;
 const mo=$('modo');mo.textContent=MODOS[j.modo]+(j.modo==3?' · '+j.falla:'');mo.className='modo m'+j.modo;
 for(let i=0;i<3;i++)$('bC'+i).className=j.ctrl==i?'on':'';
 cambiarControl(j.ctrl);
 for(const [k] of GAN)if(!editando[k]&&document.activeElement!=$('n'+k))poner(k,j[k]);
 $('estGan').textContent=j.af==1?'auto-sintonía':'';
 $('bEmp').disabled=!(j.modo==2&&j.af!=1);
 for(const m of j.m){
  if(m[4]==2&&previoModo!=2)tIni=m[0];
  if(m[4]==2)tBal=(m[0]-tIni)/1000;
  previoModo=m[4];
  if(!pausado){buf.push(m)}
  analizarEmpujon(m);
 }
 if(buf.length>MAXB)buf.splice(0,buf.length-MAXB);
 const u=j.m.length?j.m[j.m.length-1]:null;
 if(u){dm('dAlfa',fmt(u[1],1));dm('dTheta',fmt(u[2],0));verificar(u)}
 $('bInv').textContent='Invertir sentido del encoder (ahora: '+(j.inv?'invertido':'normal')+')';
 const M=metricas();
 dm('dRms',M?M.rms.toFixed(2):'-.--');dm('dCal',M?String(M.cal):'--',M&&M.cal<50?'#ff3b30':null);
 $('mPico').textContent=M?M.pk.toFixed(2)+'°':'—';$('mMed').textContent=M?fmt(M.med,2)+'°':'—';
 $('mFrec').textContent=M?M.frec.toFixed(1)+' Hz':'—';$('mSat').textContent=M?M.sat.toFixed(0)+' %':'—';
 $('mT').textContent=j.modo==2?tBal.toFixed(0)+' s':'—';
 sug=diagnostico(M);$('sugT').textContent=sug.t;$('sugP').textContent=sug.p;
 $('sug').className='sug'+(sug.a?' alerta':'');$('sugB').style.display=sug.c?'':'none';
 const C=CTRL[j.ctrl];let paso=3;
 if(j.ctrl==2)paso=0;else if(!j[C.fuerza]||(M==null&&j.modo!=2))paso=0;else if(sug&&/amortig|Vibraci/.test(sug.p))paso=1;else if(j.ctrl==1&&M&&Math.abs(M.med)>.3)paso=2;
 document.querySelectorAll('#pasos li').forEach((li,i)=>li.classList.toggle('act',i==paso));
 const b=$('bAuto');
 if(j.af==1){b.textContent='■ Detener auto-sintonía';$('prog').style.width=Math.max(3,Math.min(100,j.ar/8*100))+'%';
  $('msgAuto').textContent=`Ronda ${j.ar+1}/8 · prueba ${j.ap}`+(j.j0>0?` · mejora ${Math.max(0,100*(1-j.j/j.j0)).toFixed(0)} %`:'');}
 else{b.textContent='Auto-sintonizar PID';
  if(j.af==2){$('prog').style.width='100%';$('msgAuto').textContent=`Listo · error −${Math.max(0,100*(1-j.j/j.j0)).toFixed(0)} %. PARO y luego Guardar en ESP32.`}
  else if(j.af==3)$('msgAuto').textContent='Cancelada: '+j.am}
 b.disabled=!(j.af==1||(j.modo==2&&j.ctrl!=2));
 if(!pausado)dibujar();
}
async function bucle(){
 try{const ctl=new AbortController(),t=setTimeout(()=>ctl.abort(),1500);
  const j=await (await fetch('/datos?desde='+desde,{signal:ctl.signal})).json();clearTimeout(t);
  if(j.i<desde)buf=[];desde=j.i;actualizar(j);fallos=0;$('pCon').className='punto on';$('tCon').textContent='en línea';
 }catch(e){if(++fallos>2){$('pCon').className='punto err';$('tCon').textContent='sin conexión'}}
 setTimeout(bucle,100);
}
addEventListener('resize',dibujar);
bucle();
</script></body></html>)HTML";

char g_json[6144];

void responderJson(bool ok, const char* msg) {
    snprintf(g_json, sizeof(g_json), "{\"ok\":%s,\"msg\":\"%s\"}", ok ? "true" : "false", msg);
    g_servidor.send(200, "application/json", g_json);
}

void manejarDatos() {
    constexpr uint32_t MAX = 60;           // a 10 consultas/s llegan ~5 muestras nuevas cada vez
    static app::Muestra muestras[MAX];
    const uint32_t desde = static_cast<uint32_t>(g_servidor.arg("desde").toInt());
    uint32_t n = 0;
    const uint32_t siguiente = app::historial(desde, muestras, MAX, &n);
    const app::Resumen r = app::resumen();

    int k = snprintf(g_json, sizeof(g_json),
                     "{\"i\":%lu,\"modo\":%u,\"falla\":\"%s\",\"inv\":%s,\"ctrl\":%u,\"kp\":%.5g,\"ki\":%.5g,\"kd\":%.5g,\"bias\":%.4g,"
                     "\"so\":%lu,\"af\":%u,\"ar\":%d,\"ap\":%d,\"j0\":%.4g,\"j\":%.4g,\"am\":\"%s\",\"m\":[",
                     static_cast<unsigned long>(siguiente), r.modo, r.falla, r.invEnc ? "true" : "false", r.control, r.kp, r.ki,
                     r.kd, r.bias, static_cast<unsigned long>(r.sobretiempos), r.autoFase, r.autoRonda, r.autoPruebas,
                     r.autoJ0, r.autoJ, r.autoMensaje);
    constexpr float GRADOS = 180.0f / PI_F;
    for (uint32_t i = 0; i < n && k < static_cast<int>(sizeof(g_json)) - 64; ++i) {
        const app::Muestra& m = muestras[i];
        k += snprintf(g_json + k, sizeof(g_json) - k, "%s[%lu,%.2f,%.2f,%.1f,%u,%u]", i ? "," : "",
                      static_cast<unsigned long>(m.t_ms), m.alfa * GRADOS, m.theta * GRADOS, m.u, m.modo,
                      m.evento);
    }
    snprintf(g_json + k, sizeof(g_json) - k, "]}");
    g_servidor.sendHeader("Cache-Control", "no-store");
    g_servidor.send(200, "application/json", g_json);
}

void manejarComando() {
    const String c = g_servidor.arg("c");
    const app::Resumen r = app::resumen();
    if (c == "g" || c == "x" || c == "h") {
        app::comando(c[0]);
        responderJson(true, "");
    } else if (c == "t") {
        if (r.modo != 0 && r.modo != 3) {
            responderJson(false, "Primero pulsa PARO.");
        } else {
            app::comando('t');
            responderJson(true, "Probando motor: mira hacia dónde gira primero el brazo.");
        }
    } else if (c == "i") {
        const bool ok = app::invertirEncoder();
        if (ok) app::comando('h');                 // el cero cambia de sentido: repetir HOME
        responderJson(ok, ok ? "Invertido y guardado. Deja el péndulo colgando quieto y pulsa HOME otra vez."
                             : "Primero pulsa PARO.");
    } else if (c == "k") {
        if (r.modo != 2 || r.autoFase == 1) {
            responderJson(false, "El empujón solo funciona balanceando y sin auto-sintonía.");
        } else {
            app::comando('k');
            responderJson(true, "Empujón enviado. Midiendo la respuesta…");
        }
    } else if (c == "a") {
        if (r.modo != 2) {
            responderJson(false, "Primero pulsa INICIAR y espera a que el péndulo esté balanceando.");
        } else {
            app::comando('a');
            responderJson(true, "Auto-sintonía iniciada. No toques el péndulo; ten listo PARO.");
        }
    } else if (c == "b") {
        app::comando('b');
        responderJson(true, "Auto-sintonía detenida: quedan las mejores ganancias encontradas.");
    } else if (c == "r" || c == "p" || c == "l") {
        app::usarControl(c == "r" ? 0 : (c == "p" ? 1 : 2));
        responderJson(true, c == "r" ? "Control REF (algoritmo del proyecto de referencia)."
                                     : (c == "p" ? "Control PID (simulación)." : "Control LQR."));
    } else if (c == "d") {
        app::gananciasPorDefecto();
        responderJson(true, "Ganancias por defecto aplicadas.");
    } else if (c == "s") {
        const bool ok = app::guardarGanancias();
        responderJson(ok, ok ? "Guardadas: se cargan solas al encender."
                             : "Primero pulsa PARO: solo se guarda con el motor detenido.");
    } else {
        responderJson(false, "Comando desconocido.");
    }
}

void manejarPID() {
    const float kp = g_servidor.arg("kp").toFloat();
    const float ki = g_servidor.arg("ki").toFloat();
    const float kd = g_servidor.arg("kd").toFloat();
    const float bias = g_servidor.hasArg("bias") ? g_servidor.arg("bias").toFloat() : app::resumen().bias;
    const bool ok = app::ganancias(kp, ki, kd, bias);
    responderJson(ok, ok ? "Ganancias aplicadas." : "No se aplicaron (auto-sintonía en curso o valor negativo).");
}

void tareaWeb(void*) {
    for (;;) {
        g_servidor.handleClient();
        vTaskDelay(pdMS_TO_TICKS(2));
    }
}

}  // namespace

namespace web {

void iniciar() {
    WiFi.persistent(false);                    // no escribir la configuración WiFi en la flash
    const bool casa = WIFI_CASA_NOMBRE[0] != '\0';
    WiFi.mode(casa ? WIFI_AP_STA : WIFI_AP);
    WiFi.softAP(WIFI_NOMBRE, WIFI_CLAVE);

    if (casa) {                                // se espera aquí (máx. 10 s): el motor sigue deshabilitado
        WiFi.begin(WIFI_CASA_NOMBRE, WIFI_CASA_CLAVE);
        const uint32_t t0 = millis();
        while (WiFi.status() != WL_CONNECTED && millis() - t0 < 10000) delay(100);
        if (WiFi.status() == WL_CONNECTED) {
            MDNS.begin("pendulo");
            MDNS.addService("http", "tcp", 80);
            snprintf(g_direccion, sizeof(g_direccion), "http://%s o http://pendulo.local (o red %s: http://192.168.4.1)",
                     WiFi.localIP().toString().c_str(), WIFI_NOMBRE);
        } else {
            snprintf(g_direccion, sizeof(g_direccion), "http://192.168.4.1 (no se pudo conectar a \"%s\")",
                     WIFI_CASA_NOMBRE);
        }
    }
    WiFi.setSleep(false);                      // menos latencia en las respuestas

    g_servidor.on("/", HTTP_GET, [] { g_servidor.send(200, "text/html; charset=utf-8", PAGINA); });
    g_servidor.on("/datos", HTTP_GET, manejarDatos);
    g_servidor.on("/cmd", HTTP_GET, manejarComando);
    g_servidor.on("/pid", HTTP_GET, manejarPID);
    g_servidor.onNotFound([] { g_servidor.send(404, "text/plain", "no encontrado"); });
    g_servidor.begin();

    xTaskCreatePinnedToCore(tareaWeb, "web", 8192, nullptr, 1, nullptr, 0);
}

const char* direccion() { return g_direccion; }

}  // namespace web
