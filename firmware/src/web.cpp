// Interfaz web para el celular. El ESP32 crea su propia red WiFi (punto de acceso), así que no hace
// falta router ni internet: conectarse a "Pendulo-ESP32" y abrir http://192.168.4.1
//
// La página (abajo, en PAGINA) pregunta /datos unas 10 veces por segundo y dibuja la gráfica en un
// <canvas>, sin librerías externas (el celular no tiene internet mientras está en esta red).
//
// Rutas:
//   GET /                         página
//   GET /datos?desde=N            JSON con el estado y las muestras nuevas desde el índice N
//   GET /cmd?c=g|x|h|a|b|p|l|r|s  iniciar, paro, home, auto-sintonía on/off, PID, LQR,
//                                 ganancias de la simulación, guardar en la flash
//   GET /pid?kp=..&ki=..&kd=..    cambiar las ganancias del PID
//
// El servidor corre en su propia tarea en el núcleo 0 (donde también está el WiFi); el lazo de
// control está en el núcleo 1 con prioridad más alta, así que la web no le quita tiempo.
#include <Arduino.h>
#include <WebServer.h>
#include <WiFi.h>

#include "app.h"
#include "config.h"

namespace {

WebServer g_servidor(80);

const char PAGINA[] PROGMEM = R"HTML(<!doctype html>
<html lang="es"><head>
<meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Péndulo invertido</title>
<style>
:root{--bg:#101418;--card:#1a2027;--txt:#e8edf2;--sub:#8b98a5;--borde:#2a323b;
--verde:#2fb36d;--rojo:#e5484d;--azul:#3e8ef7;--naranja:#f5a524;--morado:#9b6cf0}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--txt);font:15px/1.4 system-ui,-apple-system,Segoe UI,Roboto,sans-serif}
main{max-width:560px;margin:0 auto;padding:12px 16px 40px}
h1{font-size:18px;margin:4px 0 12px;display:flex;justify-content:space-between;align-items:center}
.con{font-size:12px;font-weight:400;color:var(--sub)}
.con.ok::before{content:"● ";color:var(--verde)} .con.mal::before{content:"● ";color:var(--rojo)}
.card{background:var(--card);border:1px solid var(--borde);border-radius:12px;padding:12px;margin-bottom:12px}
.est{display:grid;grid-template-columns:1fr 1fr 1fr;gap:8px;text-align:center}
.v{font-size:26px;font-weight:600;font-variant-numeric:tabular-nums}
.l{font-size:12px;color:var(--sub)}
.modo{display:inline-block;padding:3px 10px;border-radius:99px;font-weight:600;font-size:13px;background:#2a323b}
.m0{background:#2a323b}.m1{background:var(--naranja);color:#000}.m2{background:var(--verde);color:#000}.m3{background:var(--rojo)}
.falla{color:var(--rojo);font-size:13px;margin-top:6px;min-height:1em;text-align:center}
.bot{display:grid;grid-template-columns:1fr 1.3fr 1fr;gap:8px}
button{font:inherit;font-weight:600;border:0;border-radius:10px;padding:14px 8px;color:#fff;background:#2f3943;cursor:pointer}
button:active{transform:scale(.97)}
button:disabled{opacity:.4}
.b-ini{background:var(--verde);color:#000}.b-paro{background:var(--rojo);font-size:18px}.b-auto{background:var(--morado);width:100%}
canvas{width:100%;height:200px;display:block}
.ley{display:flex;gap:14px;font-size:12px;color:var(--sub);margin-top:4px}
.ley i{display:inline-block;width:10px;height:3px;vertical-align:middle;margin-right:4px}
.seg{display:grid;grid-template-columns:1fr 1fr;background:#11161b;border-radius:10px;padding:3px;margin-bottom:10px}
.seg button{padding:9px;background:transparent;color:var(--sub)}
.seg button.on{background:var(--azul);color:#fff}
.fila{display:grid;grid-template-columns:28px 1fr 74px;gap:8px;align-items:center;margin:8px 0}
.fila b{font-size:14px}
input[type=range]{width:100%;accent-color:var(--azul)}
input[type=number]{width:100%;background:#11161b;color:var(--txt);border:1px solid var(--borde);border-radius:8px;padding:7px;font:inherit;text-align:right}
.dos{display:grid;grid-template-columns:1fr 1fr;gap:8px;margin-top:8px}
.dos button{padding:11px 6px;font-size:14px}
.b-apl{background:var(--azul)}
.msg{font-size:13px;color:var(--sub);margin-top:8px;min-height:1.2em}
.prog{height:6px;background:#11161b;border-radius:3px;overflow:hidden;margin-top:8px}
.prog div{height:100%;width:0;background:var(--morado);transition:width .3s}
h2{font-size:14px;margin:0 0 8px;color:var(--sub);font-weight:600;text-transform:uppercase;letter-spacing:.04em}
</style></head><body><main>
<h1>Péndulo invertido <span id="con" class="con mal">sin conexión</span></h1>

<div class="card">
 <div style="text-align:center;margin-bottom:8px"><span id="modo" class="modo m0">—</span></div>
 <div class="est">
  <div><div class="v" id="alfa">—</div><div class="l">α péndulo (°)</div></div>
  <div><div class="v" id="theta">—</div><div class="l">θ brazo (°)</div></div>
  <div><div class="v" id="u">—</div><div class="l">u (rad/s²)</div></div>
 </div>
 <div class="falla" id="falla"></div>
</div>

<div class="card bot">
 <button class="b-ini" onclick="cmd('g')">INICIAR</button>
 <button class="b-paro" onclick="cmd('x')">PARO</button>
 <button onclick="cmd('h')">HOME</button>
</div>

<div class="card">
 <canvas id="graf"></canvas>
 <div class="ley"><span><i style="background:var(--naranja)"></i>α péndulo</span><span><i style="background:var(--azul)"></i>θ brazo</span><span>últimos 10 s</span></div>
</div>

<div class="card">
 <h2>Controlador</h2>
 <div class="seg"><button id="bPID" onclick="cmd('p')">PID</button><button id="bLQR" onclick="cmd('l')">LQR</button></div>
 <div class="fila"><b>Kp</b><input type="range" id="rkp" min="0" max="1000" step="1"><input type="number" id="nkp" step="any"></div>
 <div class="fila"><b>Ki</b><input type="range" id="rki" min="0" max="400" step="1"><input type="number" id="nki" step="any"></div>
 <div class="fila"><b>Kd</b><input type="range" id="rkd" min="0" max="100" step="0.5"><input type="number" id="nkd" step="any"></div>
 <div class="dos"><button class="b-apl" onclick="aplicar()">Aplicar</button><button onclick="cmd('r')">Valores de simulación</button></div>
 <div class="dos" style="grid-template-columns:1fr"><button onclick="cmd('s')">Guardar en el ESP32</button></div>
 <div class="msg" id="msgPid"></div>
</div>

<div class="card">
 <h2>Auto-sintonía PID</h2>
 <button class="b-auto" id="bAuto" onclick="autoBtn()">▶ AUTO-SINTONIZAR PID</button>
 <div class="prog"><div id="prog"></div></div>
 <div class="msg" id="msgAuto">Pulsa INICIAR, espera a que el péndulo balancee y luego este botón. Tarda 1–2 minutos.</div>
</div>
</main>
<script>
const $=id=>document.getElementById(id);
const MODOS=['ESPERA','SWING-UP','BALANCEO','FALLO'];
let desde=0, datos=[], ultimo={}, editando=false, fallos=0;
const N=500; // 10 s a 50 Hz

function enlazar(k){const r=$('r'+k),n=$('n'+k);
 r.oninput=()=>{n.value=r.value;editando=true};
 n.oninput=()=>{r.value=n.value;editando=true};}
['kp','ki','kd'].forEach(enlazar);

async function cmd(c){
 try{const r=await fetch('/cmd?c='+c);const j=await r.json();
  if(j.msg){($('msg'+(c=='a'||c=='b'?'Auto':'Pid'))).textContent=j.msg}
  if(c=='r')editando=false;
 }catch(e){}
}
async function aplicar(){
 const q=`kp=${$('nkp').value}&ki=${$('nki').value}&kd=${$('nkd').value}`;
 try{const j=await (await fetch('/pid?'+q)).json();$('msgPid').textContent=j.msg;if(j.ok)editando=false}catch(e){}
}
function autoBtn(){cmd(ultimo.af==1?'b':'a')}

function f1(v){return (v>=0?'+':'')+v.toFixed(1)}

function actualizar(j){
 ultimo=j;
 $('modo').textContent=MODOS[j.modo]; $('modo').className='modo m'+j.modo;
 $('falla').textContent=j.modo==3?('Falla: '+j.falla):'';
 $('bPID').className=j.lqr?'':'on'; $('bLQR').className=j.lqr?'on':'';
 if(!editando){for(const k of ['kp','ki','kd']){$('r'+k).value=j[k];$('n'+k).value=+j[k].toFixed(2)}}
 const b=$('bAuto');
 if(j.af==1){b.textContent='■ DETENER AUTO-SINTONÍA';
  $('prog').style.width=Math.max(3,Math.min(100,j.ar/8*100))+'%';
  $('msgAuto').textContent=`Ronda ${j.ar+1} de 8 · prueba ${j.ap} · ${j.am}`+(j.j0>0?` · mejora ${Math.max(0,100*(1-j.j/j.j0)).toFixed(0)} %`:'');
 }else{b.textContent='▶ AUTO-SINTONIZAR PID';
  if(j.af==2){$('prog').style.width='100%';
   $('msgAuto').textContent=`Listo: Kp=${j.kp.toFixed(1)} Ki=${j.ki.toFixed(1)} Kd=${j.kd.toFixed(1)} · el error bajó ${Math.max(0,100*(1-j.j/j.j0)).toFixed(0)} %. Pulsa PARO y luego "Guardar en el ESP32" para conservarlas.`}
  else if(j.af==3){$('msgAuto').textContent='Cancelada: '+j.am}
 }
 b.disabled=!(j.af==1||(j.modo==2&&!j.lqr));
 for(const m of j.m){datos.push(m)} if(datos.length>N)datos.splice(0,datos.length-N);
 const u=datos[datos.length-1];
 if(u){$('alfa').textContent=f1(u[1]);$('theta').textContent=f1(u[2]);$('u').textContent=u[3].toFixed(0)}
 dibujar();
}

function dibujar(){
 const c=$('graf'),d=devicePixelRatio||1,W=c.clientWidth,H=c.clientHeight;
 if(c.width!=W*d){c.width=W*d;c.height=H*d}
 const g=c.getContext('2d');g.setTransform(d,0,0,d,0,0);g.clearRect(0,0,W,H);
 let lim=20; for(const m of datos){lim=Math.max(lim,Math.abs(m[1]),Math.abs(m[2]))} lim=Math.min(Math.ceil(lim/10)*10,200);
 const y=v=>H/2-v/lim*(H/2-8), x=i=>i/(N-1)*W;
 g.strokeStyle='#2a323b';g.lineWidth=1;g.fillStyle='#8b98a5';g.font='11px system-ui';
 for(const v of [-lim,0,lim]){g.beginPath();g.moveTo(0,y(v));g.lineTo(W,y(v));g.stroke();g.fillText(v+'°',4,y(v)+(v>0?12:-3))}
 const off=N-datos.length;
 for(const [k,col] of [[2,'#3e8ef7'],[1,'#f5a524']]){g.strokeStyle=col;g.lineWidth=2;g.beginPath();
  datos.forEach((m,i)=>{const X=x(i+off),Y=y(m[k]);i?g.lineTo(X,Y):g.moveTo(X,Y)});g.stroke()}
}

async function bucle(){
 try{const ctl=new AbortController();const t=setTimeout(()=>ctl.abort(),1500);
  const r=await fetch('/datos?desde='+desde,{signal:ctl.signal});clearTimeout(t);
  const j=await r.json(); if(j.i<desde)datos=[]; desde=j.i; actualizar(j);
  fallos=0;$('con').className='con ok';$('con').textContent='conectado';
 }catch(e){if(++fallos>2){$('con').className='con mal';$('con').textContent='sin conexión'}}
 setTimeout(bucle,100);
}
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
                     "{\"i\":%lu,\"modo\":%u,\"falla\":\"%s\",\"lqr\":%s,\"kp\":%.3f,\"ki\":%.3f,\"kd\":%.3f,"
                     "\"so\":%lu,\"af\":%u,\"ar\":%d,\"ap\":%d,\"j0\":%.4g,\"j\":%.4g,\"am\":\"%s\",\"m\":[",
                     static_cast<unsigned long>(siguiente), r.modo, r.falla, r.lqr ? "true" : "false", r.kp, r.ki,
                     r.kd, static_cast<unsigned long>(r.sobretiempos), r.autoFase, r.autoRonda, r.autoPruebas,
                     r.autoJ0, r.autoJ, r.autoMensaje);
    constexpr float GRADOS = 180.0f / PI_F;
    for (uint32_t i = 0; i < n && k < static_cast<int>(sizeof(g_json)) - 64; ++i) {
        const app::Muestra& m = muestras[i];
        k += snprintf(g_json + k, sizeof(g_json) - k, "%s[%lu,%.2f,%.2f,%.1f,%u]", i ? "," : "",
                      static_cast<unsigned long>(m.t_ms), m.alfa * GRADOS, m.theta * GRADOS, m.u, m.modo);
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
    } else if (c == "a") {
        if (r.modo != 2) {
            responderJson(false, "Primero pulsa INICIAR y espera a que el péndulo esté balanceando.");
        } else {
            app::comando('a');
            responderJson(true, "Auto-sintonía iniciada. No toques el pendulo; ten listo el boton PARO.");
        }
    } else if (c == "b") {
        app::comando('b');
        responderJson(true, "Auto-sintonía detenida: quedan las mejores ganancias encontradas.");
    } else if (c == "p" || c == "l") {
        app::usarLQR(c == "l");
        responderJson(true, c == "l" ? "Balanceo con LQR." : "Balanceo con PID.");
    } else if (c == "r") {
        app::gananciasSimulacion();
        responderJson(true, "Ganancias de la simulación aplicadas.");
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
    const bool ok = app::ganancias(kp, ki, kd);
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
    WiFi.mode(WIFI_AP);
    WiFi.softAP(WIFI_NOMBRE, WIFI_CLAVE);
    WiFi.setSleep(false);                      // menos latencia en las respuestas

    g_servidor.on("/", HTTP_GET, [] { g_servidor.send(200, "text/html; charset=utf-8", PAGINA); });
    g_servidor.on("/datos", HTTP_GET, manejarDatos);
    g_servidor.on("/cmd", HTTP_GET, manejarComando);
    g_servidor.on("/pid", HTTP_GET, manejarPID);
    g_servidor.onNotFound([] { g_servidor.send(404, "text/plain", "no encontrado"); });
    g_servidor.begin();

    xTaskCreatePinnedToCore(tareaWeb, "web", 8192, nullptr, 1, nullptr, 0);
}

}  // namespace web
