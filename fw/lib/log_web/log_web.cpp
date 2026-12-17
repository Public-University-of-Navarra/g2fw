// log_web: serial log on a web page, ESP32 as WiFi access point (contract: fw/README.md).
//
// How it works:
// - `Log` writes every byte to Serial (unchanged output) and to a ring buffer of the last
//   LOG_WEB_RING_BYTES bytes. Only the loop task writes to it.
// - The web server runs in its own FreeRTOS task on core 0 (the WiFi core), so a slow phone never
//   stops loop() (core 1). The ring buffer is shared, so both sides take a mutex, only for the
//   time of a memcpy (microseconds).
// - The page asks GET /log?desde=<n>&id=<boot id> every 250 ms and gets the bytes logged since
//   byte <n>. Headers: X-Total (next <n>), X-Id (boot id), X-Perdidos (bytes that were already
//   overwritten), X-Reinicio (the ESP32 rebooted since the last request).
//
// The Arduino WebServer API uses String internally (arg(), sendHeader()); this file only passes
// it const char * and never keeps a String.
#include "log_web.h"

#include <Arduino.h>
#include <WebServer.h>
#include <WiFi.h>
#include <esp_random.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <stdlib.h>
#include <string.h>

// Access point. WPA2 needs a password of 8 characters or more.
static const char LOG_WEB_SSID[] = "DRON-G2";
static const char LOG_WEB_PASS[] = "dronG2log";
static const int LOG_WEB_CHANNEL = 6;
static const int LOG_WEB_MAX_CLIENTS = 4;
// The address is the default one of the ESP32 access point: http://192.168.4.1

// Ring buffer of the last bytes of the log (power of 2). The page shows them when it is opened.
static const uint32_t LOG_WEB_RING_BYTES = 8192;
static const uint32_t LOG_WEB_RING_MASK = LOG_WEB_RING_BYTES - 1;
static_assert((LOG_WEB_RING_BYTES & LOG_WEB_RING_MASK) == 0, "ring size must be a power of 2");

static const uint32_t LOG_WEB_TASK_STACK = 6144;  // bytes
static const UBaseType_t LOG_WEB_TASK_PRIO = 1;
static const BaseType_t LOG_WEB_TASK_CORE = 0;  // WiFi core; loop() runs on core 1

static char g_ring[LOG_WEB_RING_BYTES];
static uint32_t g_total = 0;                 // bytes written since boot ('\r' removed)
static SemaphoreHandle_t g_mutex = nullptr;  // created in log_web_begin()
static uint32_t g_requests = 0;              // written by the server task only
static uint32_t g_boot_id = 0;               // random, changes on every boot
static bool g_ready = false;

static WebServer g_server(80);
static char g_out[LOG_WEB_RING_BYTES];  // response of GET /log, used by the server task only

LogWeb Log;

extern const char LOG_WEB_PAGE[];  // at the end of this file

// ---- Log: serial + ring buffer (loop task) ----

static void ringPut(const uint8_t* buf, size_t len) {
  for (size_t i = 0; i < len; i++) {
    if (buf[i] == '\r') continue;  // lines end in "\n" on the page
    g_ring[g_total & LOG_WEB_RING_MASK] = static_cast<char>(buf[i]);
    g_total++;
  }
}

size_t LogWeb::write(uint8_t c) { return write(&c, 1); }

size_t LogWeb::write(const uint8_t* buf, size_t len) {
  if (buf == nullptr || len == 0) return 0;
  size_t n = Serial.write(buf, len);
  if (g_mutex == nullptr) {
    ringPut(buf, len);  // before log_web_begin(): no server task yet, nobody else reads
  } else if (xSemaphoreTake(g_mutex, 1) == pdTRUE) {  // the reader holds it for microseconds
    ringPut(buf, len);
    xSemaphoreGive(g_mutex);
  }  // else: this piece is not shown on the page (the serial port still has it)
  return n;
}

// ---- web server (server task) ----

// Copies into g_out the bytes logged since byte `from`. Returns the number of bytes copied.
static size_t copyFrom(uint32_t from, bool restart, uint32_t* total, uint32_t* lost,
                       bool* rebooted) {
  *lost = 0;
  *rebooted = restart;
  xSemaphoreTake(g_mutex, portMAX_DELAY);
  uint32_t end = g_total;
  uint32_t oldest = end > LOG_WEB_RING_BYTES ? end - LOG_WEB_RING_BYTES : 0;
  if (from > end) *rebooted = true;  // the page counts bytes of an older boot
  if (*rebooted) from = oldest;
  if (from < oldest) {
    *lost = oldest - from;
    from = oldest;
  }
  if (from == oldest && oldest > 0) {  // the oldest byte is mid-line: start at the next line
    while (from < end && g_ring[from & LOG_WEB_RING_MASK] != '\n') from++;
    if (from < end) from++;
  }
  size_t n = end - from;  // <= LOG_WEB_RING_BYTES
  for (size_t i = 0; i < n; i++) g_out[i] = g_ring[(from + i) & LOG_WEB_RING_MASK];
  xSemaphoreGive(g_mutex);
  *total = end;
  return n;
}

static void handleLog() {
  g_requests++;
  uint32_t from = 0;
  bool restart = false;
  if (g_server.hasArg("desde")) from = strtoul(g_server.arg("desde").c_str(), nullptr, 10);
  if (g_server.hasArg("id")) {
    uint32_t id = strtoul(g_server.arg("id").c_str(), nullptr, 10);
    restart = (id != g_boot_id);  // the page was open while the ESP32 rebooted
  }

  uint32_t total = 0, lost = 0;
  bool rebooted = false;
  size_t n = copyFrom(from, restart, &total, &lost, &rebooted);

  char num[12];
  snprintf(num, sizeof(num), "%lu", (unsigned long)total);
  g_server.sendHeader("X-Total", num);
  snprintf(num, sizeof(num), "%lu", (unsigned long)g_boot_id);
  g_server.sendHeader("X-Id", num);
  if (lost > 0) {
    snprintf(num, sizeof(num), "%lu", (unsigned long)lost);
    g_server.sendHeader("X-Perdidos", num);
  }
  if (rebooted) g_server.sendHeader("X-Reinicio", "1");
  g_server.sendHeader("Cache-Control", "no-store");
  g_server.send_P(200, "text/plain; charset=utf-8", g_out, n);
}

static void handlePage() {
  g_requests++;
  g_server.send_P(200, "text/html; charset=utf-8", LOG_WEB_PAGE, strlen(LOG_WEB_PAGE));
}

static void handleNotFound() {
  g_requests++;
  static const char msg[] = "no existe";
  g_server.send_P(404, "text/plain", msg, sizeof(msg) - 1);
}

static void serverTask(void*) {
  for (;;) {
    g_server.handleClient();
    vTaskDelay(pdMS_TO_TICKS(2));  // own task: a pause here never stops loop()
  }
}

// ---- component API ----

int log_web_begin() {
  g_mutex = xSemaphoreCreateMutex();
  if (g_mutex == nullptr) return FW_ERR_NOT_READY;
  g_boot_id = esp_random() % 1000000000UL;

  WiFi.mode(WIFI_AP);
  // FW_ERR_NOT_FOUND: the radio did not start the access point.
  if (!WiFi.softAP(LOG_WEB_SSID, LOG_WEB_PASS, LOG_WEB_CHANNEL, 0, LOG_WEB_MAX_CLIENTS)) {
    return FW_ERR_NOT_FOUND;
  }

  g_server.on("/", HTTP_GET, handlePage);
  g_server.on("/log", HTTP_GET, handleLog);
  g_server.onNotFound(handleNotFound);
  g_server.begin();

  if (xTaskCreatePinnedToCore(serverTask, "log_web", LOG_WEB_TASK_STACK, nullptr, LOG_WEB_TASK_PRIO,
                              nullptr, LOG_WEB_TASK_CORE) != pdPASS) {
    return FW_ERR_NOT_READY;
  }
  g_ready = true;
  return FW_OK;
}

int log_web_update() { return FW_OK; }  // the server task does the work

int log_web_get(log_web_data_t* out) {
  if (out == nullptr || !g_ready) return FW_ERR_NOT_READY;
  out->clients = WiFi.softAPgetStationNum();
  out->bytes = g_total;  // 32-bit read: atomic on the ESP32
  out->requests = g_requests;
  return FW_OK;
}

// ---- the page (HTML + CSS + JS, ~6 KB) ----

const char LOG_WEB_PAGE[] = R"HTML(<!DOCTYPE html>
<html lang="es"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>DRON G2 - log</title>
<style>
*{box-sizing:border-box}
body{margin:0;font:14px system-ui,sans-serif;background:#111418;color:#d8dee6;
 display:flex;flex-direction:column;height:100vh}
header{display:flex;flex-wrap:wrap;gap:8px;align-items:center;padding:8px 10px;
 background:#1b2027;border-bottom:1px solid #2c333d}
h1{font-size:15px;margin:0 8px 0 0;color:#d4d914}
#dot{width:10px;height:10px;border-radius:50%;background:#b33801;display:inline-block}
#dot.ok{background:#d4d914}
#est{color:#9aa5b1;font-size:12px;margin-right:auto}
button,input[type=search]{font:inherit;color:inherit;background:#252b34;border:1px solid #39424e;
 border-radius:8px;padding:4px 10px}
button:hover,input[type=search]:focus{border-color:#8bdae5;outline:none}
button:active{background:#323a45}
input[type=checkbox]{accent-color:#d4d914}
label{font-size:13px;color:#b6c0cb;user-select:none}
#chips{display:flex;flex-wrap:wrap;gap:6px;padding:6px 10px;background:#161a20;
 border-bottom:1px solid #2c333d;min-height:34px}
.chip{font:12px ui-monospace,monospace;padding:2px 8px;border-radius:8px}
.chip.off{opacity:.35;text-decoration:line-through}
#log{flex:1;overflow:auto;padding:6px 10px;font:13px/1.45 ui-monospace,Consolas,monospace;
 white-space:pre-wrap;word-break:break-all}
.l{border-left:3px solid transparent;padding-left:6px}
.l.err{background:rgba(179,56,1,.22);border-left-color:#b33801}
.l.info{color:#c65894;font-style:italic}
.t{color:#6b7684;margin-right:8px}
.tag{font-weight:600}
</style></head><body>
<header>
 <h1>DRON G2 &middot; log</h1><span id="dot"></span><span id="est">conectando...</span>
 <input type="search" id="q" placeholder="buscar...">
 <button id="pausa">Pausar</button><button id="limpiar">Limpiar</button>
 <button id="bajar">Descargar</button>
 <label><input type="checkbox" id="auto" checked> auto-scroll</label>
 <label><input type="checkbox" id="hora"> hora</label>
</header>
<div id="chips"></div>
<div id="log"></div>
<script>
const $=s=>document.querySelector(s),box=$('#log'),MAX=5000,MAXDOM=2000;
let desde=0,id='',pend='',all=[],paused=false,q='',hidden=new Set(),tags=new Set();
let nl=0,lastOk=0;
const tagOf=s=>{const m=/^\[([\w-]+)\]/.exec(s);return m?m[1]:''};
// Colour palette for the components: 4 base colours and lighter versions of them
const PAL=['#d4d914','#8bdae5','#c65894','#e0703a','#e6e86b','#b9e8ef','#dc8fb9','#f0a27a'];
const col=s=>{let h=0;for(const c of s)h=(h*31+c.charCodeAt(0))%997;return PAL[h%PAL.length]};
const now=()=>{const d=new Date();return d.toLocaleTimeString('es-ES',{hour12:false})+'.'+
 String(d.getMilliseconds()).padStart(3,'0')};
const show=l=>!hidden.has(l.tag)&&(!q||l.s.toLowerCase().includes(q));
function el(l){
 const d=document.createElement('div');d.className='l'+(l.err?' err':'')+(l.info?' info':'');
 if($('#hora').checked){const t=document.createElement('span');t.className='t';
  t.textContent=l.t;d.append(t)}
 if(l.tag){const b=document.createElement('span');b.className='tag';
  b.style.color=col(l.tag);b.textContent='['+l.tag+']';
  d.append(b,l.s.slice(l.tag.length+2))}else d.append(l.s);
 return d}
function scroll(){if($('#auto').checked)box.scrollTop=box.scrollHeight}
function render(){box.textContent='';const f=document.createDocumentFragment();
 all.filter(show).slice(-MAXDOM).forEach(l=>f.append(el(l)));box.append(f);scroll()}
function chip(tag){tags.add(tag);const b=document.createElement('button');b.className='chip';
 b.textContent=tag;b.style.color=col(tag);
 b.onclick=()=>{hidden.has(tag)?hidden.delete(tag):hidden.add(tag);
  b.classList.toggle('off',hidden.has(tag));render()};$('#chips').append(b)}
function add(s,info){
 const l={s:s,tag:info?'':tagOf(s),t:now(),info:!!info,err:!info&&/ ERR( |$)/.test(s)};
 all.push(l);nl++;if(all.length>MAX)all.shift();
 if(l.tag&&!tags.has(l.tag))chip(l.tag);
 if(!paused&&show(l)){box.append(el(l));
  while(box.childElementCount>MAXDOM)box.firstChild.remove()}}
function estado(ok){$('#dot').className=ok?'ok':'';
 $('#est').textContent=ok?nl+' lineas':'sin conexion: conectate a la WiFi DRON-G2'}
async function poll(){
 let ok=false;
 try{
  const c=new AbortController(),to=setTimeout(()=>c.abort(),3000);
  const r=await fetch('/log?desde='+desde+'&id='+id,{cache:'no-store',signal:c.signal});
  const txt=await r.text();clearTimeout(to);
  if(!r.ok)throw 0;
  if(r.headers.get('X-Reinicio')&&id){pend='';add('--- el ESP32 se ha reiniciado ---',1)}
  const per=+r.headers.get('X-Perdidos')||0;
  if(per)add('--- se han perdido '+per+' bytes del log ---',1);
  id=r.headers.get('X-Id')||'';desde=+r.headers.get('X-Total')||0;
  pend+=txt;const p=pend.split('\n');pend=p.pop();p.forEach(s=>add(s));
  if(p.length&&!paused)scroll();ok=true;lastOk=Date.now()
 }catch(e){}
 estado(ok);setTimeout(poll,ok?250:1000)}
$('#q').oninput=e=>{q=e.target.value.toLowerCase();render()};
$('#pausa').onclick=e=>{paused=!paused;e.target.textContent=paused?'Seguir':'Pausar';
 if(!paused)render()};
$('#limpiar').onclick=()=>{all=[];render()};
$('#hora').onchange=render;
$('#bajar').onclick=()=>{const a=document.createElement('a');
 a.href=URL.createObjectURL(new Blob([all.map(l=>l.t+' '+l.s).join('\n')+'\n'],
 {type:'text/plain'}));a.download='log_dron_'+new Date().toISOString().slice(0,19)
 .replace(/[:T]/g,'-')+'.txt';a.click()};
poll();
</script></body></html>
)HTML";
