#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>

const char* ssid     = "ybr";
const char* password = "harsha@555";

ESP8266WebServer server(80);

// ESP-01 UART: TX = GPIO1, RX = GPIO3
// Web button id (1..9) -> byte sent to the robot
uint8_t commands[] = {
  1, // id1 Forward
  7, // id2 Backward
  3, // id3 Left
  4, // id4 Right
  5, // id5 Say Hi
  6, // id6 Shake Hand
  2, // id7 Sit
  8, // id8 Stand
  9  // id9 Stop
};

const char webpage[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1, maximum-scale=1, user-scalable=no, viewport-fit=cover">
<meta name="theme-color" content="#0b1220">
<title>Robot Dog Controller</title>
<style>
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
html,body{margin:0;min-height:100%}
body{
  font-family:system-ui,-apple-system,"Segoe UI",Roboto,Arial,sans-serif;
  background:radial-gradient(circle at 50% -10%,#1d2f52 0,#0b1220 60%);
  color:#e8eefb;text-align:center;
  user-select:none;-webkit-user-select:none;touch-action:manipulation;
  padding-bottom:env(safe-area-inset-bottom);
}
.wrap{max-width:460px;margin:auto;padding:14px 14px 30px}

/* header */
.top{display:flex;align-items:center;justify-content:space-between;padding:8px 2px 14px}
.top h1{margin:0;font-size:20px;letter-spacing:2px}
.top small{display:block;color:#7f93b5;font-size:11px;letter-spacing:1px;text-align:left;margin-top:2px}
.pill{display:flex;align-items:center;gap:7px;font-size:12px;font-weight:600;
  background:#14213a;border:1px solid #2a3d5f;padding:7px 12px;border-radius:99px}
.dot{width:9px;height:9px;border-radius:50%;background:#e5484d;box-shadow:0 0 8px #e5484d}
.pill.on .dot{background:#30d98b;box-shadow:0 0 8px #30d98b}

/* status card */
.card{background:#111b30cc;border:1px solid #263a5c;border-radius:18px;padding:14px;backdrop-filter:blur(6px)}
.now{display:flex;align-items:center;justify-content:space-between;gap:10px;margin-bottom:14px}
.now .lbl{font-size:11px;color:#7f93b5;letter-spacing:1px;text-align:left}
.now .val{font-size:22px;font-weight:700;text-align:left;margin-top:2px}
.state{font-size:11px;font-weight:700;padding:6px 10px;border-radius:8px;background:#173a2d;color:#36e6a0}
.state.send{background:#3a3417;color:#ffd24a}
.state.err{background:#40191d;color:#ff6b72}

.sec{color:#7f93b5;text-align:left;font-size:11px;letter-spacing:1.5px;margin:18px 4px 10px;
  display:flex;justify-content:space-between;align-items:center}

.grid{display:grid;grid-template-columns:repeat(3,1fr);gap:11px}
button{
  border:0;border-radius:18px;color:#fff;font:inherit;font-weight:700;font-size:12px;letter-spacing:.5px;
  padding:0;aspect-ratio:1/0.92;display:flex;flex-direction:column;align-items:center;justify-content:center;gap:6px;
  cursor:pointer;box-shadow:0 6px 14px #0006, inset 0 1px 0 #ffffff22;
  transition:transform .08s, filter .15s, box-shadow .15s;
}
button svg{width:30px;height:30px;fill:none;stroke:#fff;stroke-width:2.2;stroke-linecap:round;stroke-linejoin:round}
button:active,button.press{transform:scale(.93);filter:brightness(1.25)}
.move{background:linear-gradient(160deg,#2087e6,#145aa8)}
.act{background:linear-gradient(160deg,#7c58cf,#523a94)}
.stop{background:linear-gradient(160deg,#e5484d,#a8242c)}
button.active{outline:3px solid #36e6a0;outline-offset:2px}
.spacer{visibility:hidden}
.actions{grid-template-columns:repeat(2,1fr)}
.actions button{aspect-ratio:auto;flex-direction:row;padding:16px 8px;justify-content:center;gap:10px;font-size:13px}
.actions button svg{width:22px;height:22px}

/* toggle */
.tog{display:flex;align-items:center;gap:8px;font-size:11px;color:#9db0d0;letter-spacing:.5px;cursor:pointer}
.sw{width:36px;height:20px;border-radius:99px;background:#26364f;position:relative;transition:.2s}
.sw::after{content:"";position:absolute;top:2px;left:2px;width:16px;height:16px;border-radius:50%;background:#fff;transition:.2s}
.tog.on .sw{background:#2087e6}.tog.on .sw::after{left:18px}

/* log */
.log{margin-top:18px;text-align:left;font-family:ui-monospace,Consolas,monospace;font-size:12px}
.log .row{display:flex;justify-content:space-between;gap:8px;padding:7px 2px;border-bottom:1px solid #1e2e4a;color:#b7c6e2}
.log .row:last-child{border:0}
.log .ok{color:#36e6a0}.log .bad{color:#ff6b72}.log .t{color:#5f7396}
.hint{color:#566a8d;font-size:11px;margin-top:16px;line-height:1.6}
@media (min-width:600px){.wrap{padding-top:30px}}
</style>
</head>
<body>
<div class="wrap">

  <div class="top">
    <div>
      <h1>ROBOT DOG</h1>
      <small>WIRELESS CONTROLLER</small>
    </div>
    <div class="pill" id="conn"><span class="dot"></span><span id="connTxt">OFFLINE</span></div>
  </div>

  <div class="card">
    <div class="now">
      <div>
        <div class="lbl">LAST COMMAND</div>
        <div class="val" id="cmd">None</div>
      </div>
      <div class="state" id="state">READY</div>
    </div>
    <div class="now" style="margin:0">
      <div style="width:100%">
        <div class="lbl">ROBOT REPLY</div>
        <div class="val" style="font-size:15px;font-weight:600" id="ack">Waiting for command</div>
      </div>
      <div class="lbl" style="text-align:right;white-space:nowrap">BYTE<br><b id="hex" style="font-size:15px;color:#e8eefb">--</b></div>
    </div>
  </div>

  <div class="sec">
    <span>MOVEMENT</span>
    <label class="tog" id="holdTog"><span>HOLD TO MOVE</span><span class="sw"></span></label>
  </div>

  <div class="grid">
    <div class="spacer"></div>
    <button class="move" data-id="1" data-k="ArrowUp"><svg viewBox="0 0 24 24"><path d="M12 19V5M5 12l7-7 7 7"/></svg>FORWARD</button>
    <div class="spacer"></div>

    <button class="move" data-id="3" data-k="ArrowLeft"><svg viewBox="0 0 24 24"><path d="M19 12H5M12 5l-7 7 7 7"/></svg>LEFT</button>
    <button class="stop" data-id="9" data-k=" "><svg viewBox="0 0 24 24"><rect x="6" y="6" width="12" height="12" rx="2" fill="#fff"/></svg>STOP</button>
    <button class="move" data-id="4" data-k="ArrowRight"><svg viewBox="0 0 24 24"><path d="M5 12h14M12 5l7 7-7 7"/></svg>RIGHT</button>

    <div class="spacer"></div>
    <button class="move" data-id="2" data-k="ArrowDown"><svg viewBox="0 0 24 24"><path d="M12 5v14M5 12l7 7 7-7"/></svg>BACKWARD</button>
    <div class="spacer"></div>
  </div>

  <div class="sec"><span>ACTIONS</span></div>

  <div class="grid actions">
    <button class="act" data-id="5" data-k="h"><svg viewBox="0 0 24 24"><path d="M7 11V5.5a1.5 1.5 0 0 1 3 0V10M10 10V4a1.5 1.5 0 0 1 3 0v6M13 10V5a1.5 1.5 0 0 1 3 0v8c0 4-2.5 7-6.5 7S4 17 4 14l-.6-3a1.4 1.4 0 0 1 2.6-.7L7 12"/></svg>SAY HI</button>
    <button class="act" data-id="6" data-k="j"><svg viewBox="0 0 24 24"><path d="M3 12h4l3-3 4 4 3-3h4M7 12v4M17 10v4"/></svg>SHAKE HAND</button>
    <button class="act" data-id="7" data-k="k"><svg viewBox="0 0 24 24"><path d="M12 4v12M6 12l6 6 6-6M5 21h14"/></svg>SIT</button>
    <button class="act" data-id="8" data-k="l"><svg viewBox="0 0 24 24"><path d="M12 20V8M6 12l6-6 6 6M5 3h14"/></svg>STAND</button>
  </div>

  <div class="card log" id="log"></div>

  <div class="hint">Keyboard: arrows = move, Space = stop, H = hi, J = shake, K = sit, L = stand</div>
</div>

<script>
const NAMES = ["", "Forward","Backward","Left","Right","Say Hi","Shake Hand","Sit","Stand","Stop"];
// web id -> byte actually sent to the robot (must match firmware table)
const BYTES = [0, 1, 7, 3, 4, 5, 6, 2, 8, 9];
const MOVES = [1,2,3,4];

const $ = id => document.getElementById(id);
let hold = false, busy = false, pending = null, activeBtn = null;

/* ---------- UI helpers ---------- */
function setState(txt, cls){ const s=$("state"); s.textContent=txt; s.className="state "+(cls||""); }
function setConn(on){ $("conn").classList.toggle("on",on); $("connTxt").textContent = on ? "CONNECTED" : "OFFLINE"; }
function buzz(ms){ if(navigator.vibrate) navigator.vibrate(ms); }
function addLog(name, msg, ok){
  const log=$("log"), r=document.createElement("div"); r.className="row";
  const t=new Date().toLocaleTimeString([], {hour12:false});
  r.innerHTML='<span><span class="t">'+t+'</span>  '+name+'</span><span class="'+(ok?'ok':'bad')+'">'+msg+'</span>';
  log.prepend(r);
  while(log.children.length>5) log.lastChild.remove();
}
function markActive(id){
  document.querySelectorAll("button.active").forEach(b=>b.classList.remove("active"));
  if(MOVES.includes(id)){
    const b=document.querySelector('button[data-id="'+id+'"]'); if(b) b.classList.add("active");
  }
}

/* ---------- command sending (one at a time, latest wins) ---------- */
async function sendCommand(id){
  if(busy){ pending = id; return; }       // keep only the newest request
  busy = true;
  const hex = "0x" + BYTES[id].toString(16).toUpperCase().padStart(2,"0");
  $("cmd").textContent = NAMES[id];
  $("hex").textContent = hex;
  $("ack").textContent = "Waiting for robot...";
  setState("SENDING","send");
  markActive(id);

  const ctl = new AbortController();
  const timer = setTimeout(()=>ctl.abort(), 2500);
  try{
    const r = await fetch("/command?id="+id, {signal:ctl.signal, cache:"no-store"});
    const txt = (await r.text()).trim();
    const ok = r.ok && !/TIMEOUT|Invalid|Missing/i.test(txt);
    $("ack").textContent = txt;
    setState(ok ? "READY" : "NO REPLY", ok ? "" : "err");
    addLog(NAMES[id], txt, ok);
    setConn(true);
    if(!ok) buzz([30,40,30]);
  }catch(e){
    $("ack").textContent = "Communication error";
    setState("ERROR","err");
    addLog(NAMES[id], "no connection", false);
    setConn(false);
    buzz([60,40,60]);
  }finally{
    clearTimeout(timer);
    busy = false;
    if(pending!==null){ const n=pending; pending=null; sendCommand(n); }
  }
}

/* ---------- buttons (pointer events = instant response) ---------- */
document.querySelectorAll("button[data-id]").forEach(b=>{
  const id = +b.dataset.id;
  b.addEventListener("contextmenu", e=>e.preventDefault());
  b.addEventListener("pointerdown", e=>{
    e.preventDefault(); b.classList.add("press"); buzz(id===9?40:15);
    activeBtn = b; sendCommand(id);
  });
  const release = ()=>{
    b.classList.remove("press");
    if(hold && MOVES.includes(id) && activeBtn===b){ activeBtn=null; pending=null; sendCommand(9); }
  };
  ["pointerup","pointerleave","pointercancel"].forEach(ev=>b.addEventListener(ev,release));
});

/* ---------- hold-to-move toggle ---------- */
$("holdTog").addEventListener("click", ()=>{
  hold = !hold; $("holdTog").classList.toggle("on",hold); buzz(10);
});

/* ---------- keyboard ---------- */
const keyDown = new Set();
document.addEventListener("keydown", e=>{
  const k = e.key.length===1 ? e.key.toLowerCase() : e.key;
  const b = document.querySelector('button[data-k="'+k+'"]');
  if(!b || keyDown.has(k)) return;
  e.preventDefault(); keyDown.add(k);
  b.classList.add("press"); sendCommand(+b.dataset.id);
});
document.addEventListener("keyup", e=>{
  const k = e.key.length===1 ? e.key.toLowerCase() : e.key;
  const b = document.querySelector('button[data-k="'+k+'"]');
  if(!b) return;
  keyDown.delete(k); b.classList.remove("press");
  if(hold && MOVES.includes(+b.dataset.id)){ pending=null; sendCommand(9); }
});

/* ---------- safety: stop if the page is hidden while holding ---------- */
document.addEventListener("visibilitychange", ()=>{
  if(document.hidden && hold && activeBtn){ activeBtn=null; pending=null; sendCommand(9); }
});

/* ---------- connection heartbeat ---------- */
async function ping(){
  if(busy) return;
  try{
    const c=new AbortController(); setTimeout(()=>c.abort(),1500);
    const r=await fetch("/ping",{signal:c.signal,cache:"no-store"});
    setConn(r.ok);
  }catch(e){ setConn(false); }
}
setInterval(ping, 3000); ping();
</script>
</body>
</html>
)rawliteral";


// Reads one line (up to '\n') from the robot, or gives up after timeoutMs
String readRobotReply(unsigned long timeoutMs) {
  String reply = "";
  unsigned long start = millis();

  while (millis() - start < timeoutMs) {
    while (Serial.available()) {
      char c = (char)Serial.read();
      if (c == '\n') {
        reply.trim();
        return reply;
      }
      if (c != '\r' && reply.length() < 40) reply += c;
    }
    delay(1);
  }
  reply.trim();
  return reply;   // may be partial or empty
}

void handleCommand() {

  if (!server.hasArg("id")) {
    server.send(400, "text/plain", "Missing command");
    return;
  }

  int id = server.arg("id").toInt();

  if (id < 1 || id > 9) {
    server.send(400, "text/plain", "Invalid command");
    return;
  }

  // throw away anything left over from a previous reply
  while (Serial.available()) Serial.read();

  Serial.write(commands[id - 1]);
  Serial.write('\n');
  Serial.flush();

  String reply = readRobotReply(500);

  if (reply.length() == 0) {
    server.send(200, "text/plain", "TIMEOUT - no reply from robot");
  } else {
    server.send(200, "text/plain", "ACK: " + reply);
  }
}

void setup() {

  Serial.begin(115200);

  WiFi.mode(WIFI_AP);
  WiFi.softAP(ssid, password);

  server.on("/", []() {
    server.send_P(200, "text/html", webpage);
  });

  server.on("/command", handleCommand);

  server.on("/ping", []() {
    server.send(200, "text/plain", "ok");
  });

  server.begin();
}

void loop() {
  server.handleClient();
}