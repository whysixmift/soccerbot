#pragma once
static const char PHONE_PAGE[] = R"HTML(<!doctype html>
<html lang="id"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1,viewport-fit=cover">
<title>SoccerBot</title>
<style>
*{box-sizing:border-box}body{margin:0;background:#0b1116;color:#edf3f7;font:16px system-ui;user-select:none;-webkit-user-select:none;overscroll-behavior:none}
main{max-width:440px;margin:auto;padding:18px 20px}header,section,label{display:flex;align-items:center;justify-content:space-between}
h1{font-size:24px;letter-spacing:-1px;margin:0}em{font-style:normal;color:#baf655}#status{color:#baf655;font-size:13px}
section{margin:18px 0;padding:14px 8px;background:#141e26;border-radius:16px;text-align:center}
section div{flex:1;color:#9eb0bd;font-size:12px}strong{display:block;color:white;font: bold 20px monospace;margin-top:5px}
label{font-weight:600;font-size:14px}output{color:#baf655}input{width:100%;accent-color:#baf655;height:32px;margin:4px 0}
nav{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;width:min(100%,39svh);aspect-ratio:1;margin:4px auto;touch-action:none}
button{border:1px solid #364855;border-radius:22px;background:#1d2c37;color:white;font:bold 16px system-ui;touch-action:none;-webkit-touch-callout:none}
button:disabled{opacity:.42}nav button{font-size:36px}button.down{background:#baf655;color:#111}#halt{font-size:14px;background:#334653}
#panic,#reset{width:100%;height:56px;background:#ff6358;border:none;border-radius:16px;color:#210e0b}#reset{margin-top:10px;background:#f7ce70}
p{color:#acbbc6;text-align:center;font-size:13px;margin:12px 0}body.lock #status{color:#ff827b}
@media(orientation:landscape) and (max-height:520px){main{max-width:840px;padding-right:50vw}nav{position:fixed;right:5vw;top:2vh;width:min(42vw,92vh)}section{margin:8px 0;padding:6px}p{margin:4px}#panic,#reset{height:40px}}
</style>
<main>
<header><h1>SoccerBot <em id="bot">--</em></h1><div style="text-align:right"><b id="status">Menghubungkan</b><br><small id="ping">WebSocket</small></div></header>
<section><div>PWM kiri<strong id="left">--</strong></div><div>Yaw IMU<strong id="yaw">--</strong></div><div>PWM kanan<strong id="right">--</strong></div></section>
<label for="speed">Kecepatan <output id="value">20%</output></label>
<input type="range" min="10" max="65" value="20" step="5" id="speed">
<nav><i></i><button disabled data-dir="F" aria-label="Maju">&#8593;</button><i></i>
<button disabled data-dir="L" aria-label="Putar kiri">&#8592;</button><button id="halt">STOP</button><button disabled data-dir="R" aria-label="Putar kanan">&#8594;</button>
<i></i><button disabled data-dir="B" aria-label="Mundur">&#8595;</button></nav>
<p id="hint">Tahan untuk bergerak. Lepas untuk berhenti.</p>
<button id="panic">BERHENTI DARURAT</button>
<button id="reset" hidden>Reset setelah aman</button>
</main>
<script>
const el=id=>document.getElementById(id), dirs=[...document.querySelectorAll('[data-dir]')];
let reason="",slow=false,alive=0;
let last=null,held=null,locked=false,online=false,ws;
let seq=0,received=0,sent=0,started=0,retry=0,latency=0,panic=false;
const pending=new Map();
el('speed').oninput=e=>el('value').textContent=e.target.value+'%';
function drop(){
 if(held)held.button.classList.remove('down');
 held=null;
}
function render(){
 const state=!online?'offline':locked?'stop':slow?'slow':last.state;
 el('status').textContent={ready:'Terhubung',stop:'Terkunci',busy:'Kontrol lain',other:'Tab lain aktif',slow:'Lambat',offline:'Terputus'}[state];
 el('ping').textContent=online?latency+' ms':'WebSocket';
 document.body.classList.toggle('lock',state!=='ready');
 for(const b of dirs)b.disabled=state!=='ready';
 el('reset').hidden=!(online && locked && last.state==='stop');
 el('hint').textContent=state==='other'?'Tutup tab pengendali lain.':state==='slow'?'Menunggu data baru. Motor dihentikan.':state==='busy'?'Lepas stik atau tunggu tes serial selesai.':state==='offline'?reason||'Periksa Wi-Fi robot.':state==='stop'?'Gerakan dikunci.':'Tahan untuk bergerak. Lepas untuk berhenti.';
 if(online)el('bot').textContent=String(last.id).padStart(2,'0');
 el('yaw').textContent=online&&last.yaw!=null?last.yaw.toFixed(1)+'°':'--';
 for(const [id,k] of [['left','l'],['right','r']])el(id).textContent=online?Math.round(last[k]/10)+'%':'--';
}
function send(action){
 if(!ws||ws.readyState!==1)return;
 const now=performance.now();
 const id=++seq;
 pending.set(id,now);
 sent=now;
 ws.send([action,last?.gen||0,last?.tick||0,el('speed').value,id].join(' '));
}
function disconnect(why){
 reason=why;slow=false;
 const old=ws;
 ws=null;
 drop();online=false;last=null;pending.clear();
 retry=performance.now()+500;
 render();
 if(old)old.close();
}
function connect(){
 started=performance.now();
 const socket=ws=new WebSocket('ws://'+location.host+'/drive');
 socket.onopen=()=>{if(socket===ws)send(panic?'X':'?')};
 socket.onclose=e=>{if(socket===ws)disconnect('Socket ditutup ('+e.code+'). Menghubungkan ulang.')};
 socket.onerror=()=>{if(socket===ws)disconnect('Koneksi gagal. Menghubungkan ulang.')};
 socket.onmessage=e=>{
  if(socket!==ws)return;
  let d;
  try{d=JSON.parse(e.data)}catch{disconnect();return}
  if(!pending.has(d.seq))return;
  const now=performance.now();
  latency=Math.round(now-pending.get(d.seq));
  pending.delete(d.seq);
  alive=now;
  if(latency>=350){
   if(held)stop();
   slow=true;render();return;
  }
  slow=false;
  if(d.state!=='ready'||d.gen!==last?.gen)drop();
  if(d.state==='stop')panic=false;
  last=d;received=now;online=true;locked=panic||d.state==='stop';
  render();
 };
}
function pulse(){
 const now=performance.now();
 if(document.hidden)return;
 if(!ws){if(now>=retry)connect();return}
 if(now-Math.max(alive,started)>3500){disconnect('Robot tidak merespons. Menghubungkan ulang.');return}
 if(online&&!slow&&now-received>600){if(held)stop();slow=true;render()}
 if(ws.readyState!==1)return;
 if(held&&now-Math.max(received,held.start)>=300)stop();
 if(now-sent>=(held?60:200)&&ws.bufferedAmount===0){
  send(panic?'X':held&&now-received<250?held.button.dataset.dir:'?');
 }
}
function stop(){drop();send('S')}
for(const b of dirs){
 b.onpointerdown=e=>{
  if(held||!e.isPrimary||e.button!==0||b.disabled)return;
  e.preventDefault();b.setPointerCapture(e.pointerId);
  held={button:b,id:e.pointerId,start:performance.now()};b.classList.add('down');
  send(performance.now()-received+latency<250?b.dataset.dir:'?');
 };
 b.onpointerup=b.onpointercancel=b.onlostpointercapture=e=>{if(held?.id===e.pointerId)stop()};
 b.onpointermove=e=>{if(held?.id===e.pointerId&&document.elementFromPoint(e.clientX,e.clientY)!==b)stop()};
}
document.oncontextmenu=e=>e.preventDefault();
el('halt').onpointerdown=stop;
el('panic').onpointerdown=()=>{drop();panic=true;locked=true;render();send('X')};
el('reset').onclick=()=>{drop();send('C')};
window.onblur=window.onpagehide=()=>{if(held)stop()};
document.onvisibilitychange=()=>{
 if(document.hidden){if(held)stop();disconnect('Panel dijeda.')}
 else {retry=0;pulse()}
};
setInterval(pulse,30);connect();
</script></html>)HTML";
