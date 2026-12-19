#pragma once
static const char PAGE[] PROGMEM = R"rover(<!doctype html>
<html lang="en"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Rover / Field console</title>
<style>
*{box-sizing:border-box}body{margin:18px auto;padding:0 12px;max-width:900px;background:#07151d;color:#ebfbff;font:16px system-ui}
h1{font-size:21px;letter-spacing:2px}small{color:#62e6bf}main{display:grid;grid-template-columns:1.2fr 1fr;gap:14px}
section{background:#102734;border-radius:18px;padding:14px}img{width:100%;aspect-ratio:4/3;background:#061017;border-radius:10px}
button{padding:14px 6px;background:#244757;color:white;border:0;border-radius:10px;font:bold 15px system-ui;touch-action:none;user-select:none}
button:active{background:#21856d}button:disabled{opacity:.4}.row{display:grid;grid-template-columns:repeat(3,1fr);gap:6px;margin:8px 0}
#estop{background:#c62d44;width:100%;margin-top:10px}#state{font:bold 14px monospace;color:#6efbd0;min-height:38px}input{width:100%}
@media(max-width:640px){main{display:block}section{margin-bottom:10px}img{max-height:25vh;object-fit:contain}}
</style>
<h1>ROVER / <small>FIELD CONSOLE</small></h1>
<main><section><img id="view" alt="Camera offline"><div id="metrics">Waiting for sensors</div></section>
<section><div id="state">Connecting</div>
<div class="row"><button data-c="M,MANUAL">Manual</button><button data-c="M,AUTO">Auto</button><button data-c="A">Rearm</button></div>
<div class="row"><span></span><button data-drive="F">Forward</button><span></span>
<button data-drive="L">Left</button><button data-c="X">Stop</button><button data-drive="R">Right</button>
<span></span><button data-drive="B">Reverse</button></div>
<label>Speed <output id="speed"></output><input id="pwm" type="range" min="80" max="255" value="150"></label>
<small>Hold to drive. Rear distance is advisory only.</small>
<button id="estop" data-c="E">EMERGENCY STOP</button></section></main>
<script>
const el=id=>document.getElementById(id);
let drive='',online=false,manual=false;
async function send(cmd){
 try{let r=await fetch('/command?cmd='+encodeURIComponent(cmd),{method:'POST',headers:{'X-Rover':'local'},keepalive:true});
 if(!r.ok)drive=''}catch{drive=''}
}
function release(){if(drive){drive='';send('X')}}
document.querySelectorAll('[data-c]').forEach(b=>b.onclick=()=>{drive='';send(b.dataset.c)});
document.querySelectorAll('[data-drive]').forEach(b=>{
 b.onpointerdown=e=>{if(manual && online && !drive){b.setPointerCapture(e.pointerId);drive=b.dataset.drive;send('C,'+drive)}};
 b.onpointerup=b.onpointercancel=b.onlostpointercapture=release;
 b.oncontextmenu=e=>e.preventDefault();
});
el('pwm').onchange=e=>send('V,'+e.target.value);
window.onblur=release;
document.onvisibilitychange=()=>{if(document.hidden){drive='';send('X')}};
setInterval(()=>{if(drive && online && manual)send('C,'+drive)},180);
setInterval(()=>{if(!document.hidden && online)send('H')},400);
function cm(v){return v<0?'—':v+' cm'}
async function poll(){
 try{
 const r=await fetch('/status',{signal:AbortSignal.timeout(1200)});
 if(!r.ok)throw Error();
 const d=await r.json();online=true;manual=d.mode==='MANUAL'&&!d.estop;
 el('state').textContent=(d.estop?'E-STOP':d.mode)+' / '+d.status;
 el('metrics').textContent='Front '+cm(d.fd)+' · Rear '+cm(d.rd)+' · '+(d.dht==='OK'?d.t+' °C / '+d.hu+'% RH':'DHT unavailable');
 el('speed').textContent=d.spd;
 if(document.activeElement!==el('pwm'))el('pwm').value=d.spd;
 }catch{online=manual=false;el('state').textContent='UART offline';el('metrics').textContent='No fresh data'}
 if(!manual)release();
 document.querySelectorAll('[data-drive]').forEach(b=>b.disabled=!manual);
 setTimeout(poll,300)
}
function refresh(){if(!document.hidden)el('view').src='/frame?t='+Date.now();else setTimeout(refresh,800)}
el('view').onload=()=>setTimeout(refresh,240);
el('view').onerror=()=>setTimeout(refresh,1800);
poll();refresh();
</script></html>)rover";