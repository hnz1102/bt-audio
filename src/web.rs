// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Hiroshi Nakajima

//! Web UI for the settings. The pages are static; the browser loads and saves
//! the settings over a small JSON / form API, so a request needs little heap.
//! Access is protected by a login with a session cookie. The server speaks
//! plain HTTP, so use it on a trusted network only.

use std::collections::HashMap;
use std::sync::atomic::Ordering;
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::Duration;

use embedded_svc::http::Headers;
use esp_idf_svc::http::server::{Configuration, EspHttpServer};
use esp_idf_svc::http::Method;
use esp_idf_svc::io::{Read, Write};
use esp_idf_svc::sys::*;
use log::{info, warn};

use crate::config::{self, Config};

const MAX_BODY: usize = 2048;

const LOGIN_HTML: &str = r#"<!DOCTYPE html><html><head><meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>BT Audio</title>
<style>body{font-family:sans-serif;background:#10151f;color:#e2e8f0;display:flex;justify-content:center;padding-top:15vh}
form{background:#1a2233;padding:28px;border-radius:10px;width:280px}h1{font-size:1.2em;margin:0 0 16px}
label{display:block;margin:10px 0 4px;font-size:.9em}input{width:100%;box-sizing:border-box;padding:8px;border-radius:6px;border:1px solid #33415c;background:#0f1626;color:inherit}
button{margin-top:16px;width:100%;padding:10px;border:0;border-radius:6px;background:#3b82f6;color:#fff;font-weight:bold}
#e{color:#f87171;font-size:.9em;display:none;margin-top:10px}</style></head><body>
<form method="POST" action="/login"><h1>BT Audio</h1>
<label>User</label><input name="username" autocomplete="username" required>
<label>Password</label><input type="password" name="password" autocomplete="current-password" required>
<button>Log in</button><div id="e">Wrong user or password</div></form>
<script>if(location.search.includes('error'))document.getElementById('e').style.display='block'</script>
</body></html>"#;

const PAGE_HTML: &str = r##"<!DOCTYPE html><html><head><meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>BT Audio</title>
<style>body{font-family:sans-serif;background:#10151f;color:#e2e8f0;max-width:980px;margin:0 auto;padding:12px}
h1{font-size:1.3em;margin:4px 0 8px}h2{font-size:1em;margin:22px 0 6px;color:#93c5fd;border-bottom:1px solid #33415c}
label{display:block;margin:8px 0 2px;font-size:.85em}input,select{width:100%;box-sizing:border-box;padding:8px;border-radius:6px;border:1px solid #33415c;background:#0f1626;color:inherit}
button{margin:10px 8px 0 0;padding:9px 14px;border:0;border-radius:6px;background:#3b82f6;color:#fff;font-weight:bold}
button.w{background:#b45309}button.d{background:#b91c1c}button.s{background:#334155;margin:0;padding:6px 10px}
#nav{display:flex;gap:6px;align-items:center;border-bottom:1px solid #33415c;margin-bottom:8px}
#nav a{padding:8px 16px;color:#94a3b8;text-decoration:none;border-radius:6px 6px 0 0}#nav a.on{background:#1a2233;color:#e2e8f0;font-weight:bold}
#nav .r{margin-left:auto;font-size:.85em;padding:8px 4px}#now{font-size:.8em;color:#94a3b8;margin-left:8px}
#nav b,#nav a{white-space:nowrap}@media(max-width:700px){#nav{flex-wrap:wrap}#now{order:9;flex-basis:100%;margin:0 0 6px 4px}}
.tab{display:none}.tab.on{display:block}.narrow{max-width:560px}
.note{font-size:.8em;color:#94a3b8;margin-top:6px}.card{background:#1a2233;padding:10px;border-radius:8px}
#st{display:grid;grid-template-columns:auto 1fr;gap:3px 12px;font-size:.85em}
#st dt{color:#94a3b8}#st dd{margin:0}.bad{color:#f87171}
input[type=range]{padding:0;border:0;background:none;accent-color:#3b82f6}output{float:right;color:#93c5fd}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(260px,1fr));gap:0 24px}
.eqwrap{overflow-x:auto}.eqin{min-width:600px}#cv{display:block;width:100%;height:280px;touch-action:none;cursor:crosshair}
.geq{display:grid;grid-template-columns:repeat(30,1fr)}.geq div{display:flex;flex-direction:column;align-items:center;font-size:.6em;color:#94a3b8;min-width:0}
.geq input{writing-mode:vertical-lr;direction:rtl;width:16px;height:110px;margin:3px 0}.geq b{color:#93c5fd;font-weight:normal}.geq .sel b,.geq .sel span{color:#fbbf24}
.legend{display:flex;flex-wrap:wrap;gap:4px 14px;font-size:.8em;margin:6px 0}.legend label{display:flex;align-items:center;gap:5px;margin:0}.legend input{width:auto;margin:0}
.legend i{display:inline-block;width:16px;height:3px;border-radius:2px}
#band{display:flex;align-items:center;gap:8px;font-size:.85em;margin:6px 0;flex-wrap:wrap}#band b{min-width:120px;color:#fbbf24}</style></head><body>
<form id="f">
<div id="nav"><b style="font-size:1.15em;margin-right:8px">BT Audio</b><a href="#audio" id="n-audio">Audio</a><a href="#device" id="n-device">Device</a><span id="now"></span><a class="r" href="/logout">Log out</a></div>

<div class="tab" id="audio">
<label>Profile</label><div style="display:flex;gap:8px;align-items:center"><select name="profile" id="prof" style="flex:1" onchange="profSel()"></select><button type="button" class="s" onclick="profRen()">Rename</button><button type="button" class="s" onclick="profDel()">Delete</button></div>
<div class="note">Choosing a profile applies its saved audio settings at once (unsaved changes on this tab are dropped). Save stores this tab into the chosen profile; choose an empty slot and Save to make a new one. <b id="pm" style="color:#fbbf24;font-weight:normal"></b></div>
<label>Processing</label><select name="direct_mode" onchange="post('/api/live','direct_mode='+this.value);draw()"><option value="false">2.1: crossover, filters, EQ, limiter (main + woofer)</option><option value="true">Direct: Bluetooth data to L/R, volume only (woofer off)</option><option value="woofer">Direct + woofer: L/R direct, woofer (L+R) low-pass with filters, EQ and bass knob</option></select>
<div class="note">Direct passes the received audio to the main amplifier with only the main volume knob applied; at full volume it is bit-perfect. Direct + woofer keeps L/R direct and adds the woofer (its low-pass, subsonic filter, bass EQ and bass knob). Applies at once; press Save to keep it.</div>

<h2>Frequency response and graphic EQ</h2>
<div class="legend">
<label><input type="checkbox" id="c-eq" checked onchange="draw()"><i style="background:#60a5fa"></i>Graphic EQ</label>
<label><input type="checkbox" id="c-main" checked onchange="draw()"><i style="background:#4ade80"></i>L/R output</label>
<label><input type="checkbox" id="c-woof" checked onchange="draw()"><i style="background:#fb923c"></i>Woofer output</label>
<label><input type="checkbox" id="c-sum" checked onchange="draw()"><i style="background:#e2e8f0"></i>L/R + woofer</label>
</div>
<div class="eqwrap"><div class="eqin">
<canvas id="cv"></canvas>
<div id="geq" class="geq"></div>
</div></div>
<div id="band"><b id="bname">Band: --</b><button type="button" class="s" onclick="nudge(-1)">-0.5 dB</button><button type="button" class="s" onclick="nudge(1)">+0.5 dB</button><button type="button" class="s" onclick="nudge(0)">0 dB</button><button type="button" class="s" onclick="geqFlat()">Flat (all bands)</button></div>
<input type="hidden" name="geq">
<div class="note">Drag on the graph or the sliders: each column of the graph is the band above its slider. Click a band, then fine-tune it with the buttons; double-click for 0 dB. 30 bands (ISO 1/3 octave, 25 Hz-20 kHz), +/-12 dB in 0.5 dB steps, on L/R before the crossover in 2.1 mode (not in Direct). The curves are computed from the same filters as the firmware at the current sample rate; the volume knobs are not included. Large boosts make the limiter work harder; lower the software gain if it pumps.</div>

<h2>Crossover and woofer</h2>
<div class="grid">
<div><label>Crossover: L/R high-pass <output id="crossover_hz_v"></output></label><input type="range" name="crossover_hz" min="50" max="300" step="5" data-live>
<label>Crossover: woofer low-pass <output id="crossover_lp_hz_v"></output></label><input type="range" name="crossover_lp_hz" min="50" max="300" step="5" data-live>
<label style="display:flex;align-items:center;gap:8px"><input type="checkbox" id="xlink" style="width:auto;margin:0">Link the two crossover frequencies</label><input type="hidden" name="crossover_link">
<div class="note">Linked, both filters use one frequency and L/R plus woofer sum flat. Unlinked, a higher L/R high-pass leaves a dip between the two, a higher woofer low-pass a bump (up to +6 dB).</div></div>
<div><label>Woofer subsonic high-pass <output id="subsonic_hz_v"></output></label><input type="range" name="subsonic_hz" min="0" max="100" step="1" data-live>
<label>Bass EQ boost <output id="bass_eq_db_v"></output></label><input type="range" name="bass_eq_db" min="0" max="12" step="1" data-live>
<label>Bass EQ frequency <output id="bass_eq_hz_v"></output></label><input type="range" name="bass_eq_hz" min="30" max="150" step="5" data-live></div>
</div>
<h2>Level</h2>
<div class="grid">
<div><label>Software gain <output id="gain_q8_v"></output></label><input type="range" name="gain_q8" min="0" max="1024" step="4" data-live></div>
<div><label>Volume knob range (dB, 6-100)</label><input type="number" name="vol_range_db" min="6" max="100"></div>
</div>
<div class="note">The sliders apply while moving; press Save to keep them after a reboot. "Revert to saved" reloads the saved settings of the current profile and applies them at once.</div>
<button>Save</button><button type="button" class="s" style="margin:10px 8px 0 0;padding:9px 14px" onclick="revert()">Revert to saved</button><span id="rv" class="note"></span>
</div>

<div class="tab narrow" id="device">
<h2>Status</h2><dl id="st" class="card"><dt>Status</dt><dd>loading...</dd></dl>
<h2>Bluetooth</h2>
<div id="bt" class="card" style="font-size:.85em">loading...</div>
<div id="pair" class="note"></div>
<button type="button" class="w" onclick="pair()">Pairing mode (3 min)</button>
<div class="note">At boot the speaker connects to the most recent device, then to the next one if that is not reachable. New devices can pair only in pairing mode (or while no device is paired); a connected device is disconnected for it.</div>
<label>Bluetooth name (after a reboot)</label><input name="bt_name">
<h2>Power</h2>
<label>USB PD maximum voltage (mV, 5000-24000, after a reboot)</label><input type="number" name="pd_max_mv" min="5000" max="24000">
<h2>WiFi</h2>
<label>SSID</label><input name="wifi_ssid">
<label>Password</label><input type="password" name="wifi_psk" placeholder="(leave empty to keep)" autocomplete="new-password">
<label>WPS at boot when no SSID is set</label><select name="wps_enable"><option value="true">Enabled</option><option value="false">Disabled</option></select>
<button type="button" class="w" onclick="act('/api/wps','Press the WPS button on the router within 120 s.')">Start WPS now</button>
<h2>Network</h2>
<label>Host name (DHCP and syslog)</label><input name="syslog_host_name">
<label>IP mode</label><select name="ip_mode"><option value="dhcp">DHCP</option><option value="static">Static</option></select>
<label>IP address</label><input name="ip_address"><label>Subnet mask</label><input name="subnet_mask">
<label>Gateway</label><input name="gateway"><label>DNS</label><input name="dns">
<label>NTP servers</label><input name="ntp_server1"><input name="ntp_server2"><input name="ntp_server3"><input name="ntp_server4">
<label>Time zone (POSIX TZ, e.g. JST-9, UTC0, CET-1CEST,M3.5.0,M10.5.0/3)</label><input name="timezone">
<h2>Syslog</h2>
<label>Forward logs</label><select name="syslog_enable"><option value="false">Off</option><option value="true">On</option></select>
<label>Server (host[:port], UDP, default port 514)</label><input name="syslog_server">
<label>Application name</label><input name="syslog_app_name">
<h2>Account</h2>
<label>User</label><input name="web_user">
<label>New password</label><input type="password" name="web_password" placeholder="(leave empty to keep)" autocomplete="new-password">
<button>Save</button>
<button type="button" class="w" onclick="act('/api/reboot','Rebooting...')">Reboot</button>
<button type="button" class="d" onclick="confirm('Erase all settings?')&&act('/api/factory_reset','Settings erased, rebooting...')">Factory reset</button>
</div>
</form>
<script>
const $=s=>document.querySelector(s);
async function post(u,b){const r=await fetch(u,{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:b||''});if(r.status==401)location='/login';return r.text()}
async function act(u,m){alert(m);await post(u)}
// Tabs: Audio and Device, kept in the URL hash.
function tab(){const t=location.hash=='#device'?'device':'audio';for(const n of ['audio','device']){$('#'+n).classList.toggle('on',n==t);$('#n-'+n).classList.toggle('on',n==t)}if(t=='audio')draw()}
window.onhashchange=tab;
// Loads the saved settings into the form (only the keys given, or all).
async function load(keys){const r=await fetch('/api/config');if(r.status==401){location='/login';return false}if(!r.ok)return false;
const c=await r.json();PN=c.profiles;$('#prof').innerHTML=PN.map((n,i)=>'<option value="'+i+'">'+(i+1)+'. '+(n==null?'(empty)':h(n))+'</option>').join('');
const want=k=>!keys||keys.includes(k);for(const k in c){if(!want(k))continue;const e=document.querySelector('[name='+k+']');if(e)e.value=c[k]}
if(want('crossover_link')){$('#xlink').checked=c.crossover_link!='false';link()}show();
if(want('geq')){const g=(c.geq||'').split(',');GF.forEach((_,i)=>$('#g'+i).value=+g[i]||0);geqShow()}draw();return true}
// Revert to saved: the Audio tab's saved values, applied at once; the Device
// tab's unsaved edits are kept.
const AUDIO=['profile','direct_mode','gain_q8','vol_range_db','subsonic_hz','crossover_hz','crossover_lp_hz','crossover_link','bass_eq_hz','bass_eq_db','geq'];
async function revert(){const m=$('#rv');m.textContent='';try{if(!await load(AUDIO))throw 0;await post('/api/live','direct_mode='+$('[name=direct_mode]').value);live();m.textContent='Saved audio settings applied.'}catch(e){m.textContent='Could not load the saved settings.'}}
// Graphic EQ: 30 vertical sliders in a grid of equal columns; the graph's
// frequency axis puts each band at the centre of its column.
const GF=['25','31','40','50','63','80','100','125','160','200','250','315','400','500','630','800','1k','1.2k','1.6k','2k','2.5k','3.1k','4k','5k','6.3k','8k','10k','12k','16k','20k'];
const GHZ=[25,31.5,40,50,63,80,100,125,160,200,250,315,400,500,630,800,1000,1250,1600,2000,2500,3150,4000,5000,6300,8000,10000,12500,16000,20000];
GF.forEach((f,i)=>$('#geq').insertAdjacentHTML('beforeend','<div id="gc'+i+'"><b id="gv'+i+'">0</b><input type="range" id="g'+i+'" min="-12" max="12" step="0.5" value="0"><span>'+f+'</span></div>'));
const gain=i=>+$('#g'+i).value;
const geqStr=()=>GF.map((_,i)=>$('#g'+i).value).join(',');
let sel=-1;
function select(i){sel=i;GF.forEach((_,k)=>$('#gc'+k).classList.toggle('sel',k==i));const v=gain(i);$('#bname').textContent=i<0?'Band: --':'Band '+GF[i]+' Hz: '+(v>0?'+':'')+v.toFixed(1)+' dB'}
function geqShow(){GF.forEach((_,i)=>{const v=gain(i);$('#gv'+i).textContent=v>0?'+'+v:v});$('[name=geq]').value=geqStr();if(sel>=0)select(sel)}
function setBand(i,v){$('#g'+i).value=Math.max(-12,Math.min(12,Math.round(v*2)/2));geqShow();draw();live()}
function nudge(d){if(sel<0)return;setBand(sel,d?gain(sel)+d*0.5:0)}
function geqFlat(){GF.forEach((_,i)=>$('#g'+i).value=0);geqShow();draw();live()}
GF.forEach((_,i)=>{const e=$('#g'+i);e.oninput=()=>{select(i);geqShow();draw();live()};e.ondblclick=()=>{select(i);setBand(i,0)};e.onfocus=()=>select(i)});
// Linked crossover: either slider moves both.
function link(src){const on=$('#xlink').checked;$('[name=crossover_link]').value=on;if(on){const a=$('[name=crossover_hz]'),b=$('[name=crossover_lp_hz]');if(src==b)a.value=b.value;else b.value=a.value}}
const fmt={gain_q8:v=>v==0?'mute':(v/256).toFixed(2)+'x ('+(20*Math.log10(v/256)).toFixed(1)+' dB)',crossover_hz:v=>v+' Hz',crossover_lp_hz:v=>v+' Hz',subsonic_hz:v=>v<10?'off':v+' Hz',bass_eq_db:v=>v==0?'off':'+'+v+' dB',bass_eq_hz:v=>v+' Hz'};
const val=k=>+$('[name='+k+']').value;
function show(){for(const k in fmt)$('#'+k+'_v').textContent=fmt[k](val(k))}
// Live apply: one request in flight, the latest value is sent when it returns.
let busy=false,dirty=false;
async function live(){if(busy){dirty=true;return}busy=true;
try{do{dirty=false;await post('/api/live',Object.keys(fmt).map(k=>k+'='+$('[name='+k+']').value).join('&')+'&geq='+geqStr())}while(dirty)}catch(e){}busy=false}
document.querySelectorAll('[data-live]').forEach(e=>e.oninput=()=>{link(e);show();draw();live()});
$('#xlink').onchange=()=>{link();show();draw();live()};

// Frequency response: the firmware's biquads (RBJ cookbook, crossover.rs)
// evaluated at the current sample rate. A filter is [b0,b1,b2,a1,a2].
let rate=44100;
const ID=[1,0,0,0,0];
function bw(hp,f){const w=2*Math.PI*f/rate,s=Math.sin(w),c=Math.cos(w),al=s/(2*Math.SQRT1_2),a0=1+al,b0=hp?(1+c)/2:(1-c)/2,b1=hp?-(1+c):1-c;return[b0/a0,b1/a0,b0/a0,-2*c/a0,(1-al)/a0]}
function pk(f,g,q){if(g==0||f>=0.46*rate)return ID;const A=Math.pow(10,g/40),w=2*Math.PI*f/rate,s=Math.sin(w),c=Math.cos(w),al=s/(2*q),a0=1+al/A;return[(1+al*A)/a0,-2*c/a0,(1-al*A)/a0,-2*c/a0,(1-al/A)/a0]}
// Complex response of a cascade at f: [re,im].
function resp(fs,f){const w=2*Math.PI*f/rate,c1=Math.cos(w),s1=Math.sin(w),c2=Math.cos(2*w),s2=Math.sin(2*w);let re=1,im=0;
for(const[b0,b1,b2,a1,a2]of fs){const nr=b0+b1*c1+b2*c2,ni=-(b1*s1+b2*s2),dr=1+a1*c1+a2*c2,di=-(a1*s1+a2*s2),d=dr*dr+di*di,hr=(nr*dr+ni*di)/d,hi=(ni*dr-nr*di)/d;[re,im]=[re*hr-im*hi,re*hi+im*hr]}return[re,im]}
const dB=([re,im])=>10*Math.log10(re*re+im*im+1e-30);
const F0=25/Math.pow(2,1/6),F1=20000*Math.pow(2,1/6),Y0=-24,Y1=18;
function curves(){const mode=$('[name=direct_mode]').value,g=val('gain_q8')/256;
const eq=GHZ.map((f,i)=>pk(f,gain(i),4.32));
const hp=bw(true,val('crossover_hz')),lp=bw(false,val('crossover_lp_hz'));const sub=val('subsonic_hz')>=10?[bw(true,val('subsonic_hz')),bw(true,val('subsonic_hz'))]:[];
const woofer=[lp,lp,...sub,pk(val('bass_eq_hz'),val('bass_eq_db'),0.9)];
let main,woof,gm=g,gw=g;
if(mode=='false'){main=[...eq,hp,hp];woof=[...eq,...woofer]}else{main=[];gm=1;woof=mode=='woofer'?woofer:null;gw=1}
return{eq,main,woof,gm,gw}}
const cv=$('#cv'),ctx=cv.getContext('2d');let geo;
function draw(){if(!$('#audio').classList.contains('on'))return;
const dpr=window.devicePixelRatio||1,W=cv.clientWidth,H=cv.clientHeight;cv.width=W*dpr;cv.height=H*dpr;ctx.setTransform(dpr,0,0,dpr,0,0);
// The plot spans the full width so it lines up with the slider columns.
const top=14,bot=H-20,x=f=>W*Math.log(f/F0)/Math.log(F1/F0),y=d=>top+(bot-top)*(Y1-Math.max(Y0,Math.min(Y1,d)))/(Y1-Y0);geo={W,top,bot};
ctx.fillStyle='#0f1626';ctx.fillRect(0,0,W,H);ctx.font='10px sans-serif';ctx.lineWidth=1;
for(let d=Y0;d<=Y1;d+=6){ctx.strokeStyle=d==0?'#475569':'#1e293b';ctx.beginPath();ctx.moveTo(0,y(d));ctx.lineTo(W,y(d));ctx.stroke();ctx.fillStyle='#64748b';ctx.fillText((d>0?'+':'')+d+' dB',3,y(d)-2)}
for(const f of [50,100,200,500,1000,2000,5000,10000]){ctx.strokeStyle='#1e293b';ctx.beginPath();ctx.moveTo(x(f),top);ctx.lineTo(x(f),bot);ctx.stroke();ctx.fillStyle='#64748b';ctx.fillText(f>=1000?f/1000+'k':f,x(f)-8,H-6)}
GHZ.forEach((f,i)=>{$('#gc'+i).style.opacity=f>=0.46*rate?.35:1;if(i==sel){ctx.fillStyle='rgba(251,191,36,.12)';const w=W/30;ctx.fillRect(w*i,top,w,bot-top)}});
const c=curves(),N=240,fr=[...Array(N)].map((_,k)=>F0*Math.pow(F1/F0,k/(N-1))).filter(f=>f<rate/2);
const line=(col,wid,fn)=>{ctx.strokeStyle=col;ctx.lineWidth=wid;ctx.beginPath();fr.forEach((f,k)=>{const v=fn(f);k?ctx.lineTo(x(f),y(v)):ctx.moveTo(x(f),y(v))});ctx.stroke()};
const sc=([re,im],s)=>[re*s,im*s];
if($('#c-sum').checked&&c.woof)line('#e2e8f0',1.5,f=>{const m=sc(resp(c.main,f),c.gm),w=sc(resp(c.woof,f),c.gw);return dB([m[0]+w[0],m[1]+w[1]])});
if($('#c-woof').checked&&c.woof)line('#fb923c',2,f=>dB(sc(resp(c.woof,f),c.gw)));
if($('#c-main').checked)line('#4ade80',2,f=>dB(sc(resp(c.main,f),c.gm)));
if($('#c-eq').checked){line('#60a5fa',2.5,f=>dB(resp(c.eq,f)));
GHZ.forEach((f,i)=>{if(f>=0.46*rate)return;ctx.fillStyle=i==sel?'#fbbf24':'#60a5fa';ctx.beginPath();ctx.arc(x(f),y(gain(i)),i==sel?5:3.5,0,7);ctx.fill()})}
if($('[name=direct_mode]').value!='false'){ctx.fillStyle='#fbbf24';ctx.fillText('Direct mode: the graphic EQ is not used',W/2-90,top+12)}}
// Drag on the graph: the column picks the band, the height its gain.
let drag=false;
function at(e){const r=cv.getBoundingClientRect(),px=e.clientX-r.left,py=e.clientY-r.top,i=Math.max(0,Math.min(29,Math.floor(px/geo.W*30)));return[i,Y1-(py-geo.top)/(geo.bot-geo.top)*(Y1-Y0)]}
cv.onpointerdown=e=>{drag=true;cv.setPointerCapture(e.pointerId);const[i,d]=at(e);select(i);setBand(i,d)};
cv.onpointermove=e=>{if(!drag)return;const[i,d]=at(e);if(i!=sel)select(i);setBand(i,d)};
cv.onpointerup=cv.onpointercancel=()=>{drag=false};
cv.ondblclick=e=>{const[i]=at(e);select(i);setBand(i,0)};
window.onresize=draw;

const h=t=>String(t).replace(/[&<>"]/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;'}[c]));
const na=v=>v===null?'--':h(v);
const db=v=>v===null?'--':v==='mute'?'mute':v==='absent'?'not connected':v+' dB';
const up=t=>{const d=Math.floor(t/86400),h=Math.floor(t%86400/3600),m=Math.floor(t%3600/60);return(d?d+'d ':'')+h+'h '+m+'m'};
const modeName=m=>({direct:'Direct',direct_woofer:'Direct + woofer'}[m]||'2.1');
async function stat(){try{const r=await fetch('/api/status');if(r.status==401){location='/login';return}if(!r.ok)return;const s=await r.json();
if(s.rate&&s.rate!=rate){rate=s.rate;draw()}
$('#now').textContent=(s.bt_connected?(s.playing?'playing':'connected'):'not connected')+(s.rate?' / '+s.rate+' Hz':'')+' / '+modeName(s.mode)+' / '+db(s.vol_main);
const rows=[['Time',na(s.time)],['Uptime',up(s.uptime_s)],
['WiFi',na(s.ip)+' / '+h(s.ssid)+' / '+na(s.rssi)+' dBm'],
['Bluetooth',s.bt_connected?(s.playing?'playing':'connected'):'not connected'],
['Sample rate',s.rate?s.rate+' Hz':'--'],
['Mode',modeName(s.mode)],
['Volume',db(s.vol_main)+' main / '+db(s.vol_woofer)+' woofer'],
['Amplifier',s.amp_fault?'<span class="bad">FAULT</span>':'OK'],
['USB PD',s.pd_mv===null?'--':(s.pd_mv/1000).toFixed(2)+' V, '+(s.pd_ma/1000).toFixed(3)+' A (set '+(s.pd_set_mv/1000).toFixed(1)+' V)'+(s.pd_fault?' <span class="bad">'+h(s.pd_fault)+'</span>':'')],
['Heap',s.heap_free+' bytes free (min '+s.heap_min+')'],['Firmware','v'+s.version]];
$('#st').innerHTML=rows.map(([k,v])=>'<dt>'+k+'</dt><dd>'+v+'</dd>').join('')}catch(e){}}
async function bt(){if(location.hash!='#device')return;try{const r=await fetch('/api/bt');if(!r.ok)return;const b=await r.json();
$('#bt').innerHTML=b.devices.length?b.devices.map((d,i)=>'<div style="display:flex;align-items:center;gap:8px;margin:4px 0"><span style="flex:1">'+(d.name?h(d.name):'(unknown)')+' <span style="color:#94a3b8">'+d.addr+'</span>'+(d.connected?' <b style="color:#4ade80">connected</b>':'')+(i==0?' <span style="color:#93c5fd">last</span>':'')+'</span><button type="button" class="d" style="margin:0;padding:5px 10px" onclick="unpair(\''+d.addr+'\')">Remove</button></div>').join(''):'No paired devices';
$('#pair').textContent=b.pairing_s===null?(b.devices.length?'Not discoverable (paired devices can connect).':'Discoverable (no paired device yet).'):'Discoverable for pairing: '+b.pairing_s+' s left'}catch(e){}}
async function pair(){await post('/api/bt/pair');bt()}
async function unpair(a){if(confirm('Remove '+a+'?')){await post('/api/bt/remove','addr='+a);bt()}}
// Audio profiles: PN holds the names (null = empty slot).
let PN=[];
const pm=t=>$('#pm').textContent=t;
async function profSel(){const i=+$('#prof').value;if(PN[i]==null){pm('Empty slot: Save stores the current audio settings here as a new profile.');return}
pm(await post('/api/profile','action=select&idx='+i));await load(AUDIO)}
async function profRen(){const i=+$('#prof').value;if(PN[i]==null)return;const n=prompt('Profile name',PN[i]);if(n===null)return;
pm(await post('/api/profile','action=rename&idx='+i+'&name='+encodeURIComponent(n)));await load(['profile'])}
async function profDel(){const i=+$('#prof').value;if(PN[i]==null||!confirm('Delete profile '+PN[i]+'?'))return;
pm(await post('/api/profile','action=delete&idx='+i));await load(AUDIO)}
$('#f').onsubmit=async e=>{e.preventDefault();const i=+$('#prof').value;let n='';if(PN[i]==null){n=prompt('Name of the new profile','Profile '+(i+1));if(n===null)return}
alert(await post('/api/config',new URLSearchParams(new FormData(e.target)).toString()+'&profile_name='+encodeURIComponent(n)));pm('');await load(['profile'])};
window.addEventListener('hashchange',bt);
tab();load();stat();bt();setInterval(()=>{stat();bt()},5000);
</script></body></html>"##;

/// Entity tag of the main page: FNV-1a hash of its text.
fn page_etag() -> String {
    let hash = PAGE_HTML.bytes().fold(0x811c_9dc5u32, |h, b| (h ^ b as u32).wrapping_mul(0x0100_0193));
    format!("\"{hash:08x}\"")
}

// ─── Session ──────────────────────────────────────────────────────────────────

type Session = Arc<Mutex<Option<String>>>;

fn new_token() -> String {
    (0..4).map(|_| format!("{:08x}", unsafe { esp_random() })).collect()
}

fn is_auth(cookie: Option<&str>, session: &Session) -> bool {
    let guard = session.lock().unwrap();
    let Some(token) = guard.as_ref() else { return false };
    cookie
        .and_then(|h| h.split(';').find_map(|p| p.trim().strip_prefix("session=")))
        .map_or(false, |v| v == token)
}

// ─── Request helpers ─────────────────────────────────────────────────────────

fn url_decode(s: &str) -> String {
    let b = s.as_bytes();
    let mut out = Vec::with_capacity(b.len());
    let mut i = 0;
    while i < b.len() {
        match b[i] {
            b'+' => out.push(b' '),
            b'%' if i + 2 < b.len() => {
                match u8::from_str_radix(core::str::from_utf8(&b[i + 1..i + 3]).unwrap_or(""), 16) {
                    Ok(v) => {
                        out.push(v);
                        i += 2;
                    }
                    Err(_) => out.push(b'%'),
                }
            }
            c => out.push(c),
        }
        i += 1;
    }
    String::from_utf8_lossy(&out).into_owned()
}

/// Makes profile `i` the active one: its settings become the main settings
/// (stored) and apply at once.
fn profile_select(c: &mut Config, i: usize, p: &config::Profile) -> bool {
    c.set_audio(p);
    c.profile = i.to_string();
    let ok = c.save();
    crate::apply_audio(c);
    info!("web: audio profile {} '{}' selected", i + 1, p.name);
    ok
}

fn profile_action(cfg: &Mutex<Config>, form: &HashMap<String, String>, i: usize) -> (u16, String) {
    let mut c = cfg.lock().unwrap();
    let Some(p) = config::profile_load(i) else { return (404, "The profile is empty.".to_string()) };
    match form.get("action").map(String::as_str) {
        Some("select") => {
            if profile_select(&mut c, i, &p) {
                (200, format!("Profile '{}' applied.", p.name))
            } else {
                (500, "NVS write error".to_string())
            }
        }
        Some("rename") => {
            let name = config::profile_name(form.get("name").map_or("", String::as_str), i);
            if config::profile_rename(i, &name) {
                (200, format!("Renamed to '{name}'."))
            } else {
                (500, "NVS write error".to_string())
            }
        }
        Some("delete") => {
            let names = config::profile_names();
            let Some(next) = (0..config::PROFILES).find(|&j| j != i && names[j].is_some()) else {
                return (400, "The last profile cannot be deleted.".to_string());
            };
            if !config::profile_delete(i) {
                return (500, "NVS write error".to_string());
            }
            info!("web: audio profile {} '{}' deleted", i + 1, p.name);
            // Deleting the active profile switches to the first one left.
            if c.profile() == i {
                if let Some(q) = config::profile_load(next) {
                    profile_select(&mut c, next, &q);
                    return (200, format!("Deleted '{}'; profile '{}' applied.", p.name, q.name));
                }
            }
            (200, format!("Deleted '{}'.", p.name))
        }
        _ => (400, "Invalid action".to_string()),
    }
}

fn parse_form(body: &str) -> HashMap<String, String> {
    body.split('&')
        .filter_map(|pair| pair.split_once('='))
        .map(|(k, v)| (url_decode(k), url_decode(v)))
        .collect()
}

fn json_escape(s: &str) -> String {
    let mut out = String::with_capacity(s.len() + 2);
    for c in s.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '<' => out.push_str("\\u003c"),
            c if (c as u32) < 0x20 => out.push_str(&format!("\\u{:04x}", c as u32)),
            c => out.push(c),
        }
    }
    out
}

fn config_json(cfg: &Config) -> String {
    // The secrets are never sent back to the browser.
    let fields: Vec<String> = [
        ("wifi_ssid", &cfg.wifi_ssid), ("wps_enable", &cfg.wps_enable), ("syslog_host_name", &cfg.syslog_host_name),
        ("ip_mode", &cfg.ip_mode), ("ip_address", &cfg.ip_address), ("subnet_mask", &cfg.subnet_mask),
        ("gateway", &cfg.gateway), ("dns", &cfg.dns), ("ntp_server1", &cfg.ntp_server1),
        ("ntp_server2", &cfg.ntp_server2), ("ntp_server3", &cfg.ntp_server3), ("ntp_server4", &cfg.ntp_server4), ("timezone", &cfg.timezone),
        ("syslog_enable", &cfg.syslog_enable), ("syslog_server", &cfg.syslog_server),
        ("syslog_app_name", &cfg.syslog_app_name),
        ("web_user", &cfg.web_user), ("bt_name", &cfg.bt_name), ("gain_q8", &cfg.gain_q8),
        ("vol_range_db", &cfg.vol_range_db), ("pd_max_mv", &cfg.pd_max_mv),
        ("subsonic_hz", &cfg.subsonic_hz), ("crossover_hz", &cfg.crossover_hz),
        ("crossover_lp_hz", &cfg.crossover_lp_hz), ("crossover_link", &cfg.crossover_link),
        ("bass_eq_hz", &cfg.bass_eq_hz), ("bass_eq_db", &cfg.bass_eq_db),
        ("direct_mode", &cfg.direct_mode), ("geq", &cfg.geq), ("profile", &cfg.profile),
    ]
    .iter()
    .map(|(k, v)| format!("\"{k}\":\"{}\"", json_escape(v)))
    .collect();
    let names: Vec<String> = config::profile_names()
        .iter()
        .map(|n| n.as_ref().map_or("null".to_string(), |n| format!("\"{}\"", json_escape(n))))
        .collect();
    format!("{{{},\"profiles\":[{}]}}", fields.join(","), names.join(","))
}

fn status_json(cfg: &Config) -> String {
    let opt = |v: Option<String>| v.map_or("null".to_string(), |v| format!("\"{}\"", json_escape(&v)));
    let num = |v: Option<f32>| v.map_or("null".to_string(), |v| format!("{v:.1}"));
    let ip = crate::net::ip_address().map(|ip| ip.to_string());
    let rssi = crate::net::rssi().map(|r| r as f32);
    let uptime = unsafe { esp_timer_get_time() } / 1_000_000;
    let (free, min) = unsafe { (esp_get_free_heap_size(), esp_get_minimum_free_heap_size()) };
    let pd = crate::usbpd::measure();
    let volume = |i: usize| match crate::VOLUME[i].load(Ordering::Relaxed) {
        _ if !crate::AMP_PRESENT[i].load(Ordering::Relaxed) => "\"absent\"".to_string(),
        crate::VOLUME_MUTED => "\"mute\"".to_string(),
        reg => num(crate::volume_db(reg)),
    };
    let rate = crate::SAMPLE_RATE.load(Ordering::Relaxed);
    format!(
        concat!(
            "{{\"time\":{},\"uptime_s\":{},\"heap_free\":{},\"heap_min\":{},\"version\":\"{}\",",
            "\"ip\":{},\"ssid\":\"{}\",\"rssi\":{},",
            "\"bt_connected\":{},\"playing\":{},\"rate\":{},\"mode\":\"{}\",\"vol_main\":{},\"vol_woofer\":{},\"amp_fault\":{},",
            "\"pd_set_mv\":{},\"pd_mv\":{},\"pd_ma\":{},\"pd_fault\":{}}}"
        ),
        opt(crate::clock::display()), uptime, free, min, env!("CARGO_PKG_VERSION"),
        opt(ip), json_escape(&cfg.wifi_ssid), num(rssi),
        crate::BT_CONNECTED.load(Ordering::Relaxed), crate::PLAYING.load(Ordering::Relaxed),
        if rate == 0 { "null".to_string() } else { rate.to_string() },
        match crate::MODE.load(Ordering::Relaxed) {
            crate::MODE_DIRECT => "direct",
            crate::MODE_DIRECT_WOOFER => "direct_woofer",
            _ => "2.1",
        },
        volume(0), volume(1), crate::amp_fault(),
        crate::usbpd::output_mv(),
        pd.as_ref().map_or("null".to_string(), |r| r.voltage_mv.to_string()),
        pd.as_ref().map_or("null".to_string(), |r| r.current_ma.to_string()),
        opt(pd.and_then(|r| r.fault)),
    )
}

/// Bonded devices (most recent first) and the pairing window.
fn bt_json() -> String {
    let connected = crate::bt::connected();
    let devices: Vec<String> = crate::bt::devices()
        .iter()
        .map(|b| {
            format!(
                "{{\"addr\":\"{}\",\"name\":\"{}\",\"connected\":{}}}",
                crate::bt::format(b),
                json_escape(&crate::bt::name(b).unwrap_or_default()),
                connected == Some(*b)
            )
        })
        .collect();
    let pairing = crate::bt::pairing_remaining().map_or("null".to_string(), |s| s.to_string());
    format!("{{\"pairing_s\":{pairing},\"devices\":[{}]}}", devices.join(","))
}

/// Keeps a numeric setting inside its range so a typo cannot store nonsense.
fn clamped(value: &str, min: i64, max: i64, fallback: i64) -> String {
    value.trim().parse::<i64>().unwrap_or(fallback).clamp(min, max).to_string()
}

fn restart_soon() {
    thread::spawn(|| {
        thread::sleep(Duration::from_millis(700));
        unsafe { esp_restart() }
    });
}

// ─── Server ───────────────────────────────────────────────────────────────────

pub fn start(cfg: Arc<Mutex<Config>>) -> anyhow::Result<EspHttpServer<'static>> {
    let session: Session = Arc::new(Mutex::new(None));
    let conf = Configuration { max_uri_handlers: 16, max_open_sockets: 2, ..Default::default() };
    let mut server = EspHttpServer::new(&conf)?;

    // Browsers ask for it on every page; answer without a body instead of a 404.
    server.fn_handler("/favicon.ico", Method::Get, |request| {
        request.into_status_response(204)?;
        Ok::<(), anyhow::Error>(())
    })?;

    server.fn_handler("/login", Method::Get, |request| {
        request.into_ok_response()?.write_all(LOGIN_HTML.as_bytes())?;
        Ok::<(), anyhow::Error>(())
    })?;

    let (cfg_c, session_c) = (cfg.clone(), session.clone());
    server.fn_handler("/login", Method::Post, move |mut request| {
        let len = (request.content_len().unwrap_or(0) as usize).min(512);
        let mut buf = vec![0u8; len];
        request.read_exact(&mut buf).unwrap_or(());
        let form = parse_form(&String::from_utf8_lossy(&buf));
        let valid = {
            let c = cfg_c.lock().unwrap();
            form.get("username") == Some(&c.web_user) && form.get("password") == Some(&c.web_password)
        };
        if valid {
            let token = new_token();
            let cookie = format!("session={token}; Path=/; HttpOnly; SameSite=Strict");
            *session_c.lock().unwrap() = Some(token);
            request.into_response(302, Some("Found"), &[("Set-Cookie", cookie.as_str()), ("Location", "/")])?;
        } else {
            warn!("web: failed login");
            request.into_response(302, Some("Found"), &[("Location", "/login?error=1")])?;
        }
        Ok::<(), anyhow::Error>(())
    })?;

    let session_c = session.clone();
    server.fn_handler("/logout", Method::Get, move |request| {
        *session_c.lock().unwrap() = None;
        request.into_response(302, Some("Found"), &[("Set-Cookie", "session=; Path=/; Max-Age=0"), ("Location", "/login")])?;
        Ok::<(), anyhow::Error>(())
    })?;

    let session_c = session.clone();
    server.fn_handler("/", Method::Get, move |request| {
        if !is_auth(request.header("Cookie"), &session_c) {
            request.into_response(302, Some("Found"), &[("Location", "/login")])?;
            return Ok::<(), anyhow::Error>(());
        }
        // A reload only revalidates the page: sending it again over WiFi
        // made the A2DP stream drop packets.
        let etag = page_etag();
        if request.header("If-None-Match") == Some(etag.as_str()) {
            request.into_response(304, Some("Not Modified"), &[("ETag", etag.as_str())])?;
            return Ok(());
        }
        let headers = [("Content-Type", "text/html; charset=UTF-8"), ("ETag", etag.as_str()), ("Cache-Control", "no-cache")];
        let mut response = request.into_response(200, Some("OK"), &headers)?;
        response.write_all(PAGE_HTML.as_bytes())?;
        Ok(())
    })?;

    let (cfg_c, session_c) = (cfg.clone(), session.clone());
    server.fn_handler("/api/config", Method::Get, move |request| {
        if !is_auth(request.header("Cookie"), &session_c) {
            request.into_status_response(401)?.write_all(b"Unauthorized")?;
            return Ok::<(), anyhow::Error>(());
        }
        let json = config_json(&cfg_c.lock().unwrap());
        request
            .into_response(200, Some("OK"), &[("Content-Type", "application/json")])?
            .write_all(json.as_bytes())?;
        Ok(())
    })?;

    let (cfg_c, session_c) = (cfg.clone(), session.clone());
    server.fn_handler("/api/config", Method::Post, move |mut request| {
        if !is_auth(request.header("Cookie"), &session_c) {
            request.into_status_response(401)?.write_all(b"Unauthorized")?;
            return Ok::<(), anyhow::Error>(());
        }
        let len = (request.content_len().unwrap_or(0) as usize).min(MAX_BODY);
        let mut buf = vec![0u8; len];
        request.read_exact(&mut buf).unwrap_or(());
        let form = parse_form(&String::from_utf8_lossy(&buf));

        let (ok, snapshot) = {
            let mut c = cfg_c.lock().unwrap();
            macro_rules! text {
                ($($field:ident),*) => {$(
                    if let Some(v) = form.get(stringify!($field)) { c.$field = v.trim().to_string(); }
                )*};
            }
            text!(wifi_ssid, wps_enable, syslog_host_name, ip_mode, ip_address, subnet_mask, gateway, dns,
                  ntp_server1, ntp_server2, ntp_server3, ntp_server4, timezone, syslog_enable, syslog_server,
                  syslog_app_name, web_user, bt_name);
            // The secrets are only replaced when something was typed.
            if let Some(v) = form.get("wifi_psk").filter(|v| !v.is_empty()) {
                c.wifi_psk = v.clone();
            }
            if let Some(v) = form.get("web_password").filter(|v| !v.is_empty()) {
                c.web_password = v.clone();
            }
            if let Some(v) = form.get("gain_q8") { c.gain_q8 = clamped(v, 0, 1024, 256); }
            if let Some(v) = form.get("vol_range_db") { c.vol_range_db = clamped(v, 6, 100, 60); }
            if let Some(v) = form.get("pd_max_mv") { c.pd_max_mv = clamped(v, 5000, 24000, 24000); }
            if let Some(v) = form.get("subsonic_hz") { c.subsonic_hz = clamped(v, 0, 100, 30); }
            if let Some(v) = form.get("crossover_hz") { c.crossover_hz = clamped(v, 50, 300, 150); }
            if let Some(v) = form.get("crossover_lp_hz") { c.crossover_lp_hz = clamped(v, 50, 300, 150); }
            if let Some(v) = form.get("crossover_link") {
                c.crossover_link = if v == "false" { "false" } else { "true" }.to_string();
            }
            if let Some(v) = form.get("bass_eq_hz") { c.bass_eq_hz = clamped(v, 30, 150, 60); }
            if let Some(v) = form.get("bass_eq_db") { c.bass_eq_db = clamped(v, 0, 12, 6); }
            if let Some(v) = form.get("geq") {
                c.geq = crate::config::format_geq(&crate::config::parse_geq(v));
            }
            if let Some(v) = form.get("direct_mode") {
                c.direct_mode = match v.as_str() { "true" | "woofer" => v.as_str(), _ => "false" }.to_string();
            }
            // The audio settings go to the chosen profile (a new one when
            // that slot is empty), which becomes the active one.
            let slot = form
                .get("profile")
                .and_then(|v| v.trim().parse::<usize>().ok())
                .filter(|&i| i < config::PROFILES)
                .unwrap_or(c.profile());
            c.profile = slot.to_string();
            let name = form
                .get("profile_name")
                .filter(|n| !n.trim().is_empty())
                .cloned()
                .or_else(|| config::profile_load(slot).map(|p| p.name))
                .unwrap_or_default();
            let ok = c.save() & config::profile_store(slot, &name, &c);
            (ok, c.clone())
        };

        // These apply at once; the rest needs a reboot.
        crate::clock::set_timezone(&snapshot.timezone);
        crate::apply_audio(&snapshot);
        crate::syslog::apply(&snapshot);

        if ok {
            info!("web: settings saved");
            request
                .into_response(200, Some("OK"), &[("Content-Type", "text/plain; charset=UTF-8")])?
                .write_all(b"Saved. Processing mode, gain, graphic EQ, volume range, crossover, subsonic filter, bass EQ, time zone and syslog are applied now; WiFi, network, name, USB PD and account need a reboot.")?;
        } else {
            warn!("web: settings not saved to NVS");
            request.into_status_response(500)?.write_all(b"NVS write error")?;
        }
        Ok(())
    })?;

    let (cfg_c, session_c) = (cfg.clone(), session.clone());
    server.fn_handler("/api/status", Method::Get, move |request| {
        if !is_auth(request.header("Cookie"), &session_c) {
            request.into_status_response(401)?.write_all(b"Unauthorized")?;
            return Ok::<(), anyhow::Error>(());
        }
        let json = status_json(&cfg_c.lock().unwrap());
        request
            .into_response(200, Some("OK"), &[("Content-Type", "application/json")])?
            .write_all(json.as_bytes())?;
        Ok(())
    })?;

    // Audio profiles: select (apply and make active), rename, delete.
    let (cfg_c, session_c) = (cfg.clone(), session.clone());
    server.fn_handler("/api/profile", Method::Post, move |mut request| {
        if !is_auth(request.header("Cookie"), &session_c) {
            request.into_status_response(401)?.write_all(b"Unauthorized")?;
            return Ok::<(), anyhow::Error>(());
        }
        let len = (request.content_len().unwrap_or(0) as usize).min(256);
        let mut buf = vec![0u8; len];
        request.read_exact(&mut buf).unwrap_or(());
        let form = parse_form(&String::from_utf8_lossy(&buf));
        let (status, msg) = match form.get("idx").and_then(|v| v.trim().parse::<usize>().ok()) {
            Some(i) if i < config::PROFILES => profile_action(&cfg_c, &form, i),
            _ => (400, "Invalid profile".to_string()),
        };
        request
            .into_response(status, None, &[("Content-Type", "text/plain; charset=UTF-8")])?
            .write_all(msg.as_bytes())?;
        Ok(())
    })?;

    // Slider values applied at once without writing NVS (Save stores them).
    let session_c = session.clone();
    server.fn_handler("/api/live", Method::Post, move |mut request| {
        if !is_auth(request.header("Cookie"), &session_c) {
            request.into_status_response(401)?.write_all(b"Unauthorized")?;
            return Ok::<(), anyhow::Error>(());
        }
        let len = (request.content_len().unwrap_or(0) as usize).min(512);
        let mut buf = vec![0u8; len];
        request.read_exact(&mut buf).unwrap_or(());
        let form = parse_form(&String::from_utf8_lossy(&buf));
        let num = |k: &str, max: i64| form.get(k).and_then(|v| v.trim().parse::<i64>().ok()).map(|v| v.clamp(0, max));
        if let Some(v) = num("gain_q8", 1024) {
            crate::set_gain_q8(v as i32);
        }
        if let Some(hp) = num("crossover_hz", 300) {
            // Without a low-pass value (linked) both use the high-pass one.
            let lp = num("crossover_lp_hz", 300).unwrap_or(hp);
            crate::set_crossover_hz(hp.max(50) as u32, lp.max(50) as u32);
        }
        if let (Some(hz), Some(db)) = (num("bass_eq_hz", 150), num("bass_eq_db", 12)) {
            crate::set_bass_eq(hz.max(30) as u32, db as u32);
        }
        if let Some(v) = num("subsonic_hz", 100) {
            crate::set_subsonic_hz(if v < 10 { 0 } else { v as u32 });
        }
        if let Some(v) = form.get("geq") {
            crate::set_geq(&crate::config::parse_geq(v));
        }
        if let Some(v) = form.get("direct_mode") {
            crate::set_mode(match v.as_str() {
                "true" => crate::MODE_DIRECT,
                "woofer" => crate::MODE_DIRECT_WOOFER,
                _ => crate::MODE_21,
            });
        }
        request.into_ok_response()?.write_all(b"OK")?;
        Ok(())
    })?;

    let session_c = session.clone();
    server.fn_handler("/api/bt", Method::Get, move |request| {
        if !is_auth(request.header("Cookie"), &session_c) {
            request.into_status_response(401)?.write_all(b"Unauthorized")?;
            return Ok::<(), anyhow::Error>(());
        }
        let json = bt_json();
        request
            .into_response(200, Some("OK"), &[("Content-Type", "application/json")])?
            .write_all(json.as_bytes())?;
        Ok(())
    })?;

    let session_c = session.clone();
    server.fn_handler("/api/bt/pair", Method::Post, move |request| {
        if !is_auth(request.header("Cookie"), &session_c) {
            request.into_status_response(401)?.write_all(b"Unauthorized")?;
            return Ok::<(), anyhow::Error>(());
        }
        crate::bt::start_pairing();
        request.into_ok_response()?.write_all(b"Pairing mode")?;
        Ok(())
    })?;

    let session_c = session.clone();
    server.fn_handler("/api/bt/remove", Method::Post, move |mut request| {
        if !is_auth(request.header("Cookie"), &session_c) {
            request.into_status_response(401)?.write_all(b"Unauthorized")?;
            return Ok::<(), anyhow::Error>(());
        }
        let len = (request.content_len().unwrap_or(0) as usize).min(128);
        let mut buf = vec![0u8; len];
        request.read_exact(&mut buf).unwrap_or(());
        let form = parse_form(&String::from_utf8_lossy(&buf));
        match form.get("addr").and_then(|a| crate::bt::parse(a)) {
            Some(bda) if crate::bt::remove(bda) => request.into_ok_response()?.write_all(b"Removed")?,
            Some(_) => request.into_status_response(500)?.write_all(b"Remove failed")?,
            None => request.into_status_response(400)?.write_all(b"Bad address")?,
        }
        Ok(())
    })?;

    let session_c = session.clone();
    server.fn_handler("/api/wps", Method::Post, move |request| {
        if !is_auth(request.header("Cookie"), &session_c) {
            request.into_status_response(401)?.write_all(b"Unauthorized")?;
            return Ok::<(), anyhow::Error>(());
        }
        crate::net::request_wps();
        request.into_ok_response()?.write_all(b"WPS started")?;
        Ok(())
    })?;

    let session_c = session.clone();
    server.fn_handler("/api/reboot", Method::Post, move |request| {
        if !is_auth(request.header("Cookie"), &session_c) {
            request.into_status_response(401)?.write_all(b"Unauthorized")?;
            return Ok::<(), anyhow::Error>(());
        }
        request.into_ok_response()?.write_all(b"Rebooting")?;
        restart_soon();
        Ok(())
    })?;

    let session_c = session.clone();
    server.fn_handler("/api/factory_reset", Method::Post, move |request| {
        if !is_auth(request.header("Cookie"), &session_c) {
            request.into_status_response(401)?.write_all(b"Unauthorized")?;
            return Ok::<(), anyhow::Error>(());
        }
        let ok = config::erase();
        request.into_ok_response()?.write_all(if ok { b"Erased" } else { b"Erase failed" })?;
        if ok {
            restart_soon();
        }
        Ok(())
    })?;

    Ok(server)
}
