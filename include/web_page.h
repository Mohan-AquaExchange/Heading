#pragma once

#include <Arduino.h>

static const char WEB_PAGE[] PROGMEM = R"HTML(<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Heading and COG</title>
<style>
:root{--bg:#f3f5f6;--card:#fff;--ink:#15212b;--dim:#586773;--line:#d5dce1;--h:#b3401f;--c:#0b6b8a;--bad:#a3171f}
@media(prefers-color-scheme:dark){:root{--bg:#10171c;--card:#19232a;--ink:#e8eef2;--dim:#9aabb7;--line:#2d3b45;--h:#ff8a5f;--c:#56c3e6;--bad:#e5484d}}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--ink);font:16px/1.4 system-ui,sans-serif}
main{max-width:960px;margin:auto;padding:16px;display:grid;gap:12px;grid-template-columns:repeat(auto-fit,minmax(280px,1fr))}
h1{font-size:18px;margin:0;grid-column:1/-1}
#down{grid-column:1/-1;background:var(--bad);color:#fff;padding:10px 14px;border-radius:8px;font-weight:600}
#down[hidden],#sim[hidden]{display:none}
#sim{grid-column:1/-1;border:2px dashed var(--h);padding:8px 14px;border-radius:8px;font-weight:600}
section{background:var(--card);border:1px solid var(--line);border-radius:10px;padding:14px}
.wide{grid-column:1/-1;display:grid;gap:16px;grid-template-columns:repeat(auto-fit,minmax(240px,1fr));align-items:center}
h2{font-size:14px;margin:0 0 8px;color:var(--dim);font-weight:600}
svg{width:100%;max-width:320px;display:block;margin:auto}
dl{margin:0;display:grid;gap:8px}
dl div{display:flex;justify-content:space-between;gap:12px;align-items:baseline}
dt{color:var(--dim)}
dd{margin:0;text-align:right;font-variant-numeric:tabular-nums;font-weight:600}
dd small{display:block;font-weight:400;color:var(--dim)}
.big dd{font-size:32px;line-height:1.1}.big dd small{font-size:13px;margin-top:2px}
.h{color:var(--h)}.c{color:var(--c)}
</style></head><body><main>
<h1>Heading and COG</h1>
<div id="down" role="status">Disconnected. Trying to reconnect.</div>
<div id="sim" hidden>Simulated GPS. COG, speed, position and time are not real.</div>
<section class="wide"><svg viewBox="-110 -110 220 220" role="img" aria-label="Compass with heading and COG needles">
<circle r="100" fill="none" stroke="var(--line)" stroke-width="2"/><g id="ticks" stroke="var(--dim)"></g>
<g fill="var(--ink)" font-size="15" font-weight="600" text-anchor="middle"><text y="-73">N</text><text x="78" y="5">E</text><text y="84">S</text><text x="-78" y="5">W</text></g>
<path id="nc" d="M0-64V30" stroke="var(--c)" stroke-width="4" stroke-dasharray="8 5" fill="none" visibility="hidden"/>
<path id="nh" d="M0-66L8 14 0 7-8 14Z" fill="var(--h)" visibility="hidden"/><circle r="4" fill="var(--ink)"/></svg>
<div><h2>Direction</h2><dl class="big"><div><dt class="h">Heading (solid)</dt><dd id="hdg"></dd></div>
<div><dt class="c">COG (dashed)</dt><dd id="cog"></dd></div><div><dt>Drift</dt><dd id="drift"></dd></div></dl></div></section>
<section><h2>Motion</h2><dl class="big"><div><dt>Speed</dt><dd id="sog"></dd></div></dl></section>
<section><h2>GPS</h2><dl><div><dt>Fix</dt><dd id="fix"></dd></div><div><dt>Satellites used</dt><dd id="sats"></dd></div>
<div><dt>Latitude</dt><dd id="lat"></dd></div><div><dt>Longitude</dt><dd id="lon"></dd></div><div><dt>UTC time</dt><dd id="utc"></dd></div></dl></section>
<section><h2>Calibration (0 to 3, 3 is high accuracy)</h2><dl><div><dt>Rotation Vector</dt><dd id="cal0"></dd></div><div><dt>Gyroscope</dt><dd id="cal1"></dd></div>
<div><dt>Accelerometer</dt><dd id="cal2"></dd></div><div><dt>Magnetometer</dt><dd id="cal3"></dd></div></dl></section>
<section><h2>Heading correction</h2><dl><div><dt>Offset in use</dt><dd id="hoff"></dd></div><div><dt>Source</dt><dd id="hoff_ok"></dd></div></dl></section>
<section><h2>System</h2><dl><div><dt>Time since start-up</dt><dd id="ms"></dd></div></dl></section>
</main><script>
const $=i=>document.getElementById(i);
let t='';for(let a=0;a<360;a+=15)t+=`<path d="M0-99V${a%45?-93:-88}" transform="rotate(${a})"/>`;$('ticks').innerHTML=t;
function put(id,v,why){const e=$(id);if(v===null||v===undefined){e.textContent='\u2014';const s=document.createElement('small');s.textContent=why;e.append(s)}else e.textContent=v}
function needle(id,v){const e=$(id);e.setAttribute('visibility',v===null?'hidden':'visible');if(v!==null)e.setAttribute('transform',`rotate(${v})`)}
const num=(v,d,u)=>v===null?null:v.toFixed(d)+u;
function show(r){
const off=!r;r=r||{hdg:null,cog:null,drift:null,sog:null,lat:null,lon:null,fix:null,sats:null,utc:null,cal:null,hoff:null,hoff_ok:null,ms:null};
const d='Disconnected',gps=off?d:r.sats===null?'GPS not responding':'No GPS fix',imu=off?d:'Heading sensor not responding';
put('hdg',num(r.hdg,1,'\u00b0'),off||!r.cal?imu:'Low sensor accuracy, calibrate it');
put('cog',num(r.cog,1,'\u00b0'),off||r.sats===null||!r.fix?gps:'Moving too slowly');
put('drift',num(r.drift,1,'\u00b0'),off?d:'Needs both heading and COG');
put('sog',num(r.sog,2,' m/s'),gps);
put('fix',r.sats===null?null:({0:'No fix',2:'2D fix',3:'3D fix'})[r.fix],gps);
put('sats',r.sats,gps);put('lat',num(r.lat,6,'\u00b0'),gps);put('lon',num(r.lon,6,'\u00b0'),gps);
put('utc',r.utc&&r.utc.replace('T',' ').replace('Z',''),off?d:r.sats===null?gps:'No GPS time yet');
for(let i=0;i<4;i++)put('cal'+i,r.cal?r.cal[i]:null,imu);
put('hoff',num(r.hoff,1,'\u00b0'),d);put('hoff_ok',off?null:r.hoff_ok?'Learned':'Not learned yet',d);
const s=Math.floor(r.ms/1000),p=n=>String(n).padStart(2,'0');
put('ms',off?null:Math.floor(s/3600)+' h '+p(Math.floor(s/60)%60)+' min '+p(s%60)+' s',d);
needle('nh',r.hdg);needle('nc',r.cog)}
let ws,last=0,opened=0,live=false;
function connect(){if(ws){ws.onmessage=null;try{ws.close()}catch(e){}}opened=Date.now();
ws=new WebSocket(`ws://${location.host}/ws`);
ws.onmessage=e=>{let r;try{r=JSON.parse(e.data)}catch(x){return}last=Date.now();live=true;$('down').hidden=true;$('sim').hidden=!r.sim;show(r)}}
setInterval(()=>{const n=Date.now();if(n-last<2000)return;if(live){live=false;$('down').hidden=false;show(null)}
if(n-opened>3000)connect()},250);
show(null);connect();
</script></body></html>)HTML";
