#!/usr/bin/env python3
"""Local dashboard using the running camera viewer and photo detector."""
import http.client
import json
import math
import os
from pathlib import Path
import threading
import time
import urllib.parse
import urllib.request
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from camera_settings import MAX_TILT_DEG, POINTING_VERSION

VIEWER_PORT = int(os.environ.get('VIEWER_PORT', '8090'))
DETECTOR_PORT = int(os.environ.get('DETECTOR_PORT', '8100'))
DASHBOARD_PORT = int(os.environ.get('DASHBOARD_PORT', '0'))

# SDR dashboard used for coarse pointing when the camera loses the drone.
SDR_URL = os.environ.get('SDR_URL', 'http://127.0.0.1:8111/api/state')
SDR_PAN_RATE = float(os.environ.get('SDR_PAN_RATE', '120'))
SDR_TILT_RATE = float(os.environ.get('SDR_TILT_RATE', '40'))
# This camera stand is mounted with the white housing at the bottom and the
# moving head above it. On that mount a positive PTZ x command turns left, so
# the live launcher passes -1. CAMERA_PAN_SIGN is accepted as an alias.
_SDR_PAN_SIGN_RAW = os.environ.get('SDR_PAN_SIGN',
                                   os.environ.get('CAMERA_PAN_SIGN', '-1'))
SDR_PAN_SIGN = 1.0 if float(_SDR_PAN_SIGN_RAW) >= 0 else -1.0
SDR_TILT_SIGN = 1.0 if float(os.environ.get('SDR_TILT_SIGN', '1')) >= 0 else -1.0
VISUAL_LOSS_SECONDS = 3.0
SDR_FIX_MAX_AGE = 2.0
SDR_PULSE_SECONDS = float(os.environ.get('SDR_PULSE_SECONDS', '0.25'))
SDR_PULSE_SPEED = float(os.environ.get('SDR_PULSE_SPEED', '0.35'))
SDR_SETTLE = float(os.environ.get('SDR_SETTLE', '0.35'))


def sdr_axis_signs():
    """Share the visual tracker's verified mount directions, not its pixel rates."""
    pan, tilt = SDR_PAN_SIGN, SDR_TILT_SIGN
    try:
        path = Path(__file__).resolve().parent / 'detector/work/ptz_calibration.json'
        calibration = json.loads(path.read_text())
        if calibration.get('source') == 'bidirectional-image-shift':
            if 'SDR_PAN_SIGN' not in os.environ and 'CAMERA_PAN_SIGN' not in os.environ:
                rate = float(calibration['rate_u'])
                if 0.02 <= abs(rate) <= 3:
                    pan = math.copysign(1.0, rate)
            if 'SDR_TILT_SIGN' not in os.environ:
                rate = float(calibration['rate_v'])
                if 0.02 <= abs(rate) <= 3:
                    tilt = math.copysign(1.0, rate)
    except (OSError, ValueError, KeyError, TypeError):
        pass
    return pan, tilt


def fetch_motion_pose():
    try:
        body, _, _ = fetch(DETECTOR_PORT, '/track/status', timeout=0.5)
        data = json.loads(body)
        if (data.get('X-Visual-Busy') != '0'
                or data.get('X-Track-State') in ('homing', 'calibrating')):
            return None
        epoch = data.get('X-Motion-Epoch')
        pan = float(data['X-Motion-Pan-Seconds'])
        tilt = float(data['X-Motion-Tilt-Seconds'])
        if epoch and math.isfinite(pan) and math.isfinite(tilt):
            return epoch, pan, tilt
    except (OSError, ValueError, KeyError, TypeError, RuntimeError):
        pass
    return None

# Auto Zoom. The camera's ONVIF GetStatus zoom value is invalid on this model
# (it reports 3273512.5 while the OSD shows X1.0), so the saved original is the
# known fully-zoomed-out view. Zoom is moved with short continuous-move pulses.
AUTO_ZOOM_STEP_SECONDS = float(os.environ.get('AUTO_ZOOM_STEP_SECONDS', '0.30'))
AUTO_ZOOM_SPEED = float(os.environ.get('AUTO_ZOOM_SPEED', '0.25'))
AUTO_ZOOM_SETTLE = float(os.environ.get('AUTO_ZOOM_SETTLE', '0.55'))
AUTO_ZOOM_MAX_STEPS = max(1, int(os.environ.get('AUTO_ZOOM_MAX_STEPS', '5')))
AUTO_ZOOM_COOLDOWN = float(os.environ.get('AUTO_ZOOM_COOLDOWN', '0.15'))
AUTO_ZOOM_RESTORE_STEP_SECONDS = float(
    os.environ.get('AUTO_ZOOM_RESTORE_STEP_SECONDS', '0.35'))
AUTO_ZOOM_RESTORE_SPEED = float(
    os.environ.get('AUTO_ZOOM_RESTORE_SPEED', '0.35'))
AUTO_ZOOM_RESTORE_SETTLE = float(
    os.environ.get('AUTO_ZOOM_RESTORE_SETTLE', '0.35'))

# Only pan is held near the zenith, where GPS bearing becomes unstable.
ZENITH_ENTER_DEG = 85.0
ZENITH_EXIT_DEG = 80.0

PAGE = """<!doctype html><html lang="en"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Drone Studio · Wired camera</title><style>
*{box-sizing:border-box}body{background:#101216;color:#f4f5ef;font:16px/1.5 system-ui;margin:0}
main{max-width:960px;margin:5vh auto;padding:0 20px}h1{margin:4px 0 16px;font-size:clamp(32px,6vw,58px)}
section{background:#20242b;border-radius:16px;overflow:hidden}.view{background:#090b0e;display:grid;place-items:center;aspect-ratio:16/9}
#live,#overlay{width:100%;height:100%;min-width:0;min-height:0;object-fit:contain;transform:rotate(180deg)}.controls{display:flex;align-items:center;gap:14px;padding:16px;flex-wrap:wrap}
button{background:#bcf697;border:0;border-radius:8px;padding:12px 16px;font:600 16px system-ui;cursor:pointer}
button.alt{background:#2b3240;color:#e9edf5;border:1px solid #47505f}
button:disabled{opacity:.55;cursor:default}
label.toggle{display:flex;align-items:center;gap:8px;font-size:14px;color:#d5dbe4;user-select:none}
#zoom-status{font:12px/1.4 ui-monospace,Menlo,monospace;color:#9aa6b5}
.view{position:relative}.view img,.view canvas{grid-area:1/1}#overlay{pointer-events:none;z-index:1}
#banner{padding:.28em .48em;background:#332407;color:#ffce63;border-bottom:2px solid #b7862e;font:750 clamp(28px,6vw,64px)/1.1 system-ui,sans-serif;text-align:center}#banner:not([hidden]){display:block}
#banner[data-state="waiting"]{background:#14283b;color:#9ed6ff;border-color:#4d91bd}
#banner[data-state="found"]{background:#123225;color:#85f5af;border-color:#429b68}
#banner[data-state="lost"]{background:#332407;color:#ffce63;border-color:#b7862e}
#detail{padding:0 16px 14px;color:#9aa6b5;font:13px/1.4 ui-monospace,Menlo,monospace;min-height:18px}
.view{grid-template-columns:minmax(0,1fr);grid-template-rows:minmax(0,1fr)}
#preview-message{position:absolute;z-index:2;background:#161b22;color:white;padding:4px 10px;border-radius:4px}
#expand-view{position:absolute;bottom:12px;right:12px;z-index:2;background:#181e24;color:white;border:1px solid #8c98a3;font-size:14px;padding:6px 12px}
.view:fullscreen{width:100vw;height:100vh;background:#090b0e}
.view.expanded{position:fixed;inset:0;z-index:10;width:100%;height:100%;aspect-ratio:auto}
small{color:#b4bec7}</style><main><small>Drone Studio</small><h1>Wired camera</h1><section>
<strong id="banner" aria-hidden="true" hidden></strong>
<div class="view"><img id="live"  alt="Live wired camera preview"><canvas id="overlay" width="640" height="360" aria-hidden="true" hidden></canvas><span id="preview-message" role="status">Connecting to camera…</span><button id="expand-view" type="button" aria-pressed="false">Full screen</button></div>
<div class="controls"><button id="run">Start detection</button><button hidden id="north">North aligned · start tracking</button><button hidden id="lower">Tilt farther down</button><label class="toggle" title="Follow the visible drone. After 3 seconds out of view, use a fresh SDR coordinate."><input id="auto" type="checkbox" checked> Auto-track camera</label><label class="toggle" title="Zoom in one step when the camera is pointed at the SDR bearing but cannot see the drone"><input id="auto-zoom" type="checkbox" disabled> Auto Zoom</label><span id="zoom-status">Auto Zoom off</span><button id="cal" class="alt">Calibrate camera</button><span id="status" role="status">Ready</span></div>
<div id="health" style="padding:0 16px 8px;color:#d5dbe4" hidden></div><div id="detail"></div></section></main>
<script>
const run=document.querySelector('#run'), statusText=document.querySelector('#status');
const live=document.querySelector('#live'), overlay=document.querySelector('#overlay');
const previewMessage=document.querySelector('#preview-message');
async function refreshPreview(){
 let delay=100;
 if(!document.hidden){
  try{
   const response=await fetch('/preview.jpg',{cache:'no-store',signal:AbortSignal.timeout(4000)});
   if(!response.ok){
    const reason=response.headers.get('content-type')?.startsWith('text/plain') ? (await response.text()).trim() : '';
    throw Error(reason || 'Camera preview unavailable');
   }
   const url=URL.createObjectURL(await response.blob());
   const next=new Image();
   next.src=url;
   try{await next.decode()}catch(error){URL.revokeObjectURL(url);throw error}
   const previous=live.src;
   live.src=url;
   if(previous.startsWith('blob:')) URL.revokeObjectURL(previous);
   previewMessage.hidden=true;
  }catch(error){
   const frameState=live.currentSrc ? 'Last image frozen. ' : '';
   previewMessage.textContent=frameState+(error.message || 'Camera preview unavailable')+' · retrying';
   previewMessage.hidden=false;
   delay=1000;
  }
 }else delay=500;
 setTimeout(refreshPreview,delay);
}
refreshPreview();
const view=live.parentElement, expandButton=document.querySelector('#expand-view');
function updateExpandButton(){
 const expanded=document.fullscreenElement===view || view.classList.contains('expanded');
 expandButton.textContent=expanded?'Exit full screen':'Full screen';
 expandButton.setAttribute('aria-pressed',String(expanded));
}
function expandFallback(enabled){
 view.classList.toggle('expanded',enabled);
 if(parent!==window) parent.postMessage({type:'camera-expand',enabled},'*');
 updateExpandButton();
}
expandButton.addEventListener('click',async()=>{
 if(document.fullscreenElement===view){await document.exitFullscreen();return}
 if(view.classList.contains('expanded')){expandFallback(false);return}
 try{await view.requestFullscreen()}catch{expandFallback(true)}
});
document.addEventListener('fullscreenchange',updateExpandButton);
document.addEventListener('keydown',event=>{
 if(event.key==='Escape' && view.classList.contains('expanded')) expandFallback(false);
});
const octx=overlay.getContext('2d');
const banner=document.querySelector('#banner'), detail=document.querySelector('#detail');
const auto=document.querySelector('#auto'), cal=document.querySelector('#cal');
const autoZoom=document.querySelector('#auto-zoom'), zoomStatus=document.querySelector('#zoom-status');
const session=Array.from(crypto.getRandomValues(new Uint8Array(16)), byte => byte.toString(16).padStart(2, '0')).join('');
let radioTime=null,radioStatus='checking';
async function readRadio(signal){
 while(!signal.aborted){
  try{
   const r=await fetch('/position-age',{signal});
   const data=await r.json();
   radioTime=data.position_time;radioStatus=data.status;
  }catch(e){if(signal.aborted)return;radioTime=null;radioStatus='unavailable'}
  await new Promise(resolve=>setTimeout(resolve,1000));
 }
}
let sampleId=null,owner=false;
let active=false, request, seenDrone=false, latest=null;
let lastBox=null, prevBox=null, lastBoxT=0, prevBoxT=0;
function clearBox(){octx.clearRect(0,0,overlay.width,overlay.height);overlay.hidden=true}
function drawBoxAt(box){
 if(!box||box.length!==4||box.some(n=>!Number.isFinite(n))){clearBox();return}
 const [x1,y1,x2,y2]=box;
 octx.clearRect(0,0,overlay.width,overlay.height);
 octx.strokeStyle='#ff3b30';octx.lineWidth=4;
 octx.strokeRect(x1*overlay.width,y1*overlay.height,
                 (x2-x1)*overlay.width,(y2-y1)*overlay.height);
 overlay.hidden=false;
}
function updateBox(box){
 const now=performance.now()/1000-Number(latest.frame_age);
 if(!box||box.length!==4||box.some(n=>!Number.isFinite(n))){
  lastBox=null;prevBox=null;clearBox();return;
 }
 if(lastBox){prevBox=lastBox;prevBoxT=lastBoxT}
 lastBox=box.slice();lastBoxT=now;
}
function predictedBox(){
 if(!lastBox)return null;
 const now=performance.now()/1000;
 if(now-lastBoxT>0.8){return null}
 const box=lastBox.slice();
 if(prevBox){
  const dt=lastBoxT-prevBoxT;
  if(dt>0.04){
   const vx=(((lastBox[0]+lastBox[2])-(prevBox[0]+prevBox[2]))/2)/dt;
   const vy=(((lastBox[1]+lastBox[3])-(prevBox[1]+prevBox[3]))/2)/dt;
   const ahead=Math.min(0.50,Math.max(0,now-lastBoxT));
   let dx=vx*ahead,dy=vy*ahead;
   dx=Math.max(-0.20,Math.min(0.20,dx));
   dy=Math.max(-0.20,Math.min(0.20,dy));
   // If motion would put the box outside the image, keep the measured
   // position on that axis until another detection confirms the movement.
   if(box[0]+dx>=0 && box[2]+dx<=1){box[0]+=dx;box[2]+=dx}
   if(box[1]+dy>=0 && box[3]+dy<=1){box[1]+=dy;box[3]+=dy}
  }
 }
 return box;
}
function animate(){
 if(!active)return;
 const box=predictedBox();
 if(box)drawBoxAt(box);else {clearBox();if(lastBox){banner.dataset.state="waiting";banner.textContent="Waiting for a fresh frame"}}
 requestAnimationFrame(animate);
}
const health=document.querySelector('#health');
function applyLatest(data){
 if(data.state==='manual'){
  clearBox();lastBox=null;prevBox=null;latest=data;detail.textContent='';
  banner.hidden=false;banner.dataset.state='waiting';health.hidden=true;
  banner.textContent=statusText.textContent=data.message;return;
 }
 const h=data.health||{};
 const age=x=>x==null?'waiting':x.toFixed(1)+' s ago';
 health.hidden=false;
 health.textContent='Camera image: '+age(h.camera_age)+' · Visual detection: '+(h.visual||'waiting')+
   (h.ms==null?'':' ('+Math.round(h.ms)+' ms)')+
   ' · Estimated tilt: '+(data.sdr_pose?.tilt_est_deg==null?'unknown':data.sdr_pose.tilt_est_deg.toFixed(1)+'°')+
   (h.last_drop?' · Last skipped frame: '+h.last_drop:'')+
   (h.observation?' · Last skipped image result: '+h.observation:'')+
   ' · Latest SDR coordinate: '+(radioTime==null?radioStatus:age(Math.max(0,Date.now()/1000-radioTime)));
 if(data.frame_id!=null && sampleId===data.frame_id && latest.state===data.state && latest.message===data.message && latest.zoom_status===data.zoom_status && latest.auto_zoom===data.auto_zoom)return;
 sampleId=data.frame_id;latest=data;
 const detected=!!data.detected;
 const state=data.state||'';
 const msg=data.message||'';
 if(detected){
  seenDrone=true;
  updateBox(data.box);
  banner.dataset.state='found';
  banner.textContent='Drone on';
  statusText.textContent=msg||'Drone detected';
 }else{
  updateBox(null);
  if(state==='starting'){banner.dataset.state='waiting';banner.textContent='Waiting for first visual result'}else if(state==='stale'){
   banner.dataset.state='waiting';banner.textContent='Waiting for a fresh frame';
  }else if(state==='lost'||state==='coasting'){
   banner.dataset.state='lost';
   banner.textContent=msg||(seenDrone?'Drone out of view':'No drone detected');
  }else if(state==='radio-pointing'||state==='radio-only'){
   banner.dataset.state='waiting';
   banner.textContent=msg||'Radio detected - turning toward drone';
  }else{
   banner.dataset.state=seenDrone?'lost':'waiting';
   banner.textContent=seenDrone?'Drone out of view':'No drone detected';
  }
  statusText.textContent=banner.textContent;
 }
 banner.hidden=false;
 const pu=data.predicted_u, pv=data.predicted_v;
 const showPrediction=(detected||state==='coasting') && Number.isFinite(pu) && Number.isFinite(pv);
 const p=showPrediction?` · predicted ${Math.round(pu*100)}%,${Math.round(pv*100)}%`:'';
 const ms=data.detect_ms!=null?` · detect ${Math.round(Number(data.detect_ms))}ms`:'';
 const lat=data.latency!=null?` · latency ${Number(data.latency).toFixed(2)}s`:'';
 if(!autoZoom.disabled&&document.activeElement!==autoZoom)autoZoom.checked=!!data.auto_zoom;
 const zs=data.zoom_status||(data.auto_zoom?'Auto Zoom on':'Auto Zoom off');
 zoomStatus.textContent=zs;
 const z=zs?` · ${zs}`:'';
 detail.textContent=`track: ${state||'starting'}${p}${ms}${lat}${z} · PTZ ${data.calibrated==='yes'?'calibrated':'not calibrated'}`;
}
async function stopAll(){
 try{
  const response=await fetch('/stop',{method:'POST',headers:{'X-Session':session}});
  if(!response.ok)throw Error(await response.text());
 }catch(e){statusText.textContent='Stop unconfirmed: '+e.message}
}
run.onclick=async()=>{
 if(cal.disabled){await stopAll();return}
 if(active){run.disabled=true;active=false;request.abort();return}
 clearBox();statusText.textContent='Checking wired camera…';
 sampleId=null;owner=false;seenDrone=false;latest=null;lastBox=null;prevBox=null;
 active=true;run.textContent='Stop detection';request=new AbortController();
 try{
  banner.hidden=false;banner.dataset.state='waiting';
  banner.textContent='Moving camera to home…';
  statusText.textContent='Moving camera to home…';
  const headers={'X-Session':session};
  const prepare=await fetch('/align',{method:'POST',headers,signal:request.signal});
  const prepared=await prepare.json();
  if(!prepare.ok)throw Error(prepared.error||'Alignment failed');
  if(prepared.owner){
   const north=document.querySelector('#north'), lower=document.querySelector('#lower');
   banner.hidden=true;
   statusText.textContent='Turn the whole base until the camera faces true north.';
   north.hidden=lower.hidden=false;
   try{
    await new Promise((resolve,reject)=>{
     const cancel=()=>reject(new DOMException('Stopped','AbortError'));
     request.signal.addEventListener('abort',cancel,{once:true});
     north.onclick=()=>{request.signal.removeEventListener('abort',cancel);resolve()};
     lower.onclick=async()=>{
      north.disabled=lower.disabled=true;
      try{
       const r=await fetch('/lower',{method:'POST',headers,signal:request.signal});
       if(!r.ok)throw Error((await r.json()).error||'Tilt failed');
      }catch(e){reject(e)}
      finally{north.disabled=lower.disabled=false}
     };
     if(request.signal.aborted)cancel();
    });
   }finally{north.hidden=lower.hidden=true;north.onclick=lower.onclick=null}
   statusText.textContent='Returning to tracking height…';
  }
  const startResponse=await fetch('/start',{method:'POST',signal:request.signal,
    headers:{'X-Session':session,'X-Auto-Track':auto.checked?'1':'0'}});
  const started=await startResponse.json();
  if(!startResponse.ok)throw Error(started.error||'Could not start detection');
  owner=started.owner;
  auto.disabled=!owner;autoZoom.disabled=!owner;
  banner.hidden=true;
  readRadio(request.signal);
  requestAnimationFrame(animate);
  while(active){
   const sent=performance.now();
   const response=await fetch('/latest',{method:'POST',signal:request.signal,
     headers:{'X-Auto-Track':auto.checked?'1':'0'}});
   if(!response.ok)throw Error(await response.text());
   const data=await response.json();
   if(!data.ok)throw Error(data.error||'Detection unavailable');
   if(!active)break;
   if(data.frame_age!=null)data.frame_age+=(performance.now()-sent)/1000;
   if(data.detected && data.frame_age>0.8){data.detected=false;data.state="stale"}
   applyLatest(data);
   await new Promise(resolve=>setTimeout(resolve,50));
  }
  statusText.textContent='Stopped';
 }catch(e){statusText.textContent=e.name==='AbortError'?'Stopped':e.message;
  if(e.name!=='AbortError'){banner.hidden=false;banner.dataset.state='lost';banner.textContent='Camera control unavailable';}}
 finally{const failed=!banner.hidden&&banner.textContent==='Camera control unavailable';
  request.abort();health.hidden=true;await stopAll();auto.disabled=false;autoZoom.disabled=true;autoZoom.checked=false;zoomStatus.textContent='Auto Zoom off';
  if(!failed)banner.hidden=true;
  clearBox();active=false;run.disabled=false;run.textContent='Start detection';detail.textContent=''}
};
cal.onclick=async()=>{
 if(active){statusText.textContent='Stop detection first.';return}
 cal.disabled=true;run.textContent='Stop calibration';statusText.textContent='Calibrating camera…';
 try{
  const response=await fetch('/calibrate',{method:'POST',headers:{'X-Session':session}});
  const result=await response.json();
  if(!response.ok||!result.ok)throw Error(result.error||'Calibration failed');
  statusText.textContent=`Camera calibrated · pan ${Number(result.rate_u).toFixed(2)} · tilt ${Number(result.rate_v).toFixed(2)}`;
 }catch(e){statusText.textContent=e.message}
 finally{cal.disabled=false;run.textContent='Start detection'}
};
auto.onchange=()=>{if(active&&owner)fetch('/auto',{method:'POST',headers:{'X-Session':session,'X-Auto-Track':auto.checked?'1':'0'}})};
autoZoom.onchange=async()=>{
 const enabled=autoZoom.checked;
 autoZoom.disabled=true;
 try{
  const response=await fetch('/auto-zoom',{method:'POST',headers:{'Content-Type':'application/json','X-Session':session},body:JSON.stringify({enabled})});
  const result=await response.json();
  if(!response.ok||!result.ok)throw Error(result.error||'Auto Zoom failed');
  zoomStatus.textContent=result.message||(enabled?'Auto Zoom on':'Auto Zoom off');
  statusText.textContent=zoomStatus.textContent;
 }catch(e){autoZoom.checked=!enabled;statusText.textContent='Auto Zoom error: '+e.message}
 finally{autoZoom.disabled=!active||!owner}
};
async function syncControls(){
 try{
  const response=await fetch('/control-mode',{cache:'no-store'});
  const manual=(await response.json()).manual;
  const controls=document.querySelector('.controls');
  controls.inert=manual;
  if(!active && manual)statusText.textContent='Manual control active. Press Done on the controller.';
  if(!active && !manual && controls.dataset.manual==='true')statusText.textContent='Ready';
  controls.dataset.manual=String(manual);
 }finally{setTimeout(syncControls,500)}
}
syncControls();
window.addEventListener('pagehide',()=>{if(active||cal.disabled)fetch('/stop',{method:'POST',keepalive:true,headers:{'X-Session':session}})});
</script></html>"""

PAGE = PAGE.replace('http://127.0.0.1:8090', f'http://127.0.0.1:{VIEWER_PORT}')

# Compact version used when embedded in the SDR page.
EMBED_PAGE = PAGE.replace(
    '<main><small>Drone Studio</small><h1>Wired camera</h1><section>',
    '<main><section>')
EMBED_PAGE = EMBED_PAGE.replace(
    '</style>',
    'main{margin:0;padding:0;max-width:none}'
    'section{border-radius:0;display:flex;flex-direction:column}'
    '.controls{order:-1;padding:10px;flex-wrap:wrap}'
    '.view{aspect-ratio:16/9;flex:0 0 auto}'
    '.controls>*{max-width:100%}#status,#detail,#health{overflow-wrap:anywhere}'
    '#banner{font-size:clamp(22px,5vw,44px)}'
    '</style>'
)

EMBED_PAGE = EMBED_PAGE.replace('</main>', """</main><script>
const cameraContent = document.querySelector('main');
function reportCameraHeight(){
  const height = Math.ceil(cameraContent.getBoundingClientRect().height);
  if(height > 0 && !document.fullscreenElement && !document.querySelector('.view.expanded'))
    parent.postMessage({type:'camera-content-height',height}, '*');
}
new ResizeObserver(reportCameraHeight).observe(cameraContent);
window.addEventListener('load',reportCameraHeight);
</script>""")

TRACK_HEADERS = ("X-Visual-Observation", "X-Drop-Reason", "X-Center-Hold", "X-Visual-Busy", "X-Frame-Time", "X-Frame-Id", "X-Frame-Dropped", "X-Track-State", "X-Track-Message", "X-Track-Phase",
                 "X-Track-Calibrated", "X-Track-Box",
                 "X-Predicted-U", "X-Predicted-V", "X-Predicted-Age",
                 "X-Camera-U", "X-Camera-V",
                 "X-Detect-Score", "X-Detect-Ms")


def fetch(port, path, frame=None, headers=None, timeout=30):
    conn = http.client.HTTPConnection('127.0.0.1', port, timeout=timeout)
    label = 'Camera viewer' if frame is None else 'Drone detector'
    try:
        conn.request('GET' if frame is None else 'POST', path,
                     body=frame, headers=headers or {})
        response = conn.getresponse()
        data = response.read()
        if response.status != 200:
            if port == VIEWER_PORT and response.status == 502:
                reason = response.reason
                if path == '/snap' and response.getheader('Content-Type', '').startswith('text/plain'):
                    reason = data.decode('utf-8', 'replace').strip() or reason
                raise ValueError(str(reason))
            detail = data.decode('utf-8', 'replace').strip()
            raise ValueError(detail[:400] or
                             f'{label} returned HTTP {response.status}.')
        meta = {}
        for key in TRACK_HEADERS:
            value = response.getheader(key)
            if value is not None:
                meta[key] = value
        return data, response.getheader('X-Detected'), meta
    except (OSError, http.client.HTTPException) as error:
        raise ValueError(f'{label} is unavailable on port {port}.') from error
    finally:
        conn.close()


def _number(meta, key):
    try:
        return float(meta.get(key))
    except (TypeError, ValueError):
        return None


def visual_box(detected, meta):
    """A visual sighting needs a drawable rectangle on this frame."""
    if detected != 'yes' or meta.get('X-Frame-Dropped'):
        return None
    try:
        coords = [float(v) for v in meta.get('X-Track-Box', '').split(',')]
    except ValueError:
        return None
    if len(coords) != 4 or not all(math.isfinite(v) for v in coords):
        return None
    x1, y1, x2, y2 = [max(0.0, min(1.0, v)) for v in coords]
    return [x1, y1, x2, y2] if x1 < x2 and y1 < y2 else None


def _wrap180(angle):
    return (float(angle) + 180.0) % 360.0 - 180.0


def sdr_pan_command(pan_error, pan_sign, deadband=2.0):
    """Return (PTZ x command, physical turn direction).

    ``turn`` is +1 for a right turn when looking along the lens and -1 for a
    left turn. ``pan_sign`` maps that physical direction onto the motor axis;
    heading estimation must use ``turn``, never the motor command, so a mount
    that needs a negative command to turn right still increases its heading.
    """
    if pan_error > deadband:
        turn = 1.0
    elif pan_error < -deadband:
        turn = -1.0
    else:
        turn = 0.0
    return turn * pan_sign, turn


def viewer_ptz(query, timeout=2.0):
    """Send a PTZ command to viewer.py; 200/204 both count as success."""
    conn = http.client.HTTPConnection('127.0.0.1', VIEWER_PORT, timeout=timeout)
    try:
        conn.request('GET', '/ptz?' + urllib.parse.urlencode(query))
        response = conn.getresponse()
        response.read()
        return response.status in (200, 204)
    except (OSError, http.client.HTTPException):
        return False
    finally:
        conn.close()


def fetch_sdr(timeout=1.5):
    try:
        with urllib.request.urlopen(SDR_URL, timeout=timeout) as response:
            return json.loads(response.read().decode('utf-8'))
    except Exception:
        return None


def sdr_target(state):
    """Return (target, camera) from the SDR dashboard state."""
    if not state:
        return None, {}
    camera = state.get('camera') or {}
    if camera.get('ready') is False:
        return None, camera
    fixed = [d for d in state.get('drones', [])
             if d.get('gps_fix') and d.get('relative')]
    if not fixed:
        return None, camera
    active = [d for d in fixed if d.get('active')]
    # Never use a different drone's bearing to re-anchor a visual target.
    if len(active) != 1:
        return None, camera
    drone = active[0]
    rel = drone.get('relative') or {}
    if rel.get('azimuth_deg') is None:
        return None, camera
    try:
        if not math.isfinite(float(rel['azimuth_deg'])):
            return None, camera
        if rel.get('elevation_deg') is not None and not math.isfinite(float(rel['elevation_deg'])):
            return None, camera
    except (TypeError, ValueError):
        return None, camera
    return {
        'serial': drone.get('serial'),
        'position_time': drone.get('position_time'),
        'range_m': rel.get('range_m'),
        'azimuth_deg': float(rel['azimuth_deg']),
        'elevation_deg': (None if rel.get('elevation_deg') is None
                          else float(rel['elevation_deg'])),
    }, camera


def sdr_radio_present(state):
    if not state:
        return False
    age = state.get('receiver', {}).get('last_msg_age_s')
    return bool(state.get('present') or (age is not None and age <= 5.0))


def fresh_sdr_fix(target):
    stamp = target.get('position_time')
    return isinstance(stamp, (float, int)) and 0 <= time.time() - stamp <= SDR_FIX_MAX_AGE


class DetectionWorker:
    """One shared detection loop; browser tabs only read the latest result."""

    def __init__(self):
        self.lock = threading.Lock()
        self.thread = None
        self.stop_event = threading.Event()
        self.auto = True
        self.latest = {"ok": False, "detected": False,
                       "error": "Detection not started"}
        self.heading_est = None
        self.tilt_est = 0.0
        self.last_cam = None
        self.visual_pose = None
        self.radio_status = None
        self.sdr_pulse_elapsed = None
        self.overhead = False
        self.motion_gate = threading.Lock()
        self.motion_cutoff = 0.0
        self.last_visual_time = float("-inf")
        self.tracking_started = float("-inf")
        self.motion_ready = threading.Event()
        self.annotated = None
        self.want_annotated = False
        self.motion_thread = None
        self.health = {}
        self.measurement = None
        self.auto_zoom = False
        self.zoom_steps = 0
        self.zoom_restore_steps = 0
        self.zoom_next_at = 0.0
        self.zoom_status = "Auto Zoom off"
        self.zoom_cancel = threading.Event()
        self.zoom_lock = threading.Lock()
        self._last_zoom_target = None
        self._last_zoom_pointed = False

    def set_auto(self, auto):
        with self.lock:
            self.auto = bool(auto)
            if not self.auto:
                self.radio_status = None

    def start(self, auto=True, annotated=False, north_aligned=False, home_camera=None):
        with self.lock:
            self.auto = bool(auto)
            if self.thread is not None and self.thread.is_alive() and not self.stop_event.is_set():
                return
            self.stop_event = threading.Event()
            self.north_aligned = north_aligned
            self.heading_est = self.tilt_est = self.last_cam = None
            if home_camera is not None:
                heading = home_camera.get('heading')
                tilt = home_camera.get('tilt')
                self.heading_est = 0.0 if north_aligned else heading
                self.tilt_est = tilt
                self.last_cam = (heading, tilt)
            self.visual_pose = None
            self.radio_status = None
            self.overhead = False
            self.last_visual_time = float("-inf")
            self.tracking_started = time.monotonic()
            self.health = {"visual": "waiting for camera"}
            self.measurement = None
            self.annotated = None
            self.want_annotated = annotated
            self.motion_ready.clear()
            self.motion_thread = threading.Thread(target=self._motion_loop, args=(self.stop_event,), daemon=True)
            self.motion_thread.start()
            self.zoom_steps = 0
            self.zoom_restore_steps = 0
            self.zoom_next_at = 0.0
            self.zoom_cancel.clear()
            self.zoom_status = ("Auto Zoom ON - original wide view (fallback)"
                                if self.auto_zoom else "Auto Zoom off")
            self.latest = {"ok": True, "detected": False, "box": None,
                           "state": "starting",
                           "message": "Starting detection",
                           "latency": None, "detect_ms": None}
            self.thread = threading.Thread(target=self._run, args=(self.stop_event,),
                                           name='dashboard-detection',
                                           daemon=True)
            self.thread.start()

    def stop(self, restore_zoom=True):
        with self.lock:
            restore_steps = max(self.zoom_steps + 1,
                                self.zoom_restore_steps, 1)
            was_zoomed = self.auto_zoom or self.zoom_restore_steps > 0
            thread = self.thread
            self.stop_event.set()
            self.zoom_cancel.set()
            self.auto_zoom = False
            self.zoom_steps = 0
            self.zoom_restore_steps = 0
            self.zoom_status = "Auto Zoom off"
            self.latest = {"ok": False, "detected": False,
                           "error": "Detection stopped"}
        if thread is not None and thread.is_alive():
            thread.join()
        self.motion_ready.set()
        if self.motion_thread is not None:
            self.motion_thread.join()
        if was_zoomed and restore_zoom:
            self._restore_zoom_blocking(restore_steps)

    def set_auto_zoom(self, enabled):
        enabled = bool(enabled)
        restore_now = 0
        with self.lock:
            if enabled:
                self.zoom_cancel.clear()
                self.auto_zoom = True
                self.zoom_steps = 0
                self.zoom_restore_steps = 0
                self.zoom_next_at = 0.0
                # The camera's ONVIF zoom readback is invalid on this model.
                # The known fully-zoomed-out view is the saved original.
                self.zoom_status = "Auto Zoom ON - original wide view (fallback)"
                message = "Auto Zoom ON - original wide view saved (fallback)"
            else:
                steps = max(self.zoom_steps, 1) + 1
                self.zoom_cancel.set()
                self.auto_zoom = False
                self.zoom_next_at = 0.0
                if self.thread is not None and self.thread.is_alive():
                    self.zoom_restore_steps = steps
                    self.zoom_status = "Auto Zoom OFF - restoring wide view"
                    message = "Auto Zoom OFF - restoring wide view"
                else:
                    self.zoom_restore_steps = 0
                    restore_now = steps
                    self.zoom_status = "Auto Zoom off"
                    message = "Auto Zoom off"
            result = {"ok": True, "enabled": self.auto_zoom,
                      "zoom_status": self.zoom_status, "message": message}
        if restore_now:
            self._restore_zoom_blocking(restore_now)
        return result

    def snapshot(self):
        with self.lock:
            if manual_mode:
                return {"ok": True, "state": "manual", "detected": False, "message": "Detection paused for manual control"}
            result = dict(self.latest)
            health = dict(self.health)
            camera_time = health.pop("camera_time", None)
            health["camera_age"] = time.time() - camera_time if camera_time is not None else None
            result["health"] = health
            result["pointing_version"] = POINTING_VERSION
            result["sdr_pose"] = {"heading_est_deg": self.heading_est,
                                  "tilt_est_deg": self.tilt_est,
                                  "last_pulse_s": self.sdr_pulse_elapsed,
                                  "feedback": "estimated from motor time; not measured angles"}
            result["auto_zoom"] = self.auto_zoom
            result["zoom_status"] = self.zoom_status
            result["zoom_steps"] = self.zoom_steps
            result["zoom_restore_steps"] = self.zoom_restore_steps
            result["zoom_max_steps"] = AUTO_ZOOM_MAX_STEPS
            if "frame_time" in result:
                result["frame_age"] = time.time() - result["frame_time"]
                if result["frame_age"] > 0.8:
                    result.update(detected=False, box=None, state="stale", message="Waiting for a fresh frame")
            if (self.auto and self.radio_status and self._radio_due()
                    and not self.stop_event.is_set() and result.get("ok", True)):
                result.update(self.radio_status, detected=False, box=None)
            return result

    def _set_error(self, message, stop):
        with self.lock:
            if stop.is_set():
                return
            self.latest = {"ok": False, "detected": False,
                           "error": str(message),
                           "updated": time.monotonic()}

    def _publish_sdr(self, state, message, target=None):
        with self.lock:
            if self.stop_event.is_set():
                return
            if not self.auto or not self._radio_due():
                return
            self.radio_status = {"state": state, "message": message, "sdr_target": target}

    def _sdr_pulse(self, x, y):
        self.sdr_pulse_elapsed = None
        if self.stop_event.is_set() or (not x and not y):
            return False
        with self.lock:
            if not self._radio_due() or not self.auto:
                return False
        start_sent = time.monotonic()
        if not viewer_ptz({'c': 'start', 'x': '%.3f' % x, 'y': '%.3f' % y,
                           'z': '0', 's': '%.3f' % SDR_PULSE_SPEED}):
            viewer_ptz({'c': 'stop'})
            self.heading_est = self.tilt_est = None
            return False
        acknowledged = time.monotonic()
        started = (start_sent + acknowledged) / 2
        end = acknowledged + SDR_PULSE_SECONDS
        try:
            # The normal 0.25 s pulse fits within the viewer's 0.7 s watchdog.
            # Do not add blocking heartbeat requests to this short pulse.
            while not self.stop_event.is_set():
                remaining = end - time.monotonic()
                if remaining <= 0:
                    break
                if self.stop_event.wait(min(remaining, 0.04)):
                    break
                with self.lock:
                    if not self._radio_due() or not self.auto:
                        break
        finally:
            stop_sent = time.monotonic()
            if not viewer_ptz({'c': 'stop'}):
                self.heading_est = self.tilt_est = None
                raise ValueError('Camera stop unconfirmed')
            # Include half of stop acknowledgement latency in the estimate.
            self.sdr_pulse_elapsed = (stop_sent + time.monotonic()) / 2 - started
        self.stop_event.wait(SDR_SETTLE)
        self.motion_cutoff = time.time()
        return not self.stop_event.is_set()

    def _apply_visual_pose(self, pose):
        """Carry visual motor movement into SDR's angular estimate once only."""
        if pose is None:
            return
        previous = self.visual_pose
        self.visual_pose = pose
        if previous is not None and previous[0] != pose[0]:
            # Homing/calibration/restarting the detector invalidates the old pose.
            self.heading_est = self.tilt_est = None
            return
        pan_before, tilt_before = (previous[1:] if previous else (0.0, 0.0))
        if self.heading_est is not None:
            self.heading_est = _wrap180(self.heading_est + (pose[1] - pan_before) * SDR_PAN_RATE)
        if self.tilt_est is not None:
            self.tilt_est = max(-90.0, min(90.0, self.tilt_est + (pose[2] - tilt_before) * SDR_TILT_RATE))

    # -- Auto Zoom ---------------------------------------------------------
    def _set_zoom_status(self, message):
        with self.lock:
            self.zoom_status = str(message)

    def _zoom_hold(self, direction, seconds, speed, *, restore=False):
        """Run one continuous zoom pulse and stop it after *seconds*."""
        if not direction:
            return False
        if not restore and (self.stop_event.is_set() or self.zoom_cancel.is_set()):
            return False
        if not viewer_ptz({'c': 'start', 'x': '0', 'y': '0',
                           'z': '%.3f' % direction,
                           's': '%.3f' % speed}):
            self._set_zoom_status("Auto Zoom: camera rejected zoom command")
            return False
        end = time.monotonic() + max(0.05, float(seconds))
        while time.monotonic() < end:
            if not restore and (self.stop_event.is_set() or self.zoom_cancel.is_set()):
                break
            viewer_ptz({'c': 'beat'}, timeout=1.0)
            time.sleep(0.08)
        if not viewer_ptz({'c': 'stop'}):
            self._set_zoom_status('Auto Zoom stop unconfirmed')
            return False
        time.sleep(AUTO_ZOOM_RESTORE_SETTLE if restore else AUTO_ZOOM_SETTLE)
        self.motion_cutoff = time.time()
        return restore or not (self.stop_event.is_set() or self.zoom_cancel.is_set())

    def _zoom_step(self, direction, *, restore=False):
        with self.zoom_lock:
            seconds = (AUTO_ZOOM_RESTORE_STEP_SECONDS if restore
                       else AUTO_ZOOM_STEP_SECONDS)
            speed = AUTO_ZOOM_RESTORE_SPEED if restore else AUTO_ZOOM_SPEED
            return self._zoom_hold(direction, seconds, speed, restore=restore)

    def _restore_zoom_blocking(self, steps):
        """Return to the known wide view without waiting for another frame."""
        if steps <= 0:
            return
        duration = max(0.8, steps * AUTO_ZOOM_RESTORE_STEP_SECONDS + 0.4)
        with self.zoom_lock:
            restored = self._zoom_hold(-1.0, duration, AUTO_ZOOM_RESTORE_SPEED, restore=True)
        self._set_zoom_status("Auto Zoom off - wide view restored" if restored else "Auto Zoom off - restore unconfirmed")

    def _zoom_out_one(self, reason):
        with self.lock:
            steps = self.zoom_steps
        if steps <= 0:
            self._set_zoom_status(reason + " - staying wide")
            return
        self._set_zoom_status(reason + " - widening")
        if self._zoom_step(-1.0):
            with self.lock:
                self.zoom_steps = max(0, self.zoom_steps - 1)

    def _auto_zoom_update(self, detected, target, pointed):
        """Advance one Auto Zoom decision after a fresh detection result."""
        with self.lock:
            enabled = self.auto_zoom
            restore_steps = self.zoom_restore_steps
            steps = self.zoom_steps
            next_at = self.zoom_next_at

        if restore_steps:
            self._set_zoom_status(
                "Auto Zoom OFF - restoring wide view (%d step%s left)"
                % (restore_steps, "" if restore_steps == 1 else "s"))
            if self._zoom_step(-1.0, restore=True):
                with self.lock:
                    self.zoom_restore_steps = max(0, self.zoom_restore_steps - 1)
                    if self.zoom_restore_steps == 0:
                        self.zoom_status = "Auto Zoom off - wide view restored"
            return

        if not enabled:
            return

        if detected:
            with self.lock:
                if self.measurement:
                    box = self.measurement.get('box')
            # The visual loop owns pan/tilt; hold the current zoom.
            self._set_zoom_status("Drone visible - holding zoom")
            return

        if not self._radio_due():
            self._set_zoom_status("Waiting for visual detection - holding zoom")
            return

        if not target:
            self._zoom_out_one("No SDR position")
            return

        if not pointed:
            self._zoom_out_one("Target off-centre")
            return

        if steps >= AUTO_ZOOM_MAX_STEPS:
            self._set_zoom_status(
                "Auto Zoom at limit (%d/%d) - waiting for detection"
                % (steps, AUTO_ZOOM_MAX_STEPS))
            return

        if time.monotonic() < next_at:
            return

        self._set_zoom_status(
            "Auto Zoom step %d/%d - checking fresh frame"
            % (steps + 1, AUTO_ZOOM_MAX_STEPS))
        if self._zoom_step(1.0):
            with self.lock:
                self.zoom_steps += 1
                self.zoom_next_at = time.monotonic() + AUTO_ZOOM_COOLDOWN

    def _radio_due(self):
        deadline = max(self.tracking_started, self.last_visual_time) + VISUAL_LOSS_SECONDS
        return time.monotonic() > deadline

    def _sdr_update(self, stop, auto, detected, box):
        """Use coordinates only after three seconds without a visual sighting."""
        self._last_zoom_target = None
        self._last_zoom_pointed = False
        if detected or not auto or stop.is_set():
            return
        with self.lock:
            if not self._radio_due():
                return
            track_state = str(self.latest.get('state', '')).lower()
        if track_state in ('homing', 'calibrating'):
            return

        state = fetch_sdr()
        if stop.is_set():
            return
        if state is None:
            self._publish_sdr('radio-only', 'SDR waiting for the DroneID dashboard')
            return
        with self.lock:
            if not self.auto or not self._radio_due():
                return
        target, camera = sdr_target(state)
        if camera.get('ready') is False:
            self._publish_sdr('radio-only', camera.get('position_warning') or
                              'SDR pointing paused: confirm the current camera location')
            return
        if not target:
            message = ('SDR waiting for one drone with a GPS fix' if sdr_radio_present(state)
                       else 'SDR waiting for a drone coordinate')
            self._publish_sdr('radio-only', message)
            return
        if not fresh_sdr_fix(target):
            self._publish_sdr('radio-only', 'Waiting for a fresh drone position')
            return
        heading = camera.get('heading')
        tilt = camera.get('tilt')
        pose = fetch_motion_pose()
        if pose is None:
            self._publish_sdr('radio-only', 'Waiting for camera motion status before SDR turn')
            return
        if self.last_cam is None:
            self.heading_est = 0.0 if getattr(self, 'north_aligned', False) else heading
            self.tilt_est = tilt
        self._apply_visual_pose(pose)
        # Changing one reference must preserve turns already made on the other axis.
        if self.last_cam is not None:
            if heading != self.last_cam[0]:
                self.heading_est = heading
            if tilt != self.last_cam[1]:
                self.tilt_est = tilt
        self.last_cam = (heading, tilt)

        target_elev = target.get('elevation_deg')
        if target_elev is not None and -90 <= target_elev <= 90:
            if target_elev >= ZENITH_ENTER_DEG:
                self.overhead = True
            elif target_elev <= ZENITH_EXIT_DEG:
                self.overhead = False
        else:
            target_elev = None

        if self.heading_est is None and not self.overhead:
            self._publish_sdr('radio-only',
                              'Radio detected, drone out of view - set camera heading',
                              target)
            return

        pan_error = 0.0 if self.overhead else _wrap180(target['azimuth_deg'] - self.heading_est)
        pan_sign, tilt_sign = sdr_axis_signs()
        want_pan, pan_turn = sdr_pan_command(pan_error, pan_sign)
        pan_step = SDR_PAN_RATE * SDR_PULSE_SPEED * SDR_PULSE_SECONDS
        if pan_turn and pan_step > 0:
            pan_turn *= min(1.0, abs(pan_error) / pan_step)
            want_pan = pan_turn * pan_sign
        tilt_error = None
        want_tilt = 0.0
        if target_elev is not None and self.tilt_est is not None:
            tilt_error = min(target_elev, MAX_TILT_DEG) - self.tilt_est
            step = SDR_TILT_RATE * SDR_PULSE_SPEED * SDR_PULSE_SECONDS
            if abs(tilt_error) > 2.0 and step > 0:
                want_tilt = tilt_sign * max(-1.0, min(1.0, tilt_error / step))

        # Motion-status and calibration reads above may outlast the coordinate.
        if not fresh_sdr_fix(target):
            self._publish_sdr('radio-only', 'Waiting for a fresh drone position')
            return
        self._last_zoom_target = target
        if not want_pan and not want_tilt:
            self._last_zoom_pointed = (not self.overhead and tilt_error is not None
                                       and abs(tilt_error) <= 2.0)
            if self.overhead:
                message = "Drone overhead - holding pan, waiting for visual detection"
            elif tilt_error is None:
                message = "Bearing aligned; set starting tilt and lens height/altitude for vertical pointing"
            else:
                message = "SDR bearing aligned by estimate. Waiting for visual detection"
            self._publish_sdr('radio-pointing', message, target)
            return

        self._publish_sdr(
            'radio-pointing',
            ('Drone overhead - holding pan, adjusting tilt' if self.overhead else
             'SDR turning toward %.0f° from north' % target['azimuth_deg']),
            target)
        want_pan, want_tilt = round(want_pan, 3), round(want_tilt, 3)
        self.sdr_pulse_elapsed = None
        if self._sdr_pulse(want_pan, want_tilt):
            duration = self.sdr_pulse_elapsed if self.sdr_pulse_elapsed is not None else SDR_PULSE_SECONDS
            if pan_turn:
                self.heading_est += (want_pan * pan_sign * SDR_PAN_RATE * SDR_PULSE_SPEED
                                     * duration)
                self.heading_est = _wrap180(self.heading_est)
            if want_tilt:
                self.tilt_est += want_tilt * tilt_sign * SDR_TILT_RATE * SDR_PULSE_SPEED * duration
                self.tilt_est = max(-90.0, min(90.0, self.tilt_est))

    def _measurement_current(self):
        with self.lock:
            sample = self.measurement
            return sample is None or (sample["frame_time"] >= self.motion_cutoff
                                      and time.time() - sample["frame_time"] <= 0.8)

    def _motion_loop(self, stop):
        previous = None
        next_radio_check = 0.0
        while not stop.is_set():
            self.motion_ready.wait(0.15)
            self.motion_ready.clear()
            with self.motion_gate:
                with self.lock:
                    result = self.measurement
                    restore = self.zoom_restore_steps
                    auto = self.auto
                if stop.is_set():
                    break
                try:
                    if restore and not (result and result.get("visual_busy")):
                        self._auto_zoom_update(False, None, False)
                        continue
                    if result and result.get("visual_busy") and self._measurement_current():
                        continue
                    detected = bool(result and result["detected"] and self._measurement_current())
                    if detected:
                        # Visual tracking owns pan and tilt until the loss timer expires.
                        if not self.auto_zoom and not self.zoom_steps:
                            continue
                        if result is previous or not self._measurement_current():
                            continue
                    else:
                        now = time.monotonic()
                        if now < next_radio_check:
                            continue
                        next_radio_check = now + 0.25
                    previous = result
                    if not detected:
                        self._sdr_update(stop, auto, False, None)
                    with self.lock:
                        latest = self.measurement
                    if (not stop.is_set() and latest and not latest.get("center_hold") and latest["detected"] == detected
                            and self._measurement_current()):
                        self._auto_zoom_update(detected, self._last_zoom_target, self._last_zoom_pointed)
                except (ValueError, OSError) as error:
                    self._set_error(error, stop)

    def _run(self, stop):
        previous = None
        while not stop.is_set():
            with self.lock:
                auto = self.auto
            try:
                frame, _, snapshot = fetch(VIEWER_PORT, '/snap', timeout=5)
                published = float(snapshot['X-Frame-Time'])
                frame_id = snapshot['X-Frame-Id']
                with self.lock:
                    if stop.is_set():
                        break
                    self.health["camera_time"] = published
                if frame_id == previous or time.time() - published > 0.8:
                    with self.lock:
                        if time.time() - published > 0.8:
                            self.health.update(visual="waiting for fresh video", last_drop="old camera image")
                    stop.wait(0.05)
                    continue
                previous = frame_id
                if stop.is_set():
                    break
                started = time.perf_counter()
                with self.lock:
                    self.health["visual"] = "processing"
                    # During SDR acquisition, keep looking for the drone without
                    # reserving the motors for the duration of image inference.
                    visual_control = self.measurement is not None and not (auto and self._radio_due())
                control = visual_control and self.motion_gate.acquire(blocking=False)
                try:
                    image, detected, meta = fetch(
                        DETECTOR_PORT, '/track', frame,
                        headers={'Content-Type': 'image/jpeg',
                                 'X-Auto-Track': '1' if auto else '0',
                                 'X-Frame-Time': str(published),
                                 'X-Observe-Only': '0' if control and published >= self.motion_cutoff else '1',
                                 'X-Want-Image': '1' if self.want_annotated else '0'},
                        timeout=8)
                    box = visual_box(detected, meta)
                    if box is not None:
                        with self.lock:
                            age = time.time() - published
                            if not stop.is_set() and 0 <= age <= 0.8:
                                self.last_visual_time = time.monotonic() - age
                                self.radio_status = None
                finally:
                    if control:
                        self.motion_gate.release()
                if stop.is_set():
                    break
                elapsed_ms = (time.perf_counter() - started) * 1000
                if time.time() - published > 0.8 or meta.get("X-Frame-Dropped"):
                    reason = meta.get("X-Drop-Reason") or ("result older than 0.8 s" if time.time() - published > 0.8 else "detector skipped frame")
                    with self.lock:
                        if stop.is_set():
                            break
                        observation = meta.get("X-Visual-Observation")
                        visual = observation + " in skipped frame" if observation else "waiting for usable result"
                        self.health.update(visual=visual, ms=elapsed_ms, last_drop=reason)
                        if observation:
                            self.health["observation"] = visual
                        # A late negative result cannot steer the camera, but it
                        # can release an expired visual lock after its motor stops.
                        if (observation == "no drone found" and reason == "result older than 0.8 s"
                                and meta.get("X-Visual-Busy") == "0" and self.measurement
                                and published > self.measurement["frame_time"]
                                and published >= self.motion_cutoff):
                            self.measurement = None
                            self.motion_ready.set()
                        if self.measurement is None and self.latest.get("state") == "starting":
                            self.latest.update(state="stale", message=reason)
                    stop.wait(0.05)
                    continue
                elapsed = time.perf_counter() - started
                detect_ms = _number(meta, 'X-Detect-Ms')
                result = {
                    "ok": True,
                    "detected": box is not None,
                    "box": box,
                    "state": meta.get('X-Track-State', ''),
                    "message": meta.get('X-Track-Message', ''),
                    "center_hold": meta.get("X-Center-Hold") == "1",
                    "visual_busy": meta.get('X-Visual-Busy') == '1',
                    "phase": meta.get('X-Track-Phase', ''),
                    "calibrated": meta.get('X-Track-Calibrated', ''),
                    "predicted_u": _number(meta, 'X-Predicted-U'),
                    "predicted_v": _number(meta, 'X-Predicted-V'),
                    "predicted_age": _number(meta, 'X-Predicted-Age'),
                    "camera_u": _number(meta, 'X-Camera-U'),
                    "camera_v": _number(meta, 'X-Camera-V'),
                    "detect_ms": detect_ms if detect_ms is not None else elapsed * 1000.0,
                    "latency": time.time() - published,
                    "frame_time": published, "frame_id": frame_id,
                    "updated": time.monotonic(),
                }
                with self.lock:
                    if not stop.is_set():
                        self.annotated = image if self.want_annotated else None
                        self.latest = result
                        self.health.update(visual="drone found" if result["detected"] else "no drone in frame", ms=result["detect_ms"])
                        self.measurement = result
                self.motion_ready.set()
            except Exception as error:
                with self.lock:
                    if stop.is_set():
                        break
                    self.health.update(visual="retrying", last_drop=str(error))
                    self.latest = {"ok": True, "detected": False, "box": None,
                                   "state": "stale", "message": str(error)}
                stop.wait(0.35)
            stop.wait(0.01)


DETECTION = DetectionWorker()
def lower_for_alignment():
    calibration = Path(__file__).resolve().parent / 'detector/work/ptz_calibration.json'
    try:
        settings = json.loads(calibration.read_text())
        rate = float(settings['rate_v'])
        if settings.get('source') != 'bidirectional-image-shift' or not 0.02 <= abs(rate) <= 3:
            raise ValueError()
    except (OSError, KeyError, TypeError, ValueError):
        raise ValueError('Calibrate the camera before aligning north')
    try:
        if not viewer_ptz({'c': 'start', 'x': '0', 'y': '-1' if rate > 0 else '1',
                           'z': '0', 's': '0.45'}):
            raise ValueError('Camera did not acknowledge downward tilt')
        end = time.monotonic() + 0.8
        while time.monotonic() < end:
            time.sleep(0.1)
            if not viewer_ptz({'c': 'beat'}):
                raise ValueError('Downward tilt interrupted')
    finally:
        if not viewer_ptz({'c': 'stop'}):
            raise ValueError('Camera stop unconfirmed')


CONTROL = threading.Lock()
MANUAL_LOCK = threading.Lock()
manual_mode = False
manual_resume = None
manual_token = None
manual_deadline = 0.0
alignment_ready = False
owner_session = None
calibrating_session = None


class Handler(BaseHTTPRequestHandler):
    timeout = 15

    def reply(self, data, mime, status=200):
        self.send_response(status)
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Content-Type', mime)
        self.send_header('Content-Length', str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def reply_json(self, value, status=200):
        self.reply(json.dumps(value).encode(), 'application/json', status)

    def do_GET(self):
        path = self.path.split('?', 1)[0]
        if path == '/':
            return self.reply(PAGE.encode(), 'text/html; charset=utf-8')
        if path == '/control-mode':
            return self.reply_json({'manual': manual_mode})
        if path == '/controller':
            page = Path(__file__).with_name('manual_controller.html').read_text()
            return self.reply(page.replace('__VIEWER_PORT__', str(VIEWER_PORT)).encode(),
                              'text/html; charset=utf-8')
        if path == '/preview.jpg':
            try:
                image, _, _ = fetch(VIEWER_PORT, '/snap', timeout=3)
            except ValueError as error:
                return self.reply(str(error).encode(), 'text/plain', 503)
            return self.reply(image, 'image/jpeg')
        if path == '/annotated':
            with DETECTION.lock:
                image = DETECTION.annotated
            return self.reply(image or b'', 'image/jpeg', 200 if image else 204)
        if path == '/latest':
            return self.reply_json(DETECTION.snapshot())
        if path == '/position-age':
            state = fetch_sdr()
            times = [d['position_time'] for d in (state or {}).get('drones', [])
                     if isinstance(d.get('position_time'), (int, float)) and d['position_time'] > 0]
            return self.reply_json({'position_time': max(times, default=None),
                                    'status': 'no coordinates yet' if state is not None else 'SDR dashboard unavailable'})
        if path == '/embed':
            return self.reply(EMBED_PAGE.encode(), 'text/html; charset=utf-8')
        return self.send_error(404)

    def manual_mode_change(self, enter):
        global manual_mode, manual_resume
        with CONTROL:
            if enter and not manual_mode:
                running = bool(DETECTION.thread and DETECTION.thread.is_alive())
                if calibrating_session or (owner_session and not running):
                    return self.reply_json({'error': 'Finish camera alignment or calibration first.'}, 409)
                manual_mode = True
                if running:
                    manual_resume = (DETECTION.auto, DETECTION.want_annotated,
                                     DETECTION.north_aligned, DETECTION.auto_zoom)
                    DETECTION.stop(restore_zoom=False)
            try:
                if enter and manual_resume:
                    fetch(DETECTOR_PORT, '/track/stop', b'')
                if not enter and manual_mode:
                    if manual_resume and owner_session:
                        auto, annotated, north, zoom = manual_resume
                        # Manual moves change the lens pose. Re-establish the reference first.
                        result = json.loads(fetch(DETECTOR_PORT, '/track/home', b'')[0])
                        if not result.get('ok') or result.get('stopped'):
                            raise ValueError('Could not restore the tracking preset. Press Done to retry.')
                        camera = (fetch_sdr(timeout=0.5) or {}).get('camera')
                        DETECTION.auto_zoom = zoom
                        DETECTION.start(auto, annotated, north, camera)
                    manual_resume = None
                    manual_mode = False
            except ValueError as error:
                return self.reply_json({'error': str(error)}, 503)
            return self.reply_json({'ok': True})

    def manual_control(self, action):
        global manual_token, manual_deadline
        token = self.headers.get('X-Manual-Control', '')
        if not token or len(token) > 80:
            return self.reply_json({'error': 'Missing controller session'}, 400)
        if action in ('enter', 'done'):
            return self.manual_mode_change(action == 'enter')
        if action in ('beat', 'stop'):
            with MANUAL_LOCK:
                if token == manual_token and manual_deadline > time.monotonic():
                    manual_deadline = time.monotonic() + 0.55 if action == 'beat' else 0
            return self.reply_json({'ok': True})

        directions = {
            'left': (-1, 0, 0), 'right': (1, 0, 0),
            'up': (0, 1, 0), 'down': (0, -1, 0),
            'zoom-in': (0, 0, 1), 'zoom-out': (0, 0, -1),
        }
        if action not in directions and action != 'home':
            return self.reply_json({'error': 'Unknown direction'}, 400)
        if not CONTROL.acquire(blocking=False):
            return self.reply_json({'error': 'Camera busy'}, 409)
        try:
            if not manual_mode or calibrating_session:
                return self.reply_json({'error': 'Open the camera controller to take manual control.'}, 409)
            if action == 'home':
                conn = http.client.HTTPConnection('127.0.0.1', VIEWER_PORT, timeout=4)
                try:
                    conn.request('GET', '/goto')
                    response = conn.getresponse()
                    ok = response.status in (200, 204)
                    return self.reply_json({'ok': ok, 'error': response.reason}, 200 if ok else 409)
                finally:
                    conn.close()
            pan, tilt = sdr_axis_signs()
            x, y, zoom = directions[action]
            with MANUAL_LOCK:
                manual_token = token
                manual_deadline = time.monotonic() + 0.55
            try:
                moved = viewer_ptz({'c': 'start', 'x': x * pan, 'y': y * tilt, 'z': zoom, 's': 0.25})
                last_beat = time.monotonic()
                while moved:
                    with MANUAL_LOCK:
                        if time.monotonic() >= manual_deadline:
                            break
                    if time.monotonic() - last_beat >= 0.2:
                        if not viewer_ptz({'c': 'beat'}):
                            break
                        last_beat = time.monotonic()
                    time.sleep(0.025)
            finally:
                with MANUAL_LOCK:
                    manual_token = None
                stopped = viewer_ptz({'c': 'stop'})
            if not stopped:
                return self.reply_json({'error': 'Camera stop could not be confirmed'}, 502)
            status = json.loads(fetch(VIEWER_PORT, '/status', timeout=1)[0])
            if not moved or status.get('ptz_error'):
                return self.reply_json({'error': status.get('ptz_error') or 'Move rejected'}, 409)
            return self.reply_json({'ok': True})
        except (ValueError, OSError, http.client.HTTPException):
            return self.reply_json({'error': 'Camera viewer unavailable'}, 502)
        finally:
            CONTROL.release()

    def do_POST(self):
        global owner_session, calibrating_session, alignment_ready, manual_resume
        session = self.headers.get('X-Session')
        if self.path.startswith('/manual/'):
            return self.manual_control(self.path[len('/manual/'):])
        if self.path == '/latest':
            return self.reply_json(DETECTION.snapshot())
        if self.path == '/auto-zoom':
            if not session:
                return self.reply_json({"ok": False, "error": "Session required"}, 400)
            try:
                length = int(self.headers.get('Content-Length', '0') or 0)
                raw = self.rfile.read(length) if length else b'{}'
                data = json.loads(raw.decode('utf-8'))
                with CONTROL:
                    if manual_mode:
                        return self.reply_json({'error': 'Manual control active. Press Done on the controller.'}, 409)
                    if owner_session != session:
                        return self.reply_json({"ok": False, "error": "Start detection in this tab first"}, 409)
                    result = DETECTION.set_auto_zoom(bool(data.get('enabled')))
                return self.reply_json(result)
            except (ValueError, json.JSONDecodeError) as error:
                return self.reply_json({"ok": False, "error": str(error)}, 400)
        if self.path == '/calibrate':
            with CONTROL:
                if manual_mode:
                    return self.reply_json({'error': 'Manual control active. Press Done on the controller.'}, 409)
                if owner_session or calibrating_session:
                    return self.reply_json({"ok": False, "error": "Camera is busy"}, 409)
                calibrating_session = session or "manual"
            try:
                data, _, _ = fetch(DETECTOR_PORT, '/calibrate', b'')
                return self.reply(data, 'application/json')
            except ValueError as error:
                return self.reply_json({"ok": False, "error": str(error)}, 503)
            finally:
                with CONTROL:
                    calibrating_session = None
        if self.path in ('/start', '/auto', '/stop', '/home', '/align', '/lower'):
            if not session:
                return self.reply_json({"ok": False, "error": "Session required"}, 400)
            if self.path == '/lower':
                with CONTROL:
                    if manual_mode:
                        return self.reply_json({'error': 'Manual control active. Press Done on the controller.'}, 409)
                    if owner_session != session or not alignment_ready:
                        return self.reply_json({"error": "Alignment is not active"}, 409)
                    try:
                        lower_for_alignment()
                    except (OSError, ValueError) as error:
                        return self.reply_json({"error": str(error)}, 503)
                return self.reply_json({"ok": True})
            if self.path in ('/start', '/home', '/align'):
                requested_at = time.time()
                ticket = object()
                with CONTROL:
                    if manual_mode:
                        return self.reply_json({'error': 'Manual control active. Press Done on the controller.'}, 409)
                    if calibrating_session:
                        return self.reply_json({"ok": False, "error": "Calibration in progress"}, 409)
                    if alignment_ready and self.path == '/align':
                        # The camera is stationary. Let the tab the user just opened
                        # finish the existing alignment without moving it again.
                        owner_session = session
                        return self.reply_json({"ok": True, "owner": True})
                    if alignment_ready and self.path == '/start' and owner_session != session:
                        return self.reply_json({"ok": False, "error": "Continue north alignment in the most recently opened alignment tab"}, 409)
                    resume = self.path == '/start' and owner_session == session and alignment_ready
                    if owner_session is not None and not resume:
                        if self.path == '/align' and not (DETECTION.thread and DETECTION.thread.is_alive()):
                            return self.reply_json({"ok": False, "error": "Camera is moving to its start position. Try again in a moment."}, 409)
                        if self.path == '/home':
                            return self.reply_json({"ok": False, "error": "Camera is busy"}, 409)
                        return self.reply_json({"ok": True, "owner": session == owner_session})
                    alignment_ready = False
                    owner_session = session
                    DETECTION.start_ticket = ticket
                try:
                    data, _, _ = fetch(DETECTOR_PORT, '/track/home', b'',
                                       headers={'X-Home-Requested': str(requested_at)})
                    home_result = json.loads(data)
                    home_camera = None
                    if self.path == '/start' and home_result.get('ok') and not home_result.get('stopped'):
                        home_camera = (fetch_sdr(timeout=0.5) or {}).get('camera')
                    with CONTROL:
                        if DETECTION.start_ticket is not ticket or owner_session != session or home_result.get("stopped"):
                            return self.reply_json({"ok": False, "error": "Start cancelled"}, 409)
                        if not home_result.get('ok'):
                            raise ValueError('Camera did not reach home')
                        if self.path == '/align':
                            lower_for_alignment()
                            alignment_ready = True
                            return self.reply_json({"ok": True, "owner": True})
                        if self.path == '/home':
                            owner_session = None
                            return self.reply_json({"ok": True, "owner": False})
                        DETECTION.start(self.headers.get('X-Auto-Track', '1') != '0',
                                        self.headers.get('X-Annotated') == '1', north_aligned=resume, home_camera=home_camera)
                    return self.reply_json({"ok": True, "owner": True})
                except ValueError as error:
                    with CONTROL:
                        if DETECTION.start_ticket is ticket:
                            owner_session = None
                    return self.reply_json({"ok": False, "error": str(error)}, 503)
            with CONTROL:
                try:
                    auto = self.headers.get('X-Auto-Track', '1') != '0'
                    if manual_mode:
                        if self.path == '/stop' and session == owner_session:
                            manual_resume = None
                            owner_session = None
                        return self.reply_json({'ok': True, 'owner': session == owner_session})
                    if self.path == '/stop':
                        if session in (owner_session, calibrating_session):
                            alignment_ready = False
                            DETECTION.start_ticket = None
                            DETECTION.stop_event.set()
                            DETECTION.zoom_cancel.set()
                            try:
                                fetch(DETECTOR_PORT, '/track/stop', b'')
                            except ValueError:
                                viewer_ptz({'c': 'stop'})
                                raise
                            finally:
                                DETECTION.stop()
                                owner_session = None
                    elif self.path == '/auto':
                        if session == owner_session:
                            DETECTION.set_auto(auto)
                    return self.reply_json({"ok": True, "owner": session == owner_session})
                except ValueError as error:
                    return self.reply_json({"ok": False, "error": str(error)}, 503)

        if self.path == '/check':
            return self.send_error(410)

        return self.send_error(404)


if __name__ == '__main__':
    with ThreadingHTTPServer(('127.0.0.1', DASHBOARD_PORT), Handler) as server:
        url = f'http://127.0.0.1:{server.server_port}/'
        print(f'Wired camera dashboard: {url}\nLeave this window open while using the dashboard.', flush=True)
        if os.environ.get('WIRED_NO_OPEN') != '1':
            threading.Thread(target=webbrowser.open, args=(url,), daemon=True).start()
        server.serve_forever()
