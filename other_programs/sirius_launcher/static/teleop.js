'use strict';
const DRIVE={session:'',seq:0,enabled:false,wantEnabled:false,pendingArm:false,stopping:false,visible:false,heartbeatBusy:false,lastReply:0,state:null,disabledReason:''};
const DRIVE_KEYS={ArrowUp:65,ArrowDown:66,ArrowLeft:68,ArrowRight:67,',':44,'.':46};
const DRIVE_LIMIT_DEFAULT={linear:1.0,angular:.9};
const DRIVE_LIMIT_KEY='sirius-teleop-limits';
function driveLimitInputs(){return {linear:document.getElementById('drive-linear-max'),angular:document.getElementById('drive-angular-max')};}
function driveReadLimits(){
  const inputs=driveLimitInputs();
  const linear=Number(inputs.linear&&inputs.linear.value),angular=Number(inputs.angular&&inputs.angular.value);
  if(!Number.isFinite(linear)||!Number.isFinite(angular)||linear<.1||linear>2||angular<.1||angular>3.14)return null;
  return {linear,angular};
}
function drivePersistLimits(limits){try{localStorage.setItem(DRIVE_LIMIT_KEY,JSON.stringify(limits));}catch(error){}}
function driveRestoreLimits(){
  const inputs=driveLimitInputs();if(!inputs.linear||!inputs.angular)return;
  let limits=DRIVE_LIMIT_DEFAULT;
  try{const saved=JSON.parse(localStorage.getItem(DRIVE_LIMIT_KEY)||'null');if(saved&&Number.isFinite(saved.linear)&&Number.isFinite(saved.angular))limits=saved;}catch(error){}
  inputs.linear.value=String(limits.linear);inputs.angular.value=String(limits.angular);
}
driveRestoreLimits();
function driveSession(){return crypto.randomUUID?crypto.randomUUID().replaceAll('-',''):Array.from(crypto.getRandomValues(new Uint8Array(20)),b=>b.toString(16).padStart(2,'0')).join('');}
function drivePaint(state){
  if(state)DRIVE.state=state;
  const s=DRIVE.state||{}, active=DRIVE.enabled;
  const panel=document.getElementById('drive-panel');if(!panel)return;
  panel.classList.toggle('driving',active);
  document.getElementById('header-teleop').classList.toggle('driving',active);
  TERMINAL_DRIVE_BUTTON.textContent=active?'テレオペ ON':'テレオペ';
  document.getElementById('drive-mode').textContent=active?'キー操作 ON':'操作 OFF';
  const routeChoice=document.getElementById('drive-route-mode');
  const changingRoute=!s.enabled&&s.route_mode&&s.route_mode!==routeChoice.value;
  const blocked=s.blocked&&!(changingRoute&&s.blocked===s.route_blocked)?s.blocked:'';
  const status=document.getElementById('drive-status');
  const stationary=[s.linear,s.angular,s.target_linear,s.target_angular].every(speed=>speed===0);
  const activeStatus=DRIVE.stopping?'停止指令を確認中':stationary?'停止中・操作は有効です':'操作中';
  status.textContent=s.error||blocked||(s.enabled&&!s.owned?'別の画面で操作中':active?activeStatus:DRIVE.disabledReason||(changingRoute?'有効化時に選択した接続を確認します':'操作は無効です'));
  status.classList.toggle('drive-blocked',!!(s.error||blocked));
  document.getElementById('drive-arm').textContent=active?'操作を無効にする':'操作を有効にする';
  document.getElementById('drive-arm').disabled=DRIVE.pendingArm||(!active&&!!(blocked||s.enabled));
  document.querySelectorAll('[data-drive-key]').forEach(b=>b.disabled=!active||DRIVE.stopping);
  const number=(v,d)=>Number.isFinite(v)?v.toFixed(d):'0.'+'0'.repeat(d);
  for(const [id,key,d] of [['drive-linear','linear',2],['drive-angular','angular',3],['drive-target-linear','target_linear',2],['drive-target-angular','target_angular',3]]){
    document.getElementById(id).textContent=number(s[key],d);
  }
  document.getElementById('drive-topic').textContent=s.topic||'/cmd_vel';
  routeChoice.disabled=!!(s.enabled||DRIVE.pendingArm);
  if(s.enabled&&s.route_mode)routeChoice.value=s.route_mode;
  // Do not overwrite the user's limit inputs from polling; they are applied
  // explicitly with the limits action or when arming.
}
async function driveRequest(action,key){
  if(!DRIVE.session)DRIVE.session=driveSession();
  const body={action,session:DRIVE.session,seq:++DRIVE.seq,domain:dom()};
  if(action==='arm')body.route_mode=document.getElementById('drive-route-mode').value;
  if(action==='arm'||action==='limits'){
    const limits=driveReadLimits();
    if(!limits)throw new Error('速度上限は 並進0.1〜2.0 m/s、旋回0.1〜3.14 rad/s で指定してください');
    body.linear_max=limits.linear;body.angular_max=limits.angular;
  }
  if(key!==undefined)body.key=key;
  const superseded=()=>body.session!==DRIVE.session||body.seq<DRIVE.lastReply||
    (DRIVE.stopping&&(action==='heartbeat'||action==='key'));
  let response,state;
  try{
    response=await fetch('/api/teleop',{method:'POST',headers:{'Content-Type':'application/json'},
      body:JSON.stringify(body),signal:AbortSignal.timeout(6000)});
    state=await response.json();
  }catch(error){
    if(superseded())return;
    throw new Error('速度指令の応答を確認できません');
  }
  if(superseded())return;
  if(response.status===409&&state.error==='古い操作を破棄しました'&&
      body.seq<DRIVE.seq&&(action==='heartbeat'||action==='key'))return;
  DRIVE.lastReply=body.seq;
  if(!response.ok||!state.ok){
    const lostControl=!state.enabled&&state.error==='先に操作を有効にしてください';
    throw new Error((lostControl&&(state.blocked||state.reason))||state.error||'速度指令を確認できません');
  }
  if(DRIVE.wantEnabled&&(!state.enabled||!state.owned)){
    driveDisable(state.blocked||state.reason||'操作の有効状態を確認できません');
    return;
  }
  DRIVE.enabled=!!(DRIVE.wantEnabled&&state.enabled&&state.owned);
  drivePaint(state);
  return state;
}
async function driveArm(){
  if(DRIVE.enabled){driveDisable();return;}
  if(DRIVE.pendingArm||DRIVE.stopping)return;
  const limits=driveReadLimits();
  if(!limits){toast('速度上限は 並進0.1〜2.0 m/s、旋回0.1〜3.14 rad/s で指定してください',true);return;}
  drivePersistLimits(limits);
  DRIVE.session=driveSession();DRIVE.seq=0;DRIVE.lastReply=0;DRIVE.wantEnabled=true;DRIVE.pendingArm=true;DRIVE.disabledReason='';drivePaint();
  try{await driveRequest('arm');document.getElementById('drive-panel').focus({preventScroll:true});}
  catch(error){driveDisable(error.message);}
  finally{DRIVE.pendingArm=false;drivePaint();}
}
async function driveApplyLimits(){
  const limits=driveReadLimits();
  if(!limits){toast('速度上限は 並進0.1〜2.0 m/s、旋回0.1〜3.14 rad/s で指定してください',true);return;}
  drivePersistLimits(limits);
  try{await driveRequest('limits');toast('速度上限を適用しました');}
  catch(error){toast(error.message,true);}
}
function driveResetLimits(){
  const inputs=driveLimitInputs();
  if(!inputs.linear||!inputs.angular)return;
  inputs.linear.value=String(DRIVE_LIMIT_DEFAULT.linear);
  inputs.angular.value=String(DRIVE_LIMIT_DEFAULT.angular);
  drivePersistLimits(DRIVE_LIMIT_DEFAULT);
  if(DRIVE.enabled)driveApplyLimits();
  else toast('速度上限を 1.0 m/s / 0.9 rad/s に戻しました');
}
function driveDisable(reason){
  const shouldSend=DRIVE.wantEnabled||DRIVE.pendingArm;
  DRIVE.enabled=false;DRIVE.wantEnabled=false;DRIVE.pendingArm=false;
  DRIVE.disabledReason=reason||DRIVE.disabledReason;
  drivePaint({...DRIVE.state,enabled:false,owned:false,linear:0,angular:0,target_linear:0,target_angular:0,
    reason:reason||'操作は無効です',error:reason||''});
  if(shouldSend)driveRequest('disable').catch(()=>{});
}
async function driveKey(key){
  if(!DRIVE.enabled||DRIVE.stopping)return;
  try{await driveRequest('key',key);}catch(error){driveDisable(error.message);}
}
async function driveStop(){
  if(DRIVE.stopping)return;
  if(DRIVE.pendingArm)driveDisable();
  DRIVE.stopping=true;
  drivePaint({...DRIVE.state,linear:0,angular:0,target_linear:0,target_angular:0});
  try{await driveRequest('stop');}catch(error){driveDisable(error.message);}
  finally{DRIVE.stopping=false;drivePaint();}
}
async function drivePoll(){
  if(!DRIVE.visible||document.hidden||DRIVE.stopping||(DRIVE.wantEnabled&&DRIVE.lastReply<DRIVE.seq))return;
  const session=DRIVE.session,sequence=DRIVE.seq;
  const isCurrent=()=>session===DRIVE.session&&sequence===DRIVE.seq;
  try{
    const response=await fetch('/api/teleop/status?session='+encodeURIComponent(session),{cache:'no-store',signal:AbortSignal.timeout(6000)});
    if(!response.ok)throw new Error('状態を確認できません');
    const state=await response.json();
    if(!isCurrent())return;
    // Only a command acknowledgement can enable this browser.
    if(DRIVE.enabled&&(!state.enabled||!state.owned||state.blocked)){
      driveDisable(state.blocked||state.reason||'操作の有効状態を確認できません');
      return;
    }
    drivePaint(state);
  }catch(error){if(isCurrent())driveDisable('接続を確認できません');}
}
const DRIVE_PANEL=document.getElementById('drive-panel');
const DRIVE_ANCHOR=document.createComment('docked teleop position');
DRIVE_PANEL.before(DRIVE_ANCHOR);
const DRIVE_DRAWER=document.createElement('aside');
DRIVE_DRAWER.id='drive-drawer';DRIVE_DRAWER.hidden=true;
DRIVE_DRAWER.setAttribute('role','dialog');DRIVE_DRAWER.setAttribute('aria-label','テレオペ');
document.body.append(DRIVE_DRAWER);
const TERMINAL_LAYOUT=document.querySelector('.terminal-layout');
const TERMINAL_DRIVE_SLOT=document.createElement('aside');TERMINAL_DRIVE_SLOT.id='terminal-drive-slot';TERMINAL_DRIVE_SLOT.className='terminal-drive-slot';TERMINAL_DRIVE_SLOT.hidden=true;TERMINAL_DRIVE_SLOT.setAttribute('aria-label','ターミナルのテレオペ');TERMINAL_LAYOUT.append(TERMINAL_DRIVE_SLOT);
const TERMINAL_DRIVE_BUTTON=document.createElement('button');
TERMINAL_DRIVE_BUTTON.type='button';TERMINAL_DRIVE_BUTTON.className='ttab terminal-teleop-toggle';
TERMINAL_DRIVE_BUTTON.textContent='テレオペ';
TERMINAL_DRIVE_BUTTON.setAttribute('aria-expanded','false');
TERMINAL_DRIVE_BUTTON.setAttribute('aria-controls',TERMINAL_DRIVE_SLOT.id);
TERMINAL_DRIVE_BUTTON.onclick=()=>toggleTeleop();
document.getElementById('termtabs').append(TERMINAL_DRIVE_BUTTON);
const driveAppbar=document.querySelector('.appbar');
function driveDrawerPosition(){DRIVE_DRAWER.style.setProperty('--drive-top',Math.max(12,driveAppbar.getBoundingClientRect().bottom+12)+'px');}
new ResizeObserver(driveDrawerPosition).observe(driveAppbar);
window.addEventListener('resize',driveDrawerPosition);
let driveReturnFocus=null;
function showTerminalDrive(open){
  TERMINAL_DRIVE_SLOT.hidden=!open;
  TERMINAL_LAYOUT.classList.toggle('terminal-teleop-open',open);
  TERMINAL_DRIVE_BUTTON.setAttribute('aria-expanded',String(open));
  const header=document.getElementById('header-teleop');
  header.setAttribute('aria-expanded',String(open));
  header.title=(open?'テレオペを閉じる':'テレオペを開く')+'（Alt+T / Mac: Option+T）';
}
function teleopPageChanged(page){
  driveDisable();
  const header=document.getElementById('header-teleop');
  const terminalVisible=window.isPageVisible?isPageVisible('terminal'):page==='terminal';
  if(terminalVisible){
    DRIVE_DRAWER.hidden=true;
    if(DRIVE_PANEL.parentElement!==TERMINAL_DRIVE_SLOT){
      TERMINAL_DRIVE_SLOT.append(DRIVE_PANEL);
      showTerminalDrive(false);
    }
    document.getElementById('viz-layout').classList.add('drive-undocked');document.getElementById('drive-close').hidden=true;
  }else if(DRIVE_PANEL.parentElement===TERMINAL_DRIVE_SLOT){
    showTerminalDrive(false);DRIVE_ANCHOR.after(DRIVE_PANEL);document.getElementById('viz-layout').classList.remove('drive-undocked');
  }
  DRIVE.visible=terminalVisible?!TERMINAL_DRIVE_SLOT.hidden:
    (window.isPageVisible?isPageVisible('visualization'):page==='visualization')||!DRIVE_DRAWER.hidden;
  if(DRIVE.visible)drivePoll();
}
function toggleTeleop(force){
  if(window.isPageVisible?isPageVisible('terminal'):document.body.dataset.page==='terminal'){
    const open=typeof force==='boolean'?force:TERMINAL_DRIVE_SLOT.hidden;
    if(open===TERMINAL_DRIVE_SLOT.hidden){
      if(!open)driveDisable();
      showTerminalDrive(open);DRIVE.visible=open;
      if(open)drivePoll();
    }
    if(open)DRIVE_PANEL.focus({preventScroll:true});
    else TERMINAL_DRIVE_BUTTON.focus({preventScroll:true});
    return;
  }
  const open=typeof force==='boolean'?force:DRIVE_DRAWER.hidden;
  if(open===!DRIVE_DRAWER.hidden){if(open)DRIVE_PANEL.focus({preventScroll:true});return;}
  driveDisable();
  const header=document.getElementById('header-teleop');
  if(open){
    driveReturnFocus=document.activeElement;
    driveDrawerPosition();
    DRIVE_DRAWER.hidden=false;DRIVE_DRAWER.append(DRIVE_PANEL);
  }else{
    DRIVE_ANCHOR.after(DRIVE_PANEL);DRIVE_DRAWER.hidden=true;
  }
  document.getElementById('viz-layout').classList.toggle('drive-undocked',open);
  document.getElementById('drive-close').hidden=!open;
  header.setAttribute('aria-expanded',String(open));
  header.title=(open?'テレオペを閉じる':'テレオペを開く')+'（Alt+T / Mac: Option+T）';
  DRIVE.visible=open||document.body.dataset.page==='visualization';
  if(open){DRIVE_PANEL.focus({preventScroll:true});drivePoll();}
  else if(driveReturnFocus&&driveReturnFocus.isConnected&&driveReturnFocus.getClientRects().length)driveReturnFocus.focus({preventScroll:true});
  else header.focus({preventScroll:true});
}
document.getElementById('drive-close').addEventListener('click',()=>toggleTeleop(false));
document.querySelectorAll('[data-drive-key]').forEach(button=>button.addEventListener('click',()=>driveKey(Number(button.dataset.driveKey))));
document.getElementById('drive-arm').addEventListener('click',driveArm);
document.getElementById('drive-limits-apply').addEventListener('click',driveApplyLimits);
document.getElementById('drive-limits-reset').addEventListener('click',driveResetLimits);
document.getElementById('drive-route-mode').addEventListener('change',()=>drivePaint());
document.getElementById('drive-stop').addEventListener('click',driveStop);
function driveElectronicStop(active){
  driveDisable();
  if(!window.requestElectronicStop||!window.requestElectronicStop(active))toast('電子停止の状態・通信を確認してください',true);
}
document.getElementById('drive-estop-on').addEventListener('click',()=>driveElectronicStop(true));
document.getElementById('drive-estop-off').addEventListener('click',()=>driveElectronicStop(false));
document.addEventListener('keydown',event=>{
  if(!DRIVE.visible||event.isComposing||event.ctrlKey||event.metaKey||event.altKey||!event.target.closest('#drive-panel')||event.target.closest('input,textarea,select,[contenteditable]'))return;
  const key=event.code==='KeyQ'?'q':event.code==='KeyE'?'e':event.key.toLowerCase();
  if(key!=='q'&&key!=='e')return;event.preventDefault();event.stopPropagation();if(!event.repeat)driveElectronicStop(key==='q');
});
document.addEventListener('keydown',event=>{
  if(!DRIVE.visible||!DRIVE.enabled||event.isComposing||event.ctrlKey||event.metaKey||event.altKey)return;
  if(event.target.closest('input,textarea,select,[contenteditable]'))return;
  if(event.key===' '){event.preventDefault();if(!event.repeat)driveStop();return;}
  const key=DRIVE_KEYS[event.key];if(key===undefined)return;
  event.preventDefault();if(!event.repeat)driveKey(key);
});
window.addEventListener('blur',()=>{if(DRIVE.wantEnabled)driveDisable('ウィンドウからフォーカスが外れたため操作を解除しました');});
document.addEventListener('focusin',event=>{if(DRIVE.wantEnabled&&event.target.closest('input,textarea,select,[contenteditable]'))driveDisable('入力欄に移動したため操作を解除しました');});
document.addEventListener('visibilitychange',()=>{if(document.hidden&&DRIVE.wantEnabled)driveDisable('画面が非表示になったため操作を解除しました');});
document.getElementById('domain').addEventListener('change',()=>driveDisable());
window.addEventListener('pagehide',()=>{
  if(!DRIVE.session)return;
  navigator.sendBeacon('/api/teleop',new Blob([JSON.stringify({action:'disable',session:DRIVE.session,seq:++DRIVE.seq,domain:dom()})],{type:'application/json'}));
  DRIVE.enabled=false;DRIVE.wantEnabled=false;
});
// Allow the Face dialog to host the same teleop panel without duplicating controls.
let faceTeleopHost=null;
window.siriusTeleopAttach=function(host){
  if(!host)return;
  driveDisable();
  faceTeleopHost=host;
  DRIVE_DRAWER.hidden=true;
  document.getElementById('drive-close').hidden=true;
  if(DRIVE_PANEL.parentElement!==host)host.append(DRIVE_PANEL);
  document.getElementById('header-teleop').setAttribute('aria-expanded','false');
  DRIVE.visible=true;
  drivePaint();
  drivePoll();
};
window.siriusTeleopDetach=function(){
  driveDisable();
  faceTeleopHost=null;
  if(DRIVE_PANEL.parentElement!==DRIVE_ANCHOR.parentElement || DRIVE_PANEL.previousSibling!==DRIVE_ANCHOR)DRIVE_ANCHOR.after(DRIVE_PANEL);
  DRIVE_DRAWER.hidden=true;
  document.getElementById('drive-close').hidden=true;
  document.getElementById('header-teleop').setAttribute('aria-expanded','false');
  DRIVE.visible=false;
  drivePaint();
};

setInterval(async()=>{
  if(!DRIVE.enabled||DRIVE.stopping||DRIVE.heartbeatBusy)return;
  DRIVE.heartbeatBusy=true;
  try{await driveRequest('heartbeat');}catch(error){driveDisable(error.message);}
  finally{DRIVE.heartbeatBusy=false;}
},250);
setInterval(drivePoll,1500);
drivePaint();

// The splitter stops control before handling arrow keys or pointer drags.
(function initDriveResize(){
  const layout=document.getElementById('viz-layout'),splitter=document.getElementById('drive-splitter'),panel=document.getElementById('drive-panel');
  const key='sirius-viz-teleop-width';
  let preferred=null,drag=null;
  try{const saved=localStorage.getItem(key);if(saved!==null&&Number.isFinite(Number(saved)))preferred=Number(saved);}catch(error){}
  function bounds(){
    const sidebar=document.getElementById('viz-sidebar');
    const left=sidebar&&getComputedStyle(sidebar).display!=='none'?sidebar.getBoundingClientRect().width+14:0;
    return {min:220,max:Math.max(220,Math.min(520,layout.clientWidth-left-14-280))};
  }
  function apply(){
    if(matchMedia('(max-width:900px)').matches)return;
    const range=bounds();
    if(preferred===null)layout.style.removeProperty('--drive-width');
    else layout.style.setProperty('--drive-width',Math.max(range.min,Math.min(range.max,preferred))+'px');
    splitter.setAttribute('aria-valuemin',String(range.min));splitter.setAttribute('aria-valuemax',String(Math.round(range.max)));
    splitter.setAttribute('aria-valuenow',String(Math.round(panel.getBoundingClientRect().width)));
  }
  function save(){try{if(preferred===null)localStorage.removeItem(key);else localStorage.setItem(key,String(preferred));}catch(error){}}
  function finish(event){
    if(!drag||event&&event.pointerId!==drag.pointerId)return;
    drag=null;document.body.classList.remove('drive-resizing');save();
  }
  splitter.addEventListener('pointerdown',event=>{
    if(event.button!==0)return;
    driveDisable();drag={pointerId:event.pointerId,x:event.clientX,width:panel.getBoundingClientRect().width};
    splitter.setPointerCapture(event.pointerId);document.body.classList.add('drive-resizing');event.preventDefault();
  });
  splitter.addEventListener('pointermove',event=>{
    if(!drag||event.pointerId!==drag.pointerId)return;
    const range=bounds();preferred=Math.max(range.min,Math.min(range.max,drag.width+drag.x-event.clientX));apply();
  });
  splitter.addEventListener('pointerup',finish);splitter.addEventListener('pointercancel',finish);splitter.addEventListener('lostpointercapture',finish);
  splitter.addEventListener('dblclick',()=>{driveDisable();preferred=null;save();apply();});
  splitter.addEventListener('keydown',event=>{
    if(event.key!=='ArrowLeft'&&event.key!=='ArrowRight'&&event.key!=='Home')return;
    event.preventDefault();event.stopImmediatePropagation();driveDisable();
    if(event.key==='Home')preferred=null;
    else{const range=bounds();preferred=Math.max(range.min,Math.min(range.max,panel.getBoundingClientRect().width+(event.key==='ArrowLeft'?20:-20)));}
    save();apply();
  });
  new ResizeObserver(()=>{if(!drag)apply();}).observe(layout);
  new MutationObserver(apply).observe(layout,{attributes:true,attributeFilter:['class']});
  window.addEventListener('resize',()=>{if(drag)finish();apply();});window.addEventListener('blur',()=>finish());
  apply();
})();
