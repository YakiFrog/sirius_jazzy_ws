'use strict';
(()=>{
 function init(){
  const FACE_ICON='<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.8" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><circle cx="12" cy="12" r="8.5"/><circle cx="9" cy="10" r="1" fill="currentColor" stroke="none"/><circle cx="15" cy="10" r="1" fill="currentColor" stroke="none"/><path d="M8.7 14.1c1.8 1.7 4.8 1.7 6.6 0"/></svg>';
  const names={normal:'通常',happy:'笑顔',angry:'怒り',sad:'悲しい',surprised:'驚き',cat:'猫',wink:'ウインク',pien:'ぴえん',sleeping:'睡眠',battery:'バッテリー表示',failure:'故障',hurt:'痛がる'};
  const ACTION_PRESETS=[
   ['left','左を向く','左を向いて'],['right','右を向く','右を向いて'],
   ['forward','前進','前に進んで'],['back','後退','後ろに下がって'],
   ['turn','その場旋回','その場で旋回して'],['stop','停止','止まれ'],
   ['battery','バッテリー','バッテリー状況は'],['people','人数確認','周りに人が何人いる'],
   ['status','状態確認','ステータス状況は'],['intro','自己紹介','自己紹介して'],
   ['fast','はやく','はやくして'],['slow','ゆっくり','おそくして'],
   ['normal_speed','通常速度','普通の速度で']
  ];
  const card=document.createElement('section');card.className='panel face-card';card.setAttribute('aria-label','SiriusFace');
  card.innerHTML='<div class="face-card-heading"><span class="face-symbol" aria-hidden="true">'+FACE_ICON+'</span><div><h2>SiriusFace</h2><p id="face-card-summary">接続を確認中…</p></div><span id="face-card-light" class="face-light" aria-hidden="true"></span></div><div class="face-card-bottom"><span id="face-card-expression">表情 —</span><div class="face-card-actions"><button type="button" class="hbtn" id="face-panel-open">'+FACE_ICON+'<span>操作</span></button></div></div>';
  const screenButton=document.createElement('button');screenButton.type='button';screenButton.id='header-face';screenButton.className='appbar-icon';screenButton.title='NUCを顔画面に切り替え';screenButton.setAttribute('aria-label','NUCを顔画面に切り替え');screenButton.innerHTML='<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.7" aria-hidden="true"><rect x="3" y="4" width="18" height="16" rx="5"/><path d="M8 9v3m8-3v3m-8 3q4 3 8 0"/></svg>';document.querySelector('.top-status')?.prepend(screenButton);
  const presets=document.querySelector('.presets');if(!presets)return;
  const arrange=()=>presets.after(card);arrange();matchMedia('(min-width:821px)').addEventListener('change',arrange);
  const dialog=document.createElement('dialog');dialog.className='face-dialog';dialog.id='face-dialog';dialog.setAttribute('aria-labelledby','face-dialog-title');
  dialog.innerHTML=`<header class="face-dialog-heading"><div><p class="face-eyebrow">SIRIUS FACE / EAR</p><h2 id="face-dialog-title">顔の操作</h2></div><button type="button" id="face-close" class="face-close" aria-label="顔の操作を閉じる">×</button></header>
   <div class="face-widgets" data-device-pane="face">
   <section class="face-status-area"><h3>接続・画面</h3><strong id="face-status-text">接続を確認中…</strong><div class="face-indicators"><span id="face-api-state">API —</span><span id="face-window-state">画面 —</span><span id="face-speech-state">音声 —</span></div><p id="face-shortcut-name"></p><div class="face-power-actions face-window-actions" role="group" aria-label="SiriusFaceの起動と停止">
    <button type="button" id="face-launch" disabled>顔を起動</button>
    <button type="button" id="face-stop" disabled>顔を停止</button>
    <button type="button" id="face-restart" disabled>顔を再起動</button>
   </div><p class="face-feedback face-power-feedback" id="face-power-feedback" role="status" hidden></p>
   <div class="face-window-actions"><button type="button" id="face-focus">顔画面を表示</button><button type="button" id="face-launcher-focus">Launcher画面を表示</button><button type="button" id="face-refresh">状態を更新</button></div><p class="face-panel-note">NUCのモニター表示を切り替えます。顔画面の右上にマウスを寄せると戻るボタンが現れます。</p><p class="face-panel-note" id="face-switch-keys" hidden>NUCのキー：Ctrl + Alt + F で切り替え ／ Ctrl + Alt + W でLauncherへ</p></section>
   <section class="face-section face-expressions-section"><h3>表情・表示モード</h3><div id="face-expressions" class="face-expression-grid"></div><p class="face-panel-note">故障は表示演出です。「痛がる」は一時的な反応です。バッテリー表示はFace側の受信データを使い、未受信時は既定値になる場合があります。</p></section>
   <section class="face-section face-action-section"><h3>行動指示</h3><div class="face-action-mode" role="group" aria-label="行動指示の方式"><button type="button" data-action-mode="llm" aria-pressed="true">LLM経由</button><button type="button" data-action-mode="nav" aria-pressed="false">LLMなし（直接）</button></div><form class="face-action-form" id="face-action-form"><input id="face-action-text" maxlength="200" placeholder="例：前に進んで / 左を向いて / 座標(4,2)にいって" aria-label="行動指示"><button type="button" id="face-action-mic" aria-label="音声入力" aria-pressed="false" title="音声入力"><svg class="face-mic-start" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.8" stroke-linecap="round" aria-hidden="true"><rect x="9" y="3" width="6" height="12" rx="3"/><path d="M5 11v1a7 7 0 0 0 14 0v-1m-7 8v3m-3 0h6"/></svg><svg class="face-mic-stop" viewBox="0 0 24 24" fill="currentColor" aria-hidden="true"><rect x="6" y="6" width="12" height="12" rx="2"/></svg></button><button type="submit" id="face-action-send">送信</button></form><p class="face-action-feedback" id="face-voice-feedback" role="status"></p><div class="face-action-presets" id="face-action-presets"></div><p class="face-action-feedback" id="face-action-feedback" role="status" aria-live="polite"></p><p class="face-panel-note" id="face-action-note">LLM経由：自由な文章をLLMが解釈して行動します。</p></section>
   <section class="face-section face-gaze-section"><h3>視線</h3><div class="face-gaze-grid" id="face-gaze"></div></section>
   <section class="face-section face-message-section"><h3>字幕・読み上げ</h3><textarea id="face-message" aria-label="字幕・読み上げ" maxlength="140" rows="2" placeholder="伝えたい短いメッセージ（140文字まで）"></textarea><details class="face-voice-settings" id="face-voice-settings" open><summary>音声設定 <small>モデル・速度・ピッチ・抑揚・音量</small></summary><div class="face-voice-controls"><div class="face-voice-row face-voice-model-row"><label for="face-voice-model">モデル</label><select id="face-voice-model" aria-label="音声モデル"></select></div><div class="face-voice-row"><label for="face-voice-speed">速度</label><input type="range" id="face-voice-speed" min="0.5" max="2" step="0.05" value="1.05" aria-label="速度"><output id="face-voice-speed-value" for="face-voice-speed">1.05x</output></div><div class="face-voice-row"><label for="face-voice-pitch">ピッチ</label><input type="range" id="face-voice-pitch" min="-0.15" max="0.15" step="0.01" value="0" aria-label="ピッチ"><output id="face-voice-pitch-value" for="face-voice-pitch">0.00</output></div><div class="face-voice-row"><label for="face-voice-intonation">抑揚</label><input type="range" id="face-voice-intonation" min="0" max="2" step="0.05" value="1.3" aria-label="抑揚"><output id="face-voice-intonation-value" for="face-voice-intonation">1.30</output></div><div class="face-voice-row"><label for="face-voice-volume">音量</label><input type="range" id="face-voice-volume" min="0" max="2" step="0.05" value="1" aria-label="音量"><output id="face-voice-volume-value" for="face-voice-volume">1.00</output></div><div class="face-voice-actions"><button type="button" id="face-voice-reset">デフォルト</button><button type="button" id="face-speech-preview">▶ 試し読み</button></div></div></details><div class="face-text-actions"><button type="button" id="face-subtitle">字幕を3秒表示</button><button type="button" id="face-speak">読み上げ</button><button type="button" id="face-clear-text">字幕を消す</button></div><p class="face-panel-note">Shift + Enter：SiriusFaceで読み上げ ／ Ctrl/Cmd + Enter：この端末で試し読み</p><details class="face-speech-preset-panel" id="face-speech-preset-panel" open><summary><span>よく使うセリフ</span><small id="face-speech-preset-count"></small></summary><div class="face-speech-preset-head"><button type="button" id="face-speech-save">現在のセリフを登録</button></div><p class="face-panel-note face-speech-current-voice" id="face-speech-current-voice"></p><div id="face-speech-presets" class="face-speech-presets" aria-live="polite"></div><p id="face-speech-preset-feedback" class="face-preset-feedback" role="status"></p><p class="face-panel-note">登録時に現在のモデル・速度・ピッチ・抑揚・音量も保存します。一覧の▶は保存した音声設定で読み上げます。</p></details></section>
   <p class="face-feedback" id="face-feedback" role="status" aria-live="polite"></p><p class="face-panel-note">操作したときだけ、表情・視線・字幕を変更します。読み上げは現在の音声に割り込みます。</p>
   </div>`;
  document.body.append(dialog);
  const $=id=>document.getElementById(id);let state=null,busy=false,polling=false,lastPoll=0,actionMode='llm';
  let faceTeleopVisible=true,faceTeleopAttached=false;
  const faceTeleopSection=document.createElement('section');
  faceTeleopSection.className='face-section face-teleop-section';
  faceTeleopSection.dataset.widgetKey='teleop';
  faceTeleopSection.setAttribute('aria-label','テレオペ');
  faceTeleopSection.innerHTML='<div class="face-section-head"><h3>テレオペ</h3><button type="button" id="face-teleop-toggle" aria-expanded="true">隠す</button></div><div class="face-teleop-slot" id="face-teleop-slot"></div><p class="face-panel-note">顔の操作をしながら、その場で走行操作できます。顔画面を閉じるとテレオペは元の位置へ戻ります。</p>';
  dialog.querySelector('.face-widgets').prepend(faceTeleopSection);
  const faceTeleopSlot=$('face-teleop-slot');
  function syncFaceTeleop(){
   const attached=dialog.open&&faceTeleopVisible;
   if(attached&&!faceTeleopAttached&&typeof window.siriusTeleopAttach==='function'){
    window.siriusTeleopAttach(faceTeleopSlot);faceTeleopAttached=true;
   }else if(!attached&&faceTeleopAttached){
    if(typeof window.siriusTeleopDetach==='function')window.siriusTeleopDetach();
    faceTeleopAttached=false;
   }
   faceTeleopSlot.hidden=!faceTeleopVisible;
   const toggle=$('face-teleop-toggle');
   toggle.textContent=faceTeleopVisible?'隠す':'表示';
   toggle.setAttribute('aria-expanded',String(faceTeleopVisible));
  }
  $('face-teleop-toggle').onclick=()=>{faceTeleopVisible=!faceTeleopVisible;syncFaceTeleop();};
  let speechPresets=[],speechPresetBusy=false;
  let voiceInput=null,voiceStartTimer;
  const voiceDefaults={style_id:54,speed:1.05,pitch:0,intonation:1.3,volume:1};
  const voiceRanges={speed:[.5,2],pitch:[-.15,.15],intonation:[0,2],volume:[0,2]};
  let voiceModels=[];
  function normalizeClientVoice(value){
   const source=value&&typeof value==='object'?value:{};
   const result={...voiceDefaults};
   const styleId=Number(source.style_id??source.styleId);
   if(Number.isInteger(styleId)&&styleId>=0&&styleId<=1000000)result.style_id=styleId;
   for(const key of Object.keys(voiceRanges)){
    const number=Number(source[key]);
    if(Number.isFinite(number))result[key]=Math.min(voiceRanges[key][1],Math.max(voiceRanges[key][0],number));
   }
   return result;
  }
  let speechVoice=normalizeClientVoice(voiceDefaults);
  try{const saved=JSON.parse(localStorage.getItem('sirius-face-speech-voice')||'null');if(saved)speechVoice=normalizeClientVoice(saved);}catch(error){}
  const voiceInputs={speed:$('face-voice-speed'),pitch:$('face-voice-pitch'),intonation:$('face-voice-intonation'),volume:$('face-voice-volume')};
  const voiceOutputs={speed:$('face-voice-speed-value'),pitch:$('face-voice-pitch-value'),intonation:$('face-voice-intonation-value'),volume:$('face-voice-volume-value')};
  const voiceModelSelect=$('face-voice-model');
  function voiceModelLabel(model){return model.speaker+'（'+model.style+'）';}
  function voiceModelName(styleId){
   const model=voiceModels.find(item=>item.style_id===styleId);
   return model?voiceModelLabel(model):'モデル '+styleId;
  }
  function voiceSummary(value){
   const voice=normalizeClientVoice(value);
   return voiceModelName(voice.style_id)+' · 速度'+voice.speed.toFixed(2)+'x · ピッチ'+voice.pitch.toFixed(2)+' · 抑揚'+voice.intonation.toFixed(2)+' · 音量'+voice.volume.toFixed(2);
  }
  function fillVoiceModelOptions(select,selected){
   select.replaceChildren();
   if(!voiceModels.length){
    select.append(new Option('モデル '+selected,String(selected),true,true));
    return;
   }
   const groups=new Map();
   for(const model of voiceModels){
    if(!groups.has(model.speaker))groups.set(model.speaker,[]);
    groups.get(model.speaker).push(model);
   }
   for(const[speaker,models]of groups){
    const group=document.createElement('optgroup');group.label=speaker;
    for(const model of models)group.append(new Option(voiceModelLabel(model),String(model.style_id)));
    select.append(group);
   }
   select.value=String(selected);
   if(!select.value)select.append(new Option('モデル '+selected,String(selected),true,true));
  }
  function renderVoiceModels(){
   if(!voiceModelSelect)return;
   voiceModelSelect.replaceChildren();
   if(!voiceModels.length){
    const option=document.createElement('option');option.value='';option.textContent='モデル一覧を取得できません';voiceModelSelect.append(option);voiceModelSelect.disabled=true;return;
   }
   const groups=new Map();
   for(const model of voiceModels){
    if(!groups.has(model.speaker))groups.set(model.speaker,[]);
    groups.get(model.speaker).push(model);
   }
   for(const[speaker,models]of groups){
    const group=document.createElement('optgroup');group.label=speaker;
    for(const model of models){const option=document.createElement('option');option.value=String(model.style_id);option.textContent=voiceModelLabel(model);option.title=voiceModelLabel(model);group.append(option);}
    voiceModelSelect.append(group);
   }
   if(!voiceModels.some(model=>model.style_id===speechVoice.style_id)){
    const fallback=voiceModels.find(model=>model.style_id===voiceDefaults.style_id)||voiceModels[0];
    if(fallback)speechVoice.style_id=fallback.style_id;
   }
   voiceModelSelect.disabled=false;
  }
  async function loadVoiceModels(){
   try{
    const response=await fetch('/api/face/voice-models',{cache:'no-store',signal:AbortSignal.timeout(10000)});
    const data=await response.json();
    if(!response.ok)throw Error(data.error||'音声モデル一覧を取得できません');
    voiceModels=Array.isArray(data.models)?data.models:[];
    renderVoiceModels();
    paintVoice();
    renderSpeechPresets();
   }catch(error){
    voiceModels=[];
    renderVoiceModels();
    paintVoice();
    renderSpeechPresets();
    if(!(error.name==='AbortError'))message(error.message||'音声モデル一覧を取得できません',true);
   }
  }
  function paintVoice(){
   for(const key of Object.keys(voiceRanges)){
    if(voiceInputs[key])voiceInputs[key].value=String(speechVoice[key]);
    if(voiceOutputs[key])voiceOutputs[key].textContent=(key==='speed'?speechVoice[key].toFixed(2)+'x':speechVoice[key].toFixed(2));
   }
   if(voiceModelSelect&&voiceModels.some(model=>model.style_id===speechVoice.style_id))voiceModelSelect.value=String(speechVoice.style_id);
   const current=$('face-speech-current-voice');
   if(current)current.textContent='登録する音声: '+voiceSummary(speechVoice);
  }
  function setVoice(value,persist=true){
   speechVoice=normalizeClientVoice(value);
   paintVoice();
   if(persist){try{localStorage.setItem('sirius-face-speech-voice',JSON.stringify(speechVoice));}catch(error){}}
  }
  for(const key of Object.keys(voiceRanges)){
   if(voiceInputs[key])voiceInputs[key].oninput=()=>{
    speechVoice[key]=Number(voiceInputs[key].value);
    setVoice(speechVoice);
   };
  }
  if(voiceModelSelect)voiceModelSelect.onchange=()=>{
   speechVoice.style_id=Number(voiceModelSelect.value);
   setVoice(speechVoice);
  };
  if($('face-voice-reset'))$('face-voice-reset').onclick=()=>setVoice(voiceDefaults);
  paintVoice();
  let previewAudio=null,previewUrl=null;
  async function localPreview(text,voice=speechVoice){
   const value=String(text||'').trim();
   if(!value){message('メッセージを入力してください',true);return false;}
   const previewVoice=normalizeClientVoice(voice);
   try{
    const response=await fetch('/api/face/preview-audio',{
     method:'POST',headers:{'Content-Type':'application/json'},
     body:JSON.stringify({text:value,voice:previewVoice}),
     signal:AbortSignal.timeout(30000)
    });
    if(!response.ok){
     let detail='';
     try{const data=await response.json();detail=data.error||'';}catch(error){}
     throw Error(detail||'音声プレビューを生成できません');
    }
    const blob=await response.blob();
    if(previewAudio)previewAudio.pause();
    if(previewUrl)URL.revokeObjectURL(previewUrl);
    previewUrl=URL.createObjectURL(blob);
    previewAudio=new Audio(previewUrl);
    previewAudio.onerror=()=>message('この端末で音声を再生できません',true);
    await previewAudio.play();
    message('この端末で試し読みしています');
    return true;
   }catch(error){
    message(error.message||'この端末で試し読みできません',true);
    return false;
   }
  }
  function previewCurrent(){return localPreview($('face-message').value);}
  function initCollapse(section,key,title){
   if(!section||section.dataset.collapsible==='1')return;
   section.dataset.collapsible='1';section.dataset.widgetKey=key;
   const heading=[...section.children].find(child=>child.matches('h3,h4,label'));
   if(heading){if(!title)title=heading.textContent.trim();heading.remove();}
   if(!title)return;
   const body=document.createElement('div');body.className='face-collapse-body';body.id='face-collapse-'+key;
   for(const child of [...section.children])body.append(child);
   const head=document.createElement('div');head.className='face-section-head';
   const button=document.createElement('button');button.type='button';button.className='face-collapse-toggle';button.setAttribute('aria-expanded','true');button.setAttribute('aria-controls',body.id);
   const label=document.createElement('span');label.textContent=title;button.append(label);
   button.insertAdjacentHTML('beforeend','<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><path d="m6 9 6 6 6-6"/></svg>');
   head.append(button);
   if(section.parentElement?.classList.contains('face-widgets')){
     const handle=document.createElement('button');handle.type='button';handle.className='face-drag-handle';handle.title='ドラッグして移動';handle.setAttribute('aria-label',title+'をドラッグして移動');
     handle.innerHTML='<svg viewBox="0 0 10 18" fill="currentColor" aria-hidden="true"><circle cx="2.5" cy="3" r="1.25"/><circle cx="7.5" cy="3" r="1.25"/><circle cx="2.5" cy="9" r="1.25"/><circle cx="7.5" cy="9" r="1.25"/><circle cx="2.5" cy="15" r="1.25"/><circle cx="7.5" cy="15" r="1.25"/></svg>';
     let drag=null,autoScrollFrame=0;
     const moveTo=(x,y)=>{
       const target=document.elementFromPoint(x,y)?.closest('.face-widgets > .face-section, .face-widgets > .face-status-area');
       if(!target||target===section||target.parentElement!==section.parentElement)return;
       const rect=target.getBoundingClientRect();
       section.parentElement.insertBefore(section,y<rect.top+rect.height/2?target:target.nextSibling);
     };
     const autoScroll=()=>{
       autoScrollFrame=0;if(!drag||!drag.started)return;
       const dialogEl=document.getElementById('face-dialog');const rect=dialogEl.getBoundingClientRect();const edge=48;
       let delta=0;if(drag.y<rect.top+edge)delta=-12;else if(drag.y>rect.bottom-edge)delta=12;
       if(delta){dialogEl.scrollTop+=delta;moveTo(drag.x,drag.y);}
       autoScrollFrame=requestAnimationFrame(autoScroll);
     };
     handle.addEventListener('pointerdown',event=>{if(event.pointerType==='mouse'&&event.button!==0)return;event.preventDefault();event.stopPropagation();drag={id:event.pointerId,section,startX:event.clientX,startY:event.clientY,x:event.clientX,y:event.clientY,started:false};handle.setPointerCapture(event.pointerId);});
     handle.addEventListener('pointermove',event=>{
       if(!drag||event.pointerId!==drag.id)return;
       if(!drag.started&&Math.hypot(event.clientX-drag.startX,event.clientY-drag.startY)<7){drag.x=event.clientX;drag.y=event.clientY;return;}
       drag.x=event.clientX;drag.y=event.clientY;
       if(!drag.started){drag.started=true;section.classList.add('face-dragging');document.body.classList.add('face-dragging-active');}
       moveTo(event.clientX,event.clientY);
       if(!autoScrollFrame)autoScrollFrame=requestAnimationFrame(autoScroll);
     });
     const finish=event=>{
       if(!drag||(event&&event.pointerId!==drag.id))return;
       const started=drag.started;drag=null;if(autoScrollFrame){cancelAnimationFrame(autoScrollFrame);autoScrollFrame=0;}section.classList.remove('face-dragging');document.body.classList.remove('face-dragging-active');
       if(event&&handle.hasPointerCapture(event.pointerId))handle.releasePointerCapture(event.pointerId);
       if(started)saveWidgetOrder();
     };
     handle.addEventListener('pointerup',finish);handle.addEventListener('pointercancel',finish);handle.addEventListener('lostpointercapture',finish);
     head.append(handle);
   }
   section.prepend(head);section.append(body);
   let open=true;try{open=localStorage.getItem('sirius-face-collapse-'+key)!=='0';}catch(error){}
   function apply(){button.setAttribute('aria-expanded',String(open));body.hidden=!open;}
   button.onclick=()=>{open=!open;apply();if(!open&&key==='action')cancelVoiceInput();try{localStorage.setItem('sirius-face-collapse-'+key,open?'1':'0');}catch(error){}};
   apply();
  }
  function saveWidgetOrder(){
   const container=document.querySelector('.face-widgets');if(!container)return;
   const order=[...container.children].filter(el=>el.dataset.widgetKey).map(el=>el.dataset.widgetKey);
   try{localStorage.setItem('sirius-face-widget-order',JSON.stringify(order));}catch(error){}
  }
  function restoreWidgetOrder(){
   const container=document.querySelector('.face-widgets');if(!container)return;
   let order=[];try{order=JSON.parse(localStorage.getItem('sirius-face-widget-order')||'[]');}catch(error){}
   if(!Array.isArray(order)||!order.length)return;
   const byKey=new Map([...container.children].filter(el=>el.dataset.widgetKey).map(el=>[el.dataset.widgetKey,el]));
   const sorted=order.map(key=>byKey.get(key)).filter(Boolean);
   const fixed=[...container.children].filter(el=>!el.dataset.widgetKey);
   const remaining=[...byKey.values()].filter(el=>!sorted.includes(el));
   container.append(...sorted,...remaining,...fixed);
  }
  window.siriusFaceCollapse=initCollapse;
  function message(text,bad=false,id='face-feedback'){
   const feedback=$(id);feedback.textContent=text;feedback.classList.toggle('error',bad);
   if(id==='face-power-feedback')feedback.hidden=!text;
  }
  function actionFeedback(text,bad=false){const el=$('face-action-feedback');if(!el)return;el.textContent=text;el.classList.toggle('error',bad);}
  function speechPresetFeedback(text,bad=false){const el=$('face-speech-preset-feedback');if(!el)return;el.textContent=text;el.classList.toggle('error',bad);}
  function paintSpeechPresetSave(){const button=$('face-speech-save');if(button)button.disabled=speechPresetBusy||!$('face-message').value.trim();}
  function renderSpeechPresets(){
   const list=$('face-speech-presets');if(!list)return;list.replaceChildren();
   const count=$('face-speech-preset-count');if(count)count.textContent=speechPresets.length?speechPresets.length+'件':'0件';
   if(!speechPresets.length){const empty=document.createElement('p');empty.className='face-speech-preset-empty';empty.textContent='保存したセリフはありません';list.append(empty);return;}
   for(const preset of speechPresets){
    const row=document.createElement('div');row.className='face-speech-preset';
    const summary=voiceSummary(preset.voice);
    const label=document.createElement('span');label.className='face-speech-preset-text';label.tabIndex=0;label.title=preset.text+'\n'+summary;label.setAttribute('aria-label',preset.text+'、'+summary);const labelText=document.createElement('span');labelText.className='face-speech-preset-copy';labelText.textContent=preset.text;const labelVoice=document.createElement('small');labelVoice.className='face-speech-preset-voice';labelVoice.textContent=summary;label.append(labelText,labelVoice);
    const play=document.createElement('button');play.type='button';play.className='face-speech-preset-play';play.textContent='▶';play.title='SiriusFaceで読み上げ';play.setAttribute('aria-label','「'+preset.text+'」をSiriusFaceで読み上げ');play.onclick=()=>{const voice=normalizeClientVoice(preset.voice);setVoice(voice);$('face-message').value=preset.text;paintSpeechPresetSave();if(!state?.connected||!state?.speech_ready){speechPresetFeedback('SiriusFaceの音声APIに接続していません',true);return;}send('speak',{text:preset.text,voice},'SiriusFaceで読み上げています');};
    const edit=document.createElement('button');edit.type='button';edit.className='face-speech-preset-edit-button';edit.textContent='✎';edit.title='このセリフを編集';edit.setAttribute('aria-label','「'+preset.text+'」を編集');edit.onclick=()=>beginSpeechPresetEdit(preset,row);
    const remove=document.createElement('button');remove.type='button';remove.className='face-speech-preset-remove';remove.textContent='×';remove.title='このセリフプリセットを削除';remove.setAttribute('aria-label','「'+preset.text+'」を削除');remove.onclick=()=>deleteSpeechPreset(preset);
    row.append(label,play,edit,remove);list.append(row);
   }
  }
  async function loadSpeechPresets(){
   try{const response=await fetch('/api/face/speech-presets',{cache:'no-store',signal:AbortSignal.timeout(5000)});const data=await response.json();if(!response.ok)throw Error(data.error==='auth'?'Launcherへのログインが必要です':data.error||'セリフプリセットを取得できません');speechPresets=Array.isArray(data.presets)?data.presets:[];renderSpeechPresets();}
   catch(error){if(error.name!=='AbortError')speechPresetFeedback('セリフプリセットを取得できません: '+error.message,true);}
  }
  async function saveSpeechPreset(){
   if(speechPresetBusy)return;const text=$('face-message').value.trim();if(!text){speechPresetFeedback('保存するセリフを入力してください',true);$('face-message').focus();return;}
   speechPresetBusy=true;paintSpeechPresetSave();speechPresetFeedback('保存中…');
   try{const response=await fetch('/api/face/speech-presets',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({text,voice:speechVoice}),signal:AbortSignal.timeout(8000)});const data=await response.json();if(!response.ok)throw Error(data.error||'セリフプリセットを保存できません');speechPresets=Array.isArray(data.presets)?data.presets:[];renderSpeechPresets();speechPresetFeedback('セリフと音声設定を保存しました');}
   catch(error){speechPresetFeedback(error.message,true);}
   finally{speechPresetBusy=false;paintSpeechPresetSave();}
  }
  function buildPresetVoiceEditor(value){
   const voice=normalizeClientVoice(value);
   const wrap=document.createElement('div');wrap.className='face-speech-preset-voice-editor';
   const modelRow=document.createElement('label');modelRow.className='face-speech-preset-voice-row';
   modelRow.append(document.createTextNode('モデル'));
   const model=document.createElement('select');model.setAttribute('aria-label','このセリフの音声モデル');
   fillVoiceModelOptions(model,voice.style_id);
   model.onchange=()=>{voice.style_id=Number(model.value);};
   modelRow.append(model);wrap.append(modelRow);
   const labels={speed:'速度',pitch:'ピッチ',intonation:'抑揚',volume:'音量'};
   for(const key of Object.keys(voiceRanges)){
    const row=document.createElement('label');row.className='face-speech-preset-voice-row';
    row.append(document.createTextNode(labels[key]));
    const input=document.createElement('input');input.type='range';input.min=String(voiceRanges[key][0]);input.max=String(voiceRanges[key][1]);input.step=key==='pitch'?'0.01':'0.05';input.value=String(voice[key]);input.setAttribute('aria-label','このセリフの'+labels[key]);
    const output=document.createElement('output');output.textContent=key==='speed'?voice[key].toFixed(2)+'x':voice[key].toFixed(2);
    input.oninput=()=>{voice[key]=Number(input.value);output.textContent=key==='speed'?voice[key].toFixed(2)+'x':voice[key].toFixed(2);};
    row.append(input,output);wrap.append(row);
   }
   return {element:wrap,voice};
  }
  function beginSpeechPresetEdit(preset,row){
   if(speechPresetBusy)return;
   row.classList.add('editing');row.replaceChildren();
   const voiceEditor=buildPresetVoiceEditor(preset.voice);
   const form=document.createElement('form');form.className='face-speech-preset-editor';
   const input=document.createElement('input');input.type='text';input.maxLength=140;input.value=preset.text;input.setAttribute('aria-label','セリフを編集');
   const save=document.createElement('button');save.type='submit';save.className='face-speech-preset-save';save.textContent='保存';
   const cancel=document.createElement('button');cancel.type='button';cancel.className='face-speech-preset-cancel';cancel.textContent='取消';cancel.onclick=()=>renderSpeechPresets();
   form.append(input,voiceEditor.element,save,cancel);row.append(form);input.focus();input.select();
   form.onsubmit=async event=>{
    event.preventDefault();if(speechPresetBusy)return;const text=input.value.trim();if(!text){speechPresetFeedback('セリフを入力してください',true);input.focus();return;}
    speechPresetBusy=true;speechPresetFeedback('保存中…');save.disabled=cancel.disabled=true;
    try{const response=await fetch('/api/face/speech-presets/'+encodeURIComponent(preset.id),{method:'PUT',headers:{'Content-Type':'application/json'},body:JSON.stringify({text,voice:voiceEditor.voice}),signal:AbortSignal.timeout(8000)});const data=await response.json();if(!response.ok)throw Error(data.error||'セリフプリセットを更新できません');speechPresets=Array.isArray(data.presets)?data.presets:[];renderSpeechPresets();speechPresetFeedback('セリフと音声設定を更新しました');}
    catch(error){speechPresetFeedback(error.message,true);save.disabled=cancel.disabled=false;input.focus();}
    finally{speechPresetBusy=false;paintSpeechPresetSave();}
   };
  }
  async function deleteSpeechPreset(preset){
   if(speechPresetBusy||!confirm('「'+preset.text+'」をセリフプリセットから削除しますか？'))return;
   speechPresetBusy=true;paintSpeechPresetSave();speechPresetFeedback('削除中…');
   try{const response=await fetch('/api/face/speech-presets/'+encodeURIComponent(preset.id),{method:'DELETE',signal:AbortSignal.timeout(8000)});const data=await response.json();if(!response.ok)throw Error(data.error||'セリフプリセットを削除できません');speechPresets=Array.isArray(data.presets)?data.presets:[];renderSpeechPresets();speechPresetFeedback('セリフプリセットを削除しました');}
   catch(error){speechPresetFeedback(error.message,true);}
   finally{speechPresetBusy=false;paintSpeechPresetSave();}
  }
  function paintActionMode(){
   const ready=Boolean(state?.connected&&state.speech_ready);
   for(const button of dialog.querySelectorAll('[data-action-mode]')){
    button.setAttribute('aria-pressed',String(button.dataset.actionMode===actionMode));
    button.disabled=busy;
   }
   const input=$('face-action-text'),mic=$('face-action-mic'),listening=Boolean(voiceInput);
   input.disabled=busy;
   input.readOnly=listening;
   mic.disabled=busy;
   mic.setAttribute('aria-pressed',String(listening));
   mic.title=listening?'音声入力を停止':'音声入力';
   $('face-action-send').disabled=busy||!ready||listening;
   for(const button of dialog.querySelectorAll('[data-action-preset]'))button.disabled=busy||!ready||listening;
   $('face-action-note').textContent=!ready?'SiriusFaceの指示APIへ接続すると送信できます。':
    actionMode==='nav'?'LLMなし（直接）：ナビゲーション側の指示パーサーへ送ります。':'LLM経由：自由な文章をLLMが解釈して行動します。';
  }
  function voiceFeedback(text,error=false){
   const feedback=$('face-voice-feedback');
   feedback.textContent=text;
   feedback.classList.toggle('error',error);
  }
  function finishVoiceInput(){
   clearTimeout(voiceStartTimer);
   voiceInput=null;
   paintActionMode();
  }
  function cancelVoiceInput(){
   const recognition=voiceInput;
   if(!recognition)return;
   finishVoiceInput();
   try{recognition.abort();}catch(error){}
   voiceFeedback('');
  }
  function toggleVoiceInput(){
   if(busy)return;
   if(voiceInput){
    try{voiceInput.stop();voiceFeedback('認識結果を確定中…');}
    catch(error){cancelVoiceInput();}
    return;
   }
   const Recognition=window.SpeechRecognition||window.webkitSpeechRecognition;
   const input=$('face-action-text');
   const keyboardHint='キーボードの音声入力（マイク）も使えます。';
   if(!window.isSecureContext||!Recognition){
    input.focus();
    voiceFeedback(!window.isSecureContext?'ブラウザの音声入力はHTTPSで使えます。'+keyboardHint:
     'このブラウザではマイクボタンを使えません。'+keyboardHint,true);
    return;
   }
   try{
    const recognition=new Recognition();
    recognition.lang='ja-JP';
    recognition.continuous=false;
    recognition.interimResults=true;
    let finalText='';
    recognition.onstart=()=>{
     if(voiceInput!==recognition)return;
     clearTimeout(voiceStartTimer);
     voiceFeedback('聞き取り中…');
    };
    recognition.onresult=event=>{
     if(voiceInput!==recognition)return;
     const results=Array.from(event.results);
     finalText=results.filter(result=>result.isFinal).map(result=>result[0].transcript).join('').trim();
     const preview=results.map(result=>result[0].transcript).join('').trim();
     if(preview)voiceFeedback('認識中：'+preview.slice(0,input.maxLength));
    };
    recognition.onerror=event=>{
     if(voiceInput!==recognition)return;
     finishVoiceInput();
     const errors={
      'not-allowed':'マイクへのアクセスを許可してください。',
      'service-not-allowed':'このブラウザでは音声認識を利用できません。',
      'audio-capture':'使えるマイクが見つかりません。',
      'no-speech':'音声を聞き取れませんでした。もう一度お試しください。',
      'network':'音声認識サービスに接続できませんでした。',
     };
     voiceFeedback((errors[event.error]||'音声認識を完了できませんでした。')+keyboardHint,true);
    };
    recognition.onend=()=>{
     if(voiceInput!==recognition)return;
     finishVoiceInput();
     if(!dialog.open||document.hidden)return;
     if(finalText){
      input.value=finalText.slice(0,input.maxLength);
      voiceFeedback('入力しました。内容を確認して送信してください。');
     }else voiceFeedback('音声を聞き取れませんでした。'+keyboardHint,true);
    };
    voiceInput=recognition;
    paintActionMode();
    voiceFeedback('マイクを準備中…');
    voiceStartTimer=setTimeout(()=>{
     if(voiceInput!==recognition)return;
     cancelVoiceInput();
     voiceFeedback('マイクを開始できませんでした。'+keyboardHint,true);
    },15000);
    recognition.start();
   }catch(error){
    cancelVoiceInput();
    input.focus();
    voiceFeedback('マイクを開始できませんでした。'+keyboardHint,true);
   }
  }
  function paint(){if(!state)return;window.siriusFaceState=state;window.dispatchEvent(new CustomEvent('sirius:face-state',{detail:state}));const s=state,summary=s.connected?'接続済み':s.error?'接続を確認できません':s.starting?'起動中…':s.running?'起動中・API待ち':'未起動';
   $('face-card-summary').textContent=summary;$('face-status-text').textContent=s.error||summary;$('face-card-light').classList.toggle('connected',s.connected);
   $('face-card-expression').textContent='表情 '+(s.connected?(names[s.expression]||s.expression||'—'):'—');
   for(const[id,on,label]of[['face-api-state',s.connected,'API'],['face-window-state',s.window_visible,'画面'],['face-speech-state',s.speech_ready,'音声']]){const el=$(id);el.textContent=label+' '+(on?'接続可':'未確認');el.classList.toggle('ready',on);}
   $('face-shortcut-name').textContent=s.shortcut_available?'デスクトップの「'+s.shortcut_name+'」を使用':'この端末には顔の起動ショートカットがありません';
   const canManage=!busy&&s.shortcut_available;
   $('face-launch').disabled=!canManage||s.running||s.starting;
   $('face-stop').disabled=!canManage||!s.running;
   $('face-restart').disabled=!canManage||(s.starting&&!s.running);
   $('face-focus').disabled=busy||!s.window_visible;screenButton.disabled=busy||!s.window_visible;$('face-launcher-focus').disabled=busy||!s.launcher_visible;$('face-switch-keys').hidden=!s.switch_shortcuts;$('face-refresh').disabled=busy||polling;
   for(const b of $('face-expressions').children){b.disabled=busy||!s.connected;b.setAttribute('aria-pressed',String(s.connected&&b.dataset.expression===s.expression));}
   for(const b of $('face-gaze').children)b.disabled=busy||!s.connected||!s.window_visible;
   $('face-subtitle').disabled=busy||!s.connected;$('face-clear-text').disabled=busy||!s.connected;$('face-speak').disabled=busy||!s.connected||!s.speech_ready;
   paintActionMode();
  }
  async function poll(force=false){if(polling||busy||document.hidden)return;if(!force&&Date.now()-lastPoll<2500)return;polling=true;
   try{const response=await fetch('/api/face/status',{cache:'no-store',signal:AbortSignal.timeout(6500)});const data=await response.json();if(!response.ok)throw Error(data.error==='auth'?'Launcherへのログインが必要です':data.error||'状態を取得できません');state=data;lastPoll=Date.now();}
   catch(error){state={...(state||{}),connected:false,speech_ready:false,error:'Faceの状態を取得できません'};if(dialog.open)message(error.message,true);}
   finally{polling=false;paint();}
  }
  async function send(action,extra={},successMessage=null,onError=null){
   if(busy)return false;
   if(['focus','focus_launcher'].includes(action)&&typeof DRIVE!=='undefined'&&DRIVE.enabled)driveDisable();
    const pending={launch:'起動中…',stop:'停止中…',restart:'再起動中…'}[action];
    const feedback=pending?'face-power-feedback':'face-feedback';
    const timeout=action==='speak'?30000:pending?16000:8000;
    busy=true;message(pending||'送信中…',false,feedback);paint();
    try{
     const response=await fetch('/api/face/action',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({action,...extra}),signal:AbortSignal.timeout(timeout)});
    const result=await response.json();
    if(!response.ok||result.error)throw Error(result.error==='auth'?'Launcherへのログインが必要です':result.error||'操作できませんでした');
    const done=result.already_running?'顔はすでに起動しています':result.stopped?'顔を停止しました':
     result.starting?(action==='restart'?'顔の再起動を開始しました':'顔の起動を開始しました'):'送信しました';
    message(successMessage||done,false,feedback);return true;
   }catch(error){
    message(error.message,true,feedback);if(onError)onError(error.message);if(!dialog.open)dialog.showModal();return false;
   }finally{busy=false;paint();await poll(true);}
  }
  async function sendInstruction(mode,text){const value=String(text||'').trim();if(!value){message('行動指示を入力してください',true);actionFeedback('行動指示を入力してください',true);$('face-action-text').focus();return false;}const label=mode==='nav'?'ナビ指示（LLMなし）':'LLM指示';const done=label+'を送信しました：'+value;actionFeedback('送信中…');const ok=await send('instruction',{mode,text:value},done,error=>actionFeedback(error,true));if(ok){actionFeedback(done);$('face-action-text').value='';}return ok;}
  function setActionMode(mode){actionMode=mode==='nav'?'nav':'llm';try{localStorage.setItem('sirius-face-action-mode',actionMode);}catch(error){}paintActionMode();}
  for(const[key,label]of Object.entries(names)){const b=document.createElement('button');b.type='button';b.textContent=label;b.dataset.expression=key;b.onclick=()=>send('expression',{expression:key});$('face-expressions').append(b);}
  for(const[key,label]of [['up','↑'],['left','←'],['center','中央'],['right','→'],['down','↓']]){const b=document.createElement('button');b.type='button';b.textContent=label;b.dataset.direction=key;b.setAttribute('aria-label','視線を'+({up:'上',left:'左',center:'中央',right:'右',down:'下'}[key])+'へ');b.onclick=()=>send('gaze',{direction:key});$('face-gaze').append(b);}
  $('face-panel-open').onclick=()=>{if(typeof DRIVE!=='undefined'&&DRIVE.enabled)driveDisable();dialog.showModal();syncFaceTeleop();$('face-close').focus();poll(true);};$('face-close').onclick=()=>dialog.close();
  dialog.addEventListener('click',e=>{if(e.target!==dialog)return;const r=dialog.getBoundingClientRect();if(e.clientX<r.left||e.clientX>r.right||e.clientY<r.top||e.clientY>r.bottom)dialog.close();});
  screenButton.onclick=()=>send('focus');$('face-launcher-focus').onclick=()=>send('focus_launcher');$('face-launch').onclick=()=>send('launch');$('face-focus').onclick=()=>send('focus');$('face-refresh').onclick=()=>poll(true);
  $('face-stop').onclick=()=>{if(confirm('SiriusFaceを停止しますか？'))send('stop');};
  $('face-restart').onclick=()=>{if(confirm('SiriusFaceを再起動しますか？'))send('restart');};
  const textAction=action=>{const text=$('face-message').value.trim();if(!text){message('メッセージを入力してください',true);$('face-message').focus();return;}if(action==='speak'&&/[\[\]]/.test(text)){message('読み上げには制御タグを使えません',true);return;}const extra={text};if(action==='speak')extra.voice=speechVoice;send(action,extra);};
  $('face-subtitle').onclick=()=>textAction('subtitle');$('face-speak').onclick=()=>textAction('speak');$('face-clear-text').onclick=()=>send('clear_text');
  $('face-speech-preview').onclick=()=>previewCurrent();
  $('face-speech-save').onclick=()=>saveSpeechPreset();
  $('face-message').addEventListener('input',paintSpeechPresetSave);
  $('face-message').addEventListener('keydown',event=>{
   if(event.key!=='Enter'||event.isComposing||event.keyCode===229)return;
   if(event.ctrlKey||event.metaKey){
    event.preventDefault();
    if(!event.repeat)previewCurrent();
    return;
   }
   if(!event.shiftKey)return;
   event.preventDefault();
   if(event.repeat)return;
   if(!state?.connected||!state?.speech_ready){message('SiriusFaceの音声APIに接続していません',true);return;}
   textAction('speak');
  });
  function initSpeechPanels(){
   for(const [id,key] of [['face-voice-settings','sirius-face-voice-open'],['face-speech-preset-panel','sirius-face-preset-open']]){
    const panel=$(id);if(!panel)continue;
    try{const saved=localStorage.getItem(key);if(saved==='0')panel.open=false;else if(saved==='1')panel.open=true;}catch(error){}
    panel.addEventListener('toggle',()=>{try{localStorage.setItem(key,panel.open?'1':'0');}catch(error){}});
   }
  }
  initSpeechPanels();
  paintSpeechPresetSave();
  paintVoice();
  loadVoiceModels();
  loadSpeechPresets();
  for(const[key,label,instruction]of ACTION_PRESETS){const b=document.createElement('button');b.type='button';b.className='face-action-preset';b.dataset.actionPreset=key;b.textContent=label;b.title=instruction;b.onclick=()=>sendInstruction(actionMode,instruction);$('face-action-presets').append(b);}
  for(const b of document.querySelectorAll('[data-action-mode]'))b.onclick=()=>setActionMode(b.dataset.actionMode);
  $('face-action-mic').onclick=toggleVoiceInput;
  $('face-action-form').onsubmit=e=>{e.preventDefault();if(!$('face-action-send').disabled)sendInstruction(actionMode,$('face-action-text').value);};
  dialog.addEventListener('close',()=>{cancelVoiceInput();syncFaceTeleop();});
  document.addEventListener('visibilitychange',()=>{if(document.hidden)cancelVoiceInput();});
  window.addEventListener('pagehide',cancelVoiceInput);
  initCollapse(document.querySelector('.face-status-area'),'status','接続・画面');
  initCollapse(document.querySelector('.face-expressions-section'),'expressions','表情・表示モード');
  initCollapse(document.querySelector('.face-action-section'),'action','行動指示');
  initCollapse(document.querySelector('.face-gaze-section'),'gaze','視線');
  initCollapse(document.querySelector('.face-message-section'),'message','字幕・読み上げ');
  restoreWidgetOrder();
  // Share the header's live snapshot instead of making a second capture request.
  const facePreview=document.createElement('section');facePreview.className='face-live-preview';facePreview.setAttribute('aria-label','現在の顔表示');
  facePreview.innerHTML='<div class="face-live-heading"><strong>現在の顔</strong><span>画面プレビュー</span></div><div class="face-live-frame"><img id="face-live-image" alt="現在のSiriusFace画面" hidden><div id="face-live-empty">顔画面を取得できません<br><small>顔の起動状態と接続を確認してください</small></div></div>';
  dialog.querySelector('.face-widgets').prepend(facePreview);
  const previewSource=$('mission-face-image'),previewImage=$('face-live-image'),previewEmpty=$('face-live-empty');
  function syncFacePreview(){const visible=dialog.open&&!document.hidden&&previewSource&&!previewSource.hidden&&previewSource.getAttribute('src');if(visible){const src=previewSource.getAttribute('src');if(previewImage.getAttribute('src')!==src)previewImage.src=src;previewImage.hidden=false;previewEmpty.hidden=true;}else{previewImage.hidden=true;previewImage.removeAttribute('src');previewEmpty.hidden=false;}}
  if(previewSource)new MutationObserver(syncFacePreview).observe(previewSource,{attributes:true,attributeFilter:['src','hidden']});
  dialog.addEventListener('close',syncFacePreview);document.addEventListener('visibilitychange',syncFacePreview);
  $('face-panel-open').addEventListener('click',syncFacePreview);
  dialog.addEventListener('keydown',e=>{if(!e.target.closest('#drive-panel'))e.stopPropagation();});state={connected:false,running:false,window_visible:false,shortcut_available:false,starting:false};paint();document.addEventListener('visibilitychange',()=>{if(!document.hidden)poll(true);});poll();setInterval(()=>poll(),3000);
  function initSpeechSettingsCard(){
   const grid=document.querySelector('#page-settings .settings-grid');
   if(!grid||document.getElementById('face-speech-settings-card'))return;
   const card=document.createElement('article');card.id='face-speech-settings-card';card.className='surface settings-card';
   card.innerHTML='<div class="section-heading"><h2>Siriusの音声</h2></div>'+
    '<label class="setting-row"><span><b>走行モード変更時に読み上げる</b><small>SiriusFaceの音声APIが接続されている必要があります。設定はLauncher側に保存します。</small></span><input id="face-speech-enabled" type="checkbox"></label>'+
    '<div class="setting-row"><span><b>音声テスト</b><small id="face-speech-settings-feedback">Siriusに短いテスト文を読み上げさせます。</small></span><button class="hbtn" type="button" id="face-speech-test">テスト読み上げ</button></div>';
   grid.append(card);
   const enabled=$('face-speech-enabled'),test=$('face-speech-test'),feedback=$('face-speech-settings-feedback');
   const setFeedback=(text,bad=false)=>{feedback.textContent=text;feedback.style.color=bad?'var(--red)':'';};
   async function load(){
    try{const response=await fetch('/api/face/speech-settings',{cache:'no-store',signal:AbortSignal.timeout(5000)});const data=await response.json();if(!response.ok)throw Error(data.error==='auth'?'Launcherへのログインが必要です':data.error||'設定を取得できません');enabled.checked=Boolean(data.enabled);}
    catch(error){setFeedback(error.message,true);}
   }
   async function save(){
    enabled.disabled=true;
    try{const response=await fetch('/api/face/speech-settings',{method:'PATCH',headers:{'Content-Type':'application/json'},body:JSON.stringify({enabled:enabled.checked}),signal:AbortSignal.timeout(5000)});const data=await response.json();if(!response.ok)throw Error(data.error||'設定を保存できません');setFeedback(enabled.checked?'走行モード変更時に読み上げます。':'音声通知をオフにしました。');}
    catch(error){setFeedback(error.message,true);}
    finally{enabled.disabled=false;}
   }
   async function testSpeech(){
    test.disabled=true;setFeedback('読み上げています…');
    try{const response=await fetch('/api/face/action',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({action:'speak',text:'音声テストです。シリウスは正常に喋れます。'}),signal:AbortSignal.timeout(8000)});const data=await response.json();if(!response.ok||data.error)throw Error(data.error||'読み上げできません');setFeedback('テスト読み上げを送信しました。');}
    catch(error){setFeedback(error.message,true);}
    finally{test.disabled=false;}
   }
   enabled.onchange=save;test.onclick=testSpeech;load();
  }
  initSpeechSettingsCard();
 }
 if(document.readyState==='loading')document.addEventListener('DOMContentLoaded',init);else init();
})();
