'use strict';
(function(){
  if(document.getElementById('battery-toggle'))return;
  const host=document.querySelector('.top-status');if(!host)return;
  const style=document.createElement('link');style.rel='stylesheet';style.href='/static/battery.css?v=20261206-dc-output';document.head.append(style);
  const toggle=document.createElement('button');toggle.id='battery-toggle';toggle.className='battery-chip';toggle.type='button';
  toggle.innerHTML='<svg viewBox="0 0 25 20" fill="none" aria-hidden="true"><rect x="1" y="4" width="20" height="12" rx="3" stroke="currentColor" stroke-width="1.5"/><path d="M24 8v4" stroke="currentColor" stroke-width="2" stroke-linecap="round"/><rect id="battery-level" x="4" y="7" width="0" height="6" rx="1" fill="currentColor"/><path class="battery-charge-symbol" d="M12.5 5.3 6.9 10.9h3.7l-1 3.8 5.6-5.6h-3.7z" fill="currentColor"/></svg><span class="battery-chip-label">バッテリー</span><span class="battery-chip-reading"><b id="battery-chip-value">—</b><small id="battery-chip-runtime" hidden></small></span><span id="battery-chip-status">未取得</span>';
  const clock=document.getElementById('clock');if(clock&&clock.parentNode===host)host.insertBefore(toggle,clock);else host.append(toggle);
  const stopStyle=document.createElement('link');stopStyle.rel='stylesheet';stopStyle.href='/static/emergency-stop.css';document.head.append(stopStyle);
  const stopToggle=document.createElement('button');stopToggle.id='emergency-stop-toggle';stopToggle.type='button';stopToggle.className='emergency-stop-chip';stopToggle.dataset.state='unknown';
  stopToggle.innerHTML='<svg viewBox="0 0 24 24" fill="none" aria-hidden="true"><path d="M8 2h8l6 6v8l-6 6H8l-6-6V8z" stroke="currentColor" stroke-width="1.8"/><path d="M12 7v6m0 4v.1" stroke="currentColor" stroke-width="2.5" stroke-linecap="round"/></svg><span><small>非常停止</small><strong id="emergency-stop-summary" aria-live="polite">未確認</strong></span>';
  const power=document.createElement('div');power.className='power-status';toggle.before(power);power.append(toggle,stopToggle);
  const stopDialog=document.createElement('dialog');stopDialog.id='emergency-stop-dialog';stopDialog.className='emergency-stop-dialog';stopDialog.setAttribute('aria-labelledby','emergency-stop-title');
  stopDialog.innerHTML=`<div class="emergency-stop-heading"><h2 id="emergency-stop-title">非常停止の状態</h2><button id="emergency-stop-close" type="button">閉じる</button></div>
    <div class="emergency-stop-cards">
      <section id="emergency-stop-physical-card"><h3>物理ボタン</h3><strong id="emergency-stop-physical">未確認</strong><p id="emergency-stop-voltage">駆動電圧：未取得</p><small>駆動電圧からの推定</small></section>
      <section id="emergency-stop-electronic-card"><h3>電子非常停止</h3><strong id="emergency-stop-electronic">未確認</strong><p>ドライバの電子停止状態（物理停止とは独立）</p></section>
    </div><div class="emergency-stop-actions"><button type="button" id="emergency-stop-on">電子停止 ON</button><button type="button" id="emergency-stop-off" disabled>電子停止 OFF（解除）</button></div>
    <p id="emergency-stop-command-status" role="status"></p><p id="emergency-stop-age" class="emergency-stop-age">受信待ち</p>
    <p class="emergency-stop-note">物理ボタンは8V以下で押下を推定し、11V以上で未検出に戻します。押してから電圧が下がるまで表示が遅れます。「未検出」はボタン解除や走行可能を保証しません。ここで操作できるのは電子非常停止です。電子OFFでも物理停止・駆動保護中は動きません。</p>`;
  document.body.append(stopDialog);stopToggle.onclick=()=>{stopDialog.showModal();document.getElementById('emergency-stop-close').focus();};
  document.getElementById('emergency-stop-close').onclick=()=>stopDialog.close();
  stopDialog.addEventListener('click',e=>{if(e.target===stopDialog){const r=stopDialog.getBoundingClientRect();if(e.clientX<r.left||e.clientX>r.right||e.clientY<r.top||e.clientY>r.bottom)stopDialog.close();}});
  const dialog=document.createElement('dialog');dialog.className='battery-dialog';dialog.id='battery-dialog';dialog.setAttribute('aria-labelledby','battery-title');
  dialog.innerHTML=`<div class="battery-heading"><h2 id="battery-title">バッテリー・駆動電源</h2><button class="hbtn" id="battery-close" aria-label="バッテリー表示を閉じる">閉じる</button></div>
    <p id="battery-state" class="battery-state">未取得</p>
    <div class="battery-values">
      <section id="battery-soc-card"><small>本体の残量</small><strong id="battery-percentage">— %</strong><div class="battery-meter"><i id="battery-percentage-bar"></i></div></section>
      <section id="battery-voltage-card"><small>Roboteq 駆動電圧</small><strong id="battery-voltage">— V</strong></section>
      <section id="battery-input-card"><small>Anker 入力合計</small><strong id="battery-power-input">— W</strong></section>
      <section id="battery-output-card"><small>Anker 出力合計</small><strong id="battery-power-output">— W</strong></section>
    </div>
    <section class="battery-history-card" aria-label="バッテリー残量の推移">
      <div class="battery-history-head"><h3>残量の推移</h3><span id="battery-history-window">履歴を収集中</span></div>
      <div class="battery-history-chart" id="battery-history-chart"><p class="battery-history-empty">履歴を収集中…</p></div>
      <div class="battery-history-legend" id="battery-history-legend"></div>
    </section>
    <div class="battery-details-grid">
    <section class="battery-source-group" id="battery-body-group">
      <div class="battery-source-heading"><h3>バッテリー本体</h3><span id="battery-body-state">未取得</span></div>
      <dl class="battery-facts"><dt>本体温度</dt><dd id="battery-temperature">— °C</dd><dt>充放電状態</dt><dd id="battery-charging">未取得</dd><dt>最終受信</dt><dd id="battery-age">未取得</dd><dt>取得元</dt><dd id="battery-source">未取得</dd></dl>
    </section>
    <section class="battery-source-group" id="battery-power-group">
      <div class="battery-source-heading"><h3>Anker 入出力・残り時間</h3><span id="battery-power-state">未取得</span></div>
      <dl class="battery-facts"><dt>推定稼働時間</dt><dd id="battery-runtime">未取得</dd><dt>充電完了まで</dt><dd id="battery-charge-time">—</dd><dt>充電完了予定</dt><dd id="battery-charge-at">—</dd></dl>
      <p class="battery-port-caption">ポート別電力（瞬時値）</p><dl class="battery-ports">
        <div><dt>AC入力</dt><dd id="battery-port-ac_input">— W</dd></div><div><dt>ソーラー入力</dt><dd id="battery-port-solar_input">— W</dd></div>
        <div><dt>AC出力</dt><dd id="battery-port-ac_output">— W</dd></div><div><dt>シガー出力</dt><dd id="battery-port-dc_output">— W</dd></div>
        <div><dt>USB-C1</dt><dd id="battery-port-usb_c1">— W</dd></div><div><dt>USB-C2</dt><dd id="battery-port-usb_c2">— W</dd></div>
        <div><dt>USB-C3</dt><dd id="battery-port-usb_c3">— W</dd></div><div><dt>USB-A1</dt><dd id="battery-port-usb_a1">— W</dd></div>
      </dl><p class="battery-detail-note" id="battery-time-note">残り時間は本体の推定値を表示します。</p>
      <div class="battery-output-control" id="battery-dc-control" data-state="unknown">
        <div class="battery-output-copy"><strong>シガーソケット（DC出力）</strong><span id="battery-dc-control-state">状態未確認</span></div>
        <div class="battery-output-actions"><button type="button" id="battery-dc-on">ON</button><button type="button" id="battery-dc-off">OFF</button></div>
        <p id="battery-dc-feedback" class="battery-output-feedback" role="status" aria-live="polite"></p>
      </div>
      <dl class="battery-facts"><dt>最終受信</dt><dd id="battery-power-age">未取得</dd><dt>取得元</dt><dd id="battery-power-source">未取得</dd></dl>
    </section>
    <section class="battery-source-group" id="battery-driver-group">
      <div class="battery-source-heading"><h3>Roboteq モータードライバー</h3><span id="battery-driver-state">未取得</span></div>
      <dl class="battery-facts"><dt>MD電源電流</dt><dd id="battery-current">— A</dd><dt>MD温度</dt><dd id="battery-driver-temperature">— °C</dd><dt>MD内部電圧</dt><dd id="battery-internal">— V</dd><dt>ドライバー通知</dt><dd id="battery-faults">未取得</dd><dt>最終受信</dt><dd id="battery-driver-age">未取得</dd><dt>取得元</dt><dd id="battery-driver-source">未取得</dd></dl>
    </section>
    </div>
    <p class="battery-help" id="battery-help"></p>`;
  document.body.append(dialog);toggle.onclick=()=>{dialog.showModal();document.getElementById('battery-close').focus();};
  document.getElementById('battery-close').onclick=()=>dialog.close();dialog.addEventListener('click',e=>{if(e.target===dialog){const r=dialog.getBoundingClientRect();if(e.clientX<r.left||e.clientX>r.right||e.clientY<r.top||e.clientY>r.bottom)dialog.close();}});
  const labels={waiting:'未取得',connecting:'接続待ち',invalid:'値未取得',absent:'未接続',stale:'更新停止',receiver_error:'受信エラー',connection_error:'通信待ち',auth:'ログインが必要です'};
  let last={},busy=false,stopBusy=false,stopPending=null,dcBusy=false,dcPending=null;
  document.getElementById('emergency-stop-on').onclick=()=>requestStop(true);
  document.getElementById('emergency-stop-off').onclick=()=>requestStop(false);
  document.getElementById('battery-dc-on').onclick=()=>requestDc(true);
  document.getElementById('battery-dc-off').onclick=()=>requestDc(false);
  window.requestElectronicStop=active=>{
    if(typeof active!=='boolean')return false;
    const button=document.getElementById(active?'emergency-stop-on':'emergency-stop-off');
    if(button.disabled)return false;
    button.click();return true;
  };
  async function requestStop(active){
    if(stopBusy)return;
    if(!active&&!confirm('電子非常停止を解除します。走行指令が来ていると動き出す可能性があります。\n周囲を確認して解除しますか？'))return;
    stopBusy=true;stopPending=null;renderStop(source(last,'driver','RoboteqStatus'));
    text('emergency-stop-command-status','電子停止 '+(active?'ON':'OFF')+' を送信中…');
    try{
      const response=await fetch('/api/emergency_stop',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({active,confirmed:!active}),signal:AbortSignal.timeout(10000)});
      const result=await response.json();
      if(!response.ok||!result.sent)throw new Error(result.error||'送信確認できません');
      stopPending={active,since:Date.now()};text('emergency-stop-command-status','送信済み・実機の状態更新を待っています');
    }catch(error){text('emergency-stop-command-status','送信を確認できません：'+error.message);}
    finally{stopBusy=false;renderStop(source(last,'driver','RoboteqStatus'));poll();}
  }
  const text=(id,value)=>{document.getElementById(id).textContent=value;if(id==='emergency-stop-command-status'){const feedback=document.getElementById('drive-estop-feedback');if(feedback)feedback.textContent=value;}};
  const fmt=(v,unit,decimals=1)=>Number.isFinite(v)?v.toFixed(decimals)+' '+unit:'— '+unit;
  const watt=v=>fmt(v,'W',Number.isInteger(v)?0:1);
  function renderDcControl(details){
    const control=document.getElementById('battery-dc-control');if(!control)return;
    const live=details.state==='live';
    const output=live&&details.output_states?details.output_states.dc:null;
    if(dcPending&&live&&output===(dcPending.active?'on':'off')){
      text('battery-dc-feedback','実機表示：シガー出力 '+(output==='on'?'ON':'OFF')+' を確認しました');
      dcPending=null;
    }else if(dcPending&&Date.now()-dcPending.since>15000){
      text('battery-dc-feedback','状態変更を確認できません。バッテリー接続を確認してください');
      dcPending=null;
    }
    text('battery-dc-control-state',output==='on'?'ON':output==='off'?'OFF':live?'状態未確認':'バッテリー未接続');
    control.dataset.state=output||'unknown';
    document.getElementById('battery-dc-on').disabled=dcBusy||!live||output==='on';
    document.getElementById('battery-dc-off').disabled=dcBusy||!live||output==='off';
  }
  async function requestDc(active){
    if(dcBusy)return;
    if(!confirm('シガーソケット（DC出力）を'+(active?'ON':'OFF')+'にしますか？'))return;
    dcBusy=true;dcPending=null;text('battery-dc-feedback','送信中…');
    renderDcControl(source(last,'details','SolixStatus'));
    try{
      const response=await fetch('/api/battery/dc-output',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({active}),signal:AbortSignal.timeout(12000)});
      const result=await response.json();
      if(!response.ok||!result.sent)throw new Error(result.error||'送信確認できません');
      dcPending={active,since:Date.now()};
      text('battery-dc-feedback','送信済み・実機の状態更新を待っています');
    }catch(error){text('battery-dc-feedback','送信を確認できません：'+error.message);}
    finally{dcBusy=false;renderDcControl(source(last,'details','SolixStatus'));poll();}
  }
  function duration(hours,compact=false){
    if(!Number.isFinite(hours)||hours<=0||hours>=6553.5)return compact?'—':'未取得';
    const minutes=Math.round(hours*60),h=Math.floor(minutes/60),m=minutes%60;
    if(compact)return minutes===0?'<1m':(h?h+'h':'')+(m?m+'m':'');
    return minutes===0?'1分未満':(h?h+'時間':'')+(m?m+'分':'');
  }
  function source(data,key,kind){
    const record=data[key]||(data.source_type===kind?data:{state:'waiting'});
    return ['connecting','receiver_error','connection_error','auth'].includes(data.state)?{...record,state:data.state}:record;
  }
  const faultFlags=record=>Number.isInteger(record.fault_flags)?record.fault_flags&~0x10:record.fault_flags;
  function status(record){
    if(record.state!=='live')return labels[record.state]||'未取得';
    if(faultFlags(record)>0)return 'ドライバー通知';
    return record.charging||'受信中';
  }
  function renderBatteryHistory(data){
    const box=document.getElementById('battery-history-chart');
    const legend=document.getElementById('battery-history-legend');
    const windowLabel=document.getElementById('battery-history-window');
    if(!box||!legend||!windowLabel)return;
    const history=data.history||{};
    const now=Date.now()/1000;
    const maxWindow=Number(data.history_window_seconds)||6*3600;
    const series=[
      {key:'battery',label:'本体',color:'var(--accent)',points:(history.battery||[]).filter(p=>Number.isFinite(p.time)&&Number.isFinite(p.percentage))},
      {key:'solix',label:'Anker',color:'var(--mint)',points:(history.solix||[]).filter(p=>Number.isFinite(p.time)&&Number.isFinite(p.percentage))}
    ].filter(item=>item.points.length);
    if(!series.length){box.innerHTML='<p class="battery-history-empty">残量履歴を収集中…</p>';legend.replaceChildren();windowLabel.textContent='履歴を収集中';return;}
    const times=series.flatMap(item=>item.points.map(p=>p.time));
    const first=Math.min(...times),latest=Math.max(...times,now);
    let start=Math.max(first,now-maxWindow),end=Math.max(latest,now);
    if(end-start<60)start=end-60;
    const span=end-start;
    const w=620,h=180,left=34,right=12,top=10,bottom=25;
    const x=t=>left+(t-start)/span*(w-left-right);
    const y=p=>top+(100-Math.max(0,Math.min(100,p)))/100*(h-top-bottom);
    const label=t=>new Date(t*1000).toLocaleTimeString('ja-JP',{hour:'2-digit',minute:'2-digit',hour12:false});
    const parts=[`<svg viewBox="0 0 ${w} ${h}" role="img" aria-label="バッテリー残量の時間推移">`];
    for(const value of [0,25,50,75,100]){
      const gy=y(value);parts.push(`<line x1="${left}" y1="${gy.toFixed(1)}" x2="${w-right}" y2="${gy.toFixed(1)}" stroke="var(--line)" stroke-width=".7" stroke-dasharray="3 5"/>`);
      parts.push(`<text x="${left-6}" y="${(gy+3).toFixed(1)}" text-anchor="end" font-size="9" fill="var(--muted)">${value}</text>`);
    }
    for(const index of [0,1,2,3]){
      const t=start+span*index/3,gx=x(t),anchor=index===0?'start':index===3?'end':'middle';
      parts.push(`<line x1="${gx.toFixed(1)}" y1="${top}" x2="${gx.toFixed(1)}" y2="${h-bottom}" stroke="var(--line)" stroke-width=".6" opacity=".55"/>`);
      parts.push(`<text x="${gx.toFixed(1)}" y="${h-7}" text-anchor="${anchor}" font-size="9" fill="var(--muted)">${label(t)}</text>`);
    }
    for(const item of series){
      const points=item.points.map(p=>[x(p.time),y(p.percentage)]);
      const path=points.map((p,i)=>(i?'L':'M')+p[0].toFixed(1)+','+p[1].toFixed(1)).join(' ');
      parts.push(`<path d="${path}" fill="none" stroke="${item.color}" stroke-width="2" stroke-linejoin="round" stroke-linecap="round" vector-effect="non-scaling-stroke"/>`);
      const lastPoint=points.at(-1),lastValue=item.points.at(-1).percentage;
      parts.push(`<circle cx="${lastPoint[0].toFixed(1)}" cy="${lastPoint[1].toFixed(1)}" r="2.8" fill="${item.color}"/><text x="${Math.min(w-right-34,lastPoint[0]+5).toFixed(1)}" y="${Math.max(10,lastPoint[1]-5).toFixed(1)}" font-size="9" fill="${item.color}">${lastValue.toFixed(1)}%</text>`);
    }
    parts.push('</svg>');box.innerHTML=parts.join('');
    windowLabel.textContent=span>=3600?'直近 '+(span/3600).toFixed(span%3600?1:0)+'時間':'直近 '+Math.max(1,Math.round(span/60))+'分';
    legend.replaceChildren();
    for(const item of series){const chip=document.createElement('span'),swatch=document.createElement('i');swatch.style.background=item.color;chip.append(swatch,item.label);legend.append(chip);}
  }

  function render(data){
    const battery=source(data,'battery','BatteryState'),driver=source(data,'driver','RoboteqStatus'),details=source(data,'details','SolixStatus');
    last={...data,driver,details};
    window.siriusBatterySnapshot=last;
    window.dispatchEvent(new CustomEvent('sirius:battery-state',{detail:last}));
    renderBatteryHistory(data);
    const primary=data.source_type==='RoboteqStatus'?driver:battery;
    const live=primary.state==='live',driverLive=driver.state==='live';
    const detailsLive=details.state==='live';
    const charging=live&&primary!==driver&&(primary.charging==='充電中'||
      (!primary.charging&&detailsLive&&details.time_remaining_kind==='charging'));
    const percentage=live&&Number.isFinite(primary.percentage)?Math.round(primary.percentage):null;
    renderStop(driver);
    renderDcControl(details);
    const driverFault=driverLive&&faultFlags(driver)>0;
    let message=charging?'充電中':status(primary);
    if(primary!==driver&&driverFault)message+=' · '+status(driver);
    else if(primary!==driver&&driver.state==='stale')message+=' · MD更新停止';
    const value=Number.isFinite(primary.percentage)?fmt(primary.percentage,'%',0):Number.isFinite(primary.voltage)?fmt(primary.voltage,'V'):'—';
    text('battery-chip-value',value);text('battery-chip-status',message);
    document.querySelector('.battery-chip-label').textContent=primary===driver?'MD電源':'バッテリー';
    toggle.dataset.state=primary.state||'waiting';toggle.classList.toggle('caution',driverFault||driver.state==='stale');
    toggle.dataset.level=percentage===null?'unknown':percentage<20?'critical':percentage<50?'low':'normal';
    toggle.dataset.charging=String(charging);
    const discharging=!charging&&detailsLive&&details.time_remaining_kind==='discharging';
    const runtime=discharging?details.runtime_hours:null;
    const timeChip=document.getElementById('battery-chip-runtime');
    timeChip.hidden=!discharging;
    timeChip.textContent=discharging?'残り '+duration(runtime,true):'';
    toggle.title='バッテリー・駆動電源: '+value+' / '+message
      +(discharging?' / 推定稼働時間 '+duration(runtime):'');
    toggle.setAttribute('aria-label',toggle.title);
    document.getElementById('battery-level').setAttribute('width',live&&Number.isFinite(primary.percentage)?String(Math.min(100,Math.max(0,primary.percentage))/100*14):'0');
    text('battery-state',message);
    text('battery-percentage',fmt(battery.percentage,'%',0));text('battery-voltage',fmt(driver.voltage,'V'));
    text('battery-temperature',fmt(battery.temperature,'°C'));text('battery-current',fmt(driver.current,'A'));
    text('battery-driver-temperature',fmt(driver.temperature,'°C'));text('battery-internal',fmt(driver.internal_voltage,'V'));
    document.getElementById('battery-percentage-bar').style.width=Number.isFinite(battery.percentage)?Math.min(100,Math.max(0,battery.percentage))+'%':'0';
    text('battery-power-input',watt(details.input_power));text('battery-power-output',watt(details.output_power));
    for(const id of ['battery-input-card','battery-output-card'])document.getElementById(id).classList.toggle('is-stale',details.state!=='live');
    const unknownFlow=!['charging','discharging','idle'].includes(details.time_remaining_kind);
    text('battery-runtime',details.time_remaining_kind==='discharging'?duration(details.runtime_hours):unknownFlow?'未取得':'—');
    text('battery-charge-time',details.time_remaining_kind==='charging'?duration(details.charge_remaining_hours):unknownFlow?'未取得':'—');
    text('battery-charge-at',details.time_remaining_kind==='charging'?(Number.isFinite(details.charge_complete_at)?new Date(details.charge_complete_at*1000).toLocaleString('ja-JP',{month:'numeric',day:'numeric',hour:'2-digit',minute:'2-digit',timeZone:'Asia/Tokyo'})+' JST':'未取得'):'—');
    for(const key of ['ac_input','solar_input','ac_output','dc_output','usb_c1','usb_c2','usb_c3','usb_a1']){
      let value=watt((details.ports||{})[key]);
      const state=(details.output_states||{})[key==='ac_output'?'ac':key==='dc_output'?'dc':''];
      if(key==='ac_output'||key==='dc_output')value=(details.state==='live'&&(state==='on'||state==='off')?state.toUpperCase():'状態未確認')+' · '+value;
      text('battery-port-'+key,value);
    }
    const noTime=['charging','discharging'].includes(details.time_remaining_kind)&&!Number.isFinite(details.runtime_hours)&&!Number.isFinite(details.charge_remaining_hours);
    text('battery-time-note',(noTime?'本体の残り時間は未取得です。':'残り時間は本体の推定値です。')+'USBは配信されたポート電力を表示し、入出力方向は未取得です。');
    for(const [record,group,card,stateId,ageId,sourceId] of [
      [battery,'battery-body-group','battery-soc-card','battery-body-state','battery-age','battery-source'],
      [driver,'battery-driver-group','battery-voltage-card','battery-driver-state','battery-driver-age','battery-driver-source'],
      [details,'battery-power-group',null,'battery-power-state','battery-power-age','battery-power-source']]){
      document.getElementById(group).classList.toggle('is-stale',record.state!=='live');
      if(card)document.getElementById(card).classList.toggle('is-stale',record.state!=='live');
      text(stateId,status(record));text(ageId,Number.isFinite(record.age_seconds)?record.age_seconds.toFixed(1)+'秒前':'未取得');
      text(sourceId,record.topic?(record.source_type+' · '+record.topic):'受信を待っています');
    }
    if(details.device_mac)text('battery-power-source',(details.topic||'')+' · '+details.device_mac);
    text('battery-charging',battery.charging||'未取得');
    const lastKnown=driverLive?'':'（最終値）';
    const driverFaults=faultFlags(driver);
    text('battery-faults',Number.isInteger(driverFaults)?(driverFaults>0?'0x'+driverFaults.toString(16).toUpperCase():'通知なし')+lastKnown:'未取得');
    text('battery-help',data.receiver_error||((data.errors||[]).join(' / '))||'残量・本体温度はバッテリーから、駆動電圧・電流・温度はRoboteqから取得します。');
  }
  function renderStop(driver){
    const fresh=driver.state==='live',physical=fresh?driver.physical_emergency_stop:null,electronic=fresh?driver.emergency_stop:null;
    if(stopPending&&fresh&&electronic===stopPending.active){text('emergency-stop-command-status','実機表示：電子停止 '+(electronic?'ON':'OFF')+' を確認しました');stopPending=null;}
    else if(stopPending&&Date.now()-stopPending.since>15000){text('emergency-stop-command-status','状態変更を確認できません。他の停止指令やドライバーの状態を確認してください');stopPending=null;}
    document.getElementById('emergency-stop-on').disabled=stopBusy||electronic===true;
    document.getElementById('emergency-stop-off').disabled=stopBusy||electronic!==true||!!stopPending;
    const driveOn=document.getElementById('drive-estop-on'),driveOff=document.getElementById('drive-estop-off'),driveState=document.getElementById('drive-estop-state');
    if(driveOn)driveOn.disabled=document.getElementById('emergency-stop-on').disabled;
    if(driveOff)driveOff.disabled=document.getElementById('emergency-stop-off').disabled;
    if(driveState){driveState.textContent='電子緊急停止：'+(electronic===true?'ON・停止中':electronic===false?'OFF':'未確認');driveState.dataset.state=electronic===true?'active':electronic===false?'clear':'unknown';}

    let state='unknown',summary='未確認';
    if(physical===true||electronic===true){state='active';summary=physical===true&&electronic===true?'物理・電子 作動':electronic===true?'電子 停止中':'物理 押下推定';}
    else if(physical===false&&electronic===false){state='clear';summary='停止を未検出';}
    else if(fresh){state='checking';summary=Number.isFinite(driver.voltage)&&physical==null?'物理 判定中':'一部未確認';}
    else if(driver.state==='stale')summary='更新停止・未確認';
    stopToggle.dataset.state=state;
    const set=(id,value)=>{const el=document.getElementById(id);if(el.textContent!==value)el.textContent=value;};
    set('emergency-stop-summary',summary);stopToggle.title='非常停止：'+summary+'（クリックで物理・電子の詳細）';stopToggle.setAttribute('aria-label',stopToggle.title);
    document.getElementById('emergency-stop-physical-card').dataset.state=physical===true?'active':physical===false?'clear':fresh?'checking':'unknown';
    document.getElementById('emergency-stop-electronic-card').dataset.state=electronic===true?'active':electronic===false?'clear':'unknown';
    set('emergency-stop-physical',physical===true?'押されている推定':physical===false?'押下を検出せず':fresh?'判定中':'確認できません');
    set('emergency-stop-electronic',electronic===true?'ON・停止中':electronic===false?'OFF・解除済み':'確認できません');
    set('emergency-stop-voltage','駆動電圧：'+fmt(driver.voltage,'V')+(fresh?'':'（最終値）'));
    set('emergency-stop-age',fresh?'取得元：'+(driver.topic||'/roboteq/status')+' · '+(Number.isFinite(driver.age_seconds)?driver.age_seconds.toFixed(1)+'秒前':'受信中'):'現在の状態は未確認です：'+(labels[driver.state]||'未取得'));
  }
  async function poll(){
    if(busy||document.hidden)return;busy=true;
    try{const response=await fetch('/api/battery',{cache:'no-store',signal:AbortSignal.timeout(5000)});if(response.status===401){render({...last,state:'auth'});return;}if(!response.ok)throw new Error('HTTP '+response.status);render(await response.json());}
    catch(error){render({...last,state:'connection_error'});}finally{busy=false;}
  }
  render({state:'waiting'});poll();setInterval(poll,3000);document.addEventListener('visibilitychange',()=>{if(!document.hidden)poll();});
})();
