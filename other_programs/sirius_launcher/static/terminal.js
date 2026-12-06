'use strict';
(()=>{
 const original=document.getElementById('termout'),screen=document.createElement('div');screen.id='termout';screen.className='terminal-screen';screen.setAttribute('aria-label','対話コンソール');original.replaceWith(screen);
 const views=new Map(),programs=new Map(),workspaces=new TerminalWorkspaces();
 let panes=new TerminalPanes();
 let fitFrame=null,suppressClickUntil=0,drag=null;
 function fitVisible(){if(fitFrame)return;fitFrame=requestAnimationFrame(()=>{fitFrame=null;for(const pane of panes.leaves())fit(views.get(pane.name));});}
 const observer=new ResizeObserver(fitVisible);observer.observe(screen);
 function activate(name,focus=false){const pane=panes.leaves().find(p=>p.name===name);if(!pane)return;panes.active=pane.id;TERM.active=name;sessionStorage.setItem('sirius-active-terminal',name);screen.querySelectorAll('.terminal-pane').forEach(el=>el.classList.toggle('active',el.dataset.paneId===pane.id));renderTermTabs();if(focus)views.get(name)?.term.focus();}
 function renderPanes(){
  const parking=document.createElement('div');parking.hidden=true;for(const view of views.values()){view.container.hidden=true;parking.append(view.container);}
  function build(node){
   if(node.name!==undefined){const pane=document.createElement('section');pane.className='terminal-pane'+(node.id===panes.active?' active':'');pane.dataset.paneId=node.id;
    const header=document.createElement('div');header.className='terminal-pane-header';header.title='ドラッグして別の枠へ移動・分割';const title=document.createElement('span');title.textContent=isProgram(node.name)?alias(node.name):'Terminal '+(TERM.sessions.filter(n=>!isProgram(n)).indexOf(node.name)+1);header.append(title);header.onclick=()=>activate(node.name,true);makeDraggable(header,node.name);
    if(isProgram(node.name)){const restart=document.createElement('button');restart.type='button';restart.className='terminal-pane-restart';restart.textContent='↻';restart.title=alias(node.name)+' を再起動';restart.setAttribute('aria-label',alias(node.name)+'を再起動');restart.onclick=e=>{e.stopPropagation();restartIt(alias(node.name),restart);};header.append(restart);}
    const close=document.createElement('button');close.type='button';close.textContent='×';const ended=isProgram(node.name)&&programs.get(node.name)?.running===false;close.title=ended?'終了したプロセスのタブを閉じる':'この分割を閉じる';close.setAttribute('aria-label',title.textContent+(ended?'の終了タブを閉じる':'の分割を閉じる'));close.disabled=!ended&&panes.leaves().length<2;close.onclick=e=>{e.stopPropagation();if(ended){closeTerm(node.name);return;}panes.remove(node.id);workspaces.normalize();TERM.active=panes.find(panes.active)?.name||null;renderPanes();renderTermTabs();};header.append(close);
    const body=document.createElement('div');body.className='terminal-pane-body';const view=getView(node.name);view.container.hidden=false;body.append(view.container);
    if(view.monitor){
      const button=document.createElement('button');button.type='button';button.className='terminal-pane-monitor-toggle';
      button.setAttribute('aria-label',alias(node.name)+'のモニターと生ログを切り替える');
      button.onclick=event=>{event.stopPropagation();view.wantMonitor=!view.wantMonitor;paintMonitor(view);activate(node.name);};
      header.insertBefore(button,header.children[1]);view.monitorButton=button;paintMonitor(view);
    }
    pane.append(header,body);return pane;
   }
   const split=document.createElement('div');split.className='terminal-split '+node.axis;const first=build(node.first),second=build(node.second);const divider=document.createElement('div');divider.className='terminal-divider';divider.tabIndex=0;divider.setAttribute('role','separator');divider.setAttribute('aria-label',node.axis==='row'?'左右の幅を変更':'上下の高さを変更');divider.setAttribute('aria-orientation',node.axis==='row'?'vertical':'horizontal');divider.setAttribute('aria-valuemin','10');divider.setAttribute('aria-valuemax','90');
   function size(ratio){node.ratio=Math.max(.1,Math.min(.9,ratio));first.style.flex=node.ratio+' 1 0px';second.style.flex=(1-node.ratio)+' 1 0px';divider.setAttribute('aria-valuenow',String(Math.round(node.ratio*100)));fitVisible();}size(node.ratio);
   divider.onpointerdown=e=>{if(e.button!==0)return;e.preventDefault();divider.setPointerCapture(e.pointerId);divider.classList.add('resizing');};divider.onpointermove=e=>{if(!divider.hasPointerCapture(e.pointerId))return;const rect=split.getBoundingClientRect(),row=node.axis==='row',length=row?rect.width:rect.height,min=Math.min(.4,(row?110:85)/Math.max(1,length));size(Math.max(min,Math.min(1-min,((row?e.clientX-rect.left:e.clientY-rect.top)-4)/Math.max(1,length-8))));};const done=()=>divider.classList.remove('resizing');divider.onpointerup=e=>{if(divider.hasPointerCapture(e.pointerId))divider.releasePointerCapture(e.pointerId);done();};divider.onpointercancel=done;divider.onkeydown=e=>{const keys=node.axis==='row'?['ArrowLeft','ArrowRight']:['ArrowUp','ArrowDown'];if(keys.includes(e.key)){e.preventDefault();size(node.ratio+(e.key===keys[0]?-.03:.03));}};
   split.append(first,divider,second);return split;
  }
  const tree=panes.root?build(panes.root):null;screen.replaceChildren(parking,...(tree?[tree]:[]));paintPaneWait();fitVisible();
 }
 function clearDrop(){screen.querySelectorAll('.terminal-drop-target').forEach(e=>e.remove());}
 function dropTarget(x,y){const target=document.elementFromPoint(x,y)?.closest('.terminal-pane');if(!target)return null;const r=target.getBoundingClientRect(),dist={left:(x-r.left)/r.width,right:(r.right-x)/r.width,top:(y-r.top)/r.height,bottom:(r.bottom-y)/r.height};let edge=Object.keys(dist).sort((a,b)=>dist[a]-dist[b])[0];if(dist[edge]>.25)edge='center';return {target,id:target.dataset.paneId,edge};}
 function makeDraggable(element,name){element.addEventListener('pointerdown',e=>{if(e.button!==0||e.target.closest('.x,button:not(.ttab)'))return;drag={element,name,x:e.clientX,y:e.clientY,started:false,pointer:e.pointerId};element.setPointerCapture(e.pointerId);});element.addEventListener('pointermove',e=>{if(!drag||drag.element!==element)return;if(!drag.started&&Math.hypot(e.clientX-drag.x,e.clientY-drag.y)<7)return;e.preventDefault();drag.started=true;document.body.classList.add('terminal-dragging');clearDrop();const target=dropTarget(e.clientX,e.clientY);if(target){const overlay=document.createElement('div');overlay.className='terminal-drop-target '+target.edge;overlay.textContent=target.edge==='center'?'ここに移動':'ここで分割';target.target.append(overlay);}});const finish=e=>{if(!drag||drag.element!==element)return;const current=drag;drag=null;clearDrop();document.body.classList.remove('terminal-dragging');if(element.hasPointerCapture(e.pointerId))element.releasePointerCapture(e.pointerId);if(current.started){suppressClickUntil=performance.now()+400;const target=e.type==='pointercancel'?null:dropTarget(e.clientX,e.clientY);if(target&&workspaces.drop(name,target.id,target.edge)){TERM.active=panes.find(panes.active).name;sessionStorage.setItem('sirius-active-terminal',TERM.active);renderPanes();renderTermTabs();requestAnimationFrame(()=>{views.get(TERM.active)?.term.focus();pollTerm();});}}};element.addEventListener('pointerup',finish);element.addEventListener('pointercancel',finish);}

 const hint=document.createElement('span');hint.id='terminal-input-hint';document.querySelector('#term .tin').prepend(hint);
 const isProgram=name=>name.startsWith('program:');
 const alias=name=>name.slice(8);
 const exists=name=>TERM.sessions.includes(name);
 function workspaceTarget(){const saved=sessionStorage.getItem('sirius-terminal-workspace');return workspaces.current||(exists(saved||'')?saved:TERM.active);}
 function inputBadge(name){const state=programs.get(name);return state?.running&&state.input_waiting?(state.input_wait?.confirmed?'入力待ち':'入力待ち（推定）'):'';}
 function paintMonitor(view){
  if(!view?.monitor||view.container.hidden)return;
  const waiting=!!inputBadge(view.name),visible=view.wantMonitor&&!waiting;
  view.monitor.element.hidden=!visible;
  view.container.classList.toggle('monitor-visible',visible);
  if(view.monitorButton){
   view.monitorButton.textContent=view.wantMonitor?'生ログ':'モニター';
   view.monitorButton.setAttribute('aria-pressed',String(view.wantMonitor));
   view.monitorButton.title=waiting?'入力待ちの間は生ログを表示します':view.monitorButton.textContent+'を表示';
  }
  view.monitor.render(programs.get(view.name));
 }
 function paintPaneWait(){for(const pane of screen.querySelectorAll('.terminal-pane')){const node=panes.find(pane.dataset.paneId);if(!node)continue;const text=inputBadge(node.name);pane.classList.toggle('input-waiting',!!text);let badge=pane.querySelector('.terminal-waiting-label');if(text&&!badge){badge=document.createElement('small');badge.className='input-wait-badge terminal-waiting-label';pane.querySelector('.terminal-pane-header').append(badge);}if(badge){badge.textContent=text;badge.hidden=!text;}paintMonitor(views.get(node.name));}}
 function hintText(){const view=views.get(TERM.active);hint.textContent=!view?'プロセスのタブを選ぶか、＋新規でシェルを開いてください':view.monitor&&!view.monitor.element.hidden?'キーボード入力は「生ログ」へ':view.interactive?((inputBadge(TERM.active)?inputBadge(TERM.active)+'：':'')+'コンソールをクリックして直接入力 · Tab補完 · ↑履歴 · Ctrl+C割り込み'):'ログ表示専用：入力端末に接続できません';const button=document.getElementById('term-interrupt');if(button)button.disabled=!view?.interactive;}
 function fit(view){if(!view||view.container.hidden||!isPageVisible('terminal'))return;try{view.fit.fit();if(!isProgram(view.name)&&view.term.cols>1&&view.term.rows>1){const size=view.term.cols+':'+view.term.rows;if(size!==view.size){view.size=size;clearTimeout(view.resizeTimer);view.resizeTimer=setTimeout(()=>api('/api/term/resize',{name:view.name,cols:view.term.cols,rows:view.term.rows}).catch(()=>{}),100);}}}catch(error){}}
 function flush(view){clearTimeout(view.flushTimer);if(!view.pending)return;const data=view.pending;view.pending='';view.writes=view.writes.then(async()=>{const chars=Array.from(data);for(let i=0;i<chars.length;i+=512){const result=await api(isProgram(view.name)?'/api/input':'/api/term/write',{name:isProgram(view.name)?alias(view.name):view.name,data:chars.slice(i,i+512).join('')});if(result.error||result.ok===false)throw Error(result.error||'入力できません');}}).catch(error=>toast(error.message,true));}
 function send(view,data){if(!view?.interactive)return;view.pending+=data;if(view.pending.length>=512)flush(view);else{clearTimeout(view.flushTimer);view.flushTimer=setTimeout(()=>flush(view),12);}}
 function getView(name){if(views.has(name))return views.get(name);const container=document.createElement('div');container.className='terminal-view';container.hidden=true;screen.append(container);
  const term=new Terminal({cursorBlink:true,fontSize:12,fontFamily:'ui-monospace, SFMono-Regular, Menlo, Consolas, monospace',scrollback:5000,theme:{background:'#0d1118',foreground:'#d8e1ef',cursor:'#a9bcff',selectionBackground:'#6688bb66'},allowProposedApi:false,disableStdin:isProgram(name)});
  const addon=new FitAddon.FitAddon();term.loadAddon(addon);term.open(container);
  const view={name,term,fit:addon,container,interactive:!isProgram(name),offset:0,busy:false,pending:'',writes:Promise.resolve()};views.set(name,view);observer.observe(container);container.addEventListener('pointerdown',()=>activate(name));
  if(isProgram(name)&&TerminalMonitor.supports(alias(name))){
   view.monitor=new TerminalMonitor.MonitorView(alias(name),container);view.wantMonitor=false;
  }
  term.onData(data=>send(view,data));term.attachCustomKeyEventHandler(event=>{if(event.type!=='keydown')return true;const copy=(event.ctrlKey&&event.shiftKey&&event.key.toLowerCase()==='c')||((event.ctrlKey||event.metaKey)&&event.key.toLowerCase()==='c'&&term.hasSelection());if(copy){event.preventDefault();navigator.clipboard?.writeText(term.getSelection()).catch(()=>{});return false;}if(event.ctrlKey&&event.shiftKey&&event.key.toLowerCase()==='v')return false;return true;});return view;
 }
 window.syncProgramTerminals=function(status){let changed=false,badgesChanged=false;for(const [name,state] of Object.entries(status)){if(!state.running)continue;const key='program:'+name;const previous=programs.get(key);programs.set(key,{...state,name});if(previous?.input_waiting!==state.input_waiting||previous?.input_wait?.confirmed!==state.input_wait?.confirmed)badgesChanged=true;if(previous?.running===false)changed=true;if(!exists(key)){TERM.sessions.push(key);changed=true;}if(previous&&previous.pid!==state.pid){const view=views.get(key);if(view){view.offset=0;view.term.reset();view.monitor?.reset();}}}for(const [key,state]of programs)if(!status[state.name]?.running&&state.running){state.running=false;changed=true;}
  if(!TERM.active&&TERM.sessions.length){const saved=sessionStorage.getItem('sirius-active-terminal');TERM.active=exists(saved||'')?saved:TERM.sessions[0];changed=true;}if(changed){renderTermTabs();if(panes.root)renderPanes();}else if(badgesChanged){renderTermTabs();}paintPaneWait();if(isPageVisible('terminal')&&TERM.active&&!views.has(TERM.active))selectTerm(workspaceTarget(),PAGE==='terminal');
 };
 function terminalLabel(name){return isProgram(name)?alias(name):name.startsWith('shell_')?'Terminal '+(TERM.sessions.filter(n=>!isProgram(n)).indexOf(name)+1):name;}
 const tabBar=document.getElementById('termtabs');
 const terminalLayout=tabBar.closest('.terminal-layout');
 const programList=terminalLayout.querySelector('.terminal-programs');
 programList.id='terminal-programs';
 const showPrograms=document.createElement('button');
 showPrograms.type='button';showPrograms.className='ttab terminal-programs-toggle';showPrograms.textContent='☰';
 showPrograms.title='プログラム一覧';showPrograms.setAttribute('aria-label',showPrograms.title);
 showPrograms.setAttribute('aria-controls',programList.id);
 const programWidth=matchMedia('(max-width:1200px)');
 let programsOpen;
 function paintProgramList(){
  const open=programsOpen??!programWidth.matches;
  programList.hidden=!open;
  terminalLayout.classList.toggle('terminal-programs-open',open);
  showPrograms.setAttribute('aria-expanded',String(open));
 }
 showPrograms.onclick=()=>{programsOpen=programList.hidden;paintProgramList();};
 programWidth.addEventListener('change',paintProgramList);
 paintProgramList();
 const tabStrip=document.createElement('div');
 tabStrip.className='terminal-tab-strip';
 const tabTools=document.createElement('div');
 tabTools.className='terminal-tab-tools';
 const tabPicker=document.createElement('select');
 tabPicker.className='terminal-tab-picker';
 tabPicker.setAttribute('aria-label','他のタブ');
 tabPicker.onchange=()=>{if(tabPicker.value)selectTerm(tabPicker.value);};
 const addTab=document.createElement('button');
 addTab.type='button';addTab.className='ttab new-term';addTab.textContent='＋ 新規';
 addTab.title='新しい対話シェル';addTab.onclick=()=>newTerm('');
 const resetSplit=document.createElement('button');
 resetSplit.type='button';resetSplit.className='ttab';resetSplit.textContent='分割解除';
 resetSplit.onclick=()=>{panes.reset(workspaces.current||TERM.active);TERM.active=panes.find(panes.active)?.name||null;renderPanes();renderTermTabs();};
 const splitDirection=document.createElement('button');
 splitDirection.type='button';splitDirection.className='ttab terminal-split-direction';
 splitDirection.onclick=()=>{
  if(!panes.root?.axis)return;
  panes.root.axis=panes.root.axis==='row'?'column':'row';
  renderPanes();renderTermTabs();
 };
 tabTools.append(tabPicker,addTab,splitDirection,resetSplit);
 tabBar.prepend(showPrograms,tabStrip,tabTools);
 let pickerKey='';
 renderTermTabs=function(){
  const active=workspaces.current||TERM.active;
  const tabs=workspaces.tabs(TERM.sessions);
  const choices=tabs.filter(tab=>tab.name!==active).map(({name,members})=>[name,members.map(terminalLabel).join(' / '),members.some(inputBadge)]);
  const nextPickerKey=JSON.stringify(choices);
  if(nextPickerKey!==pickerKey){
   pickerKey=nextPickerKey;
   tabPicker.replaceChildren(new Option('他のタブ',''),...choices.map(([name,label,waiting])=>new Option(label+(waiting?' · 入力待ち':''),name)));
   tabPicker.hidden=!choices.length;
  }
  tabPicker.value='';
  resetSplit.hidden=panes.leaves().length<2;
  splitDirection.hidden=resetSplit.hidden;
  splitDirection.textContent=panes.root?.axis==='row'?'上下':'左右';
  splitDirection.title=splitDirection.textContent+'に並べ替える';
  splitDirection.setAttribute('aria-label',splitDirection.title);
  const bar=document.createDocumentFragment();
  for(const {name,members} of tabs){const program=isProgram(name),grouped=members.length>1,tab=document.createElement('button');tab.className='ttab'+(program?' program-tab':'')+(grouped?' terminal-group-tab':'')+(active===name?' active':'');tab.dataset.workspace=name;tab.type='button';tab.setAttribute('aria-selected',String(active===name));const label=document.createElement('span');label.className='terminal-tab-label';label.textContent=members.map(terminalLabel).join(' ＋ ');tab.append(label);tab.title=(grouped?'分割グループ：':'')+members.map(terminalLabel).join(' / ');tab.onclick=()=>{if(performance.now()>suppressClickUntil)selectTerm(name);};
   if(grouped){const count=document.createElement('small');count.className='terminal-group-count';count.textContent=members.length+'枠';tab.prepend(count);tab.setAttribute('aria-label','分割グループ：'+members.map(terminalLabel).join('、'));}else makeDraggable(tab,name);
   if(program){const group=DATA?.groups.findIndex(g=>g.items.some(i=>i.name===alias(name)));tab.style.setProperty('--tab-hue',tabHue(Math.max(0,group)));if(members.some(member=>isProgram(member)&&programs.get(member)?.running===false)){const ended=document.createElement('span');ended.className='ended';ended.textContent=grouped?'一部終了':'終了';tab.append(ended);}}
   const waiting=members.filter(member=>inputBadge(member));if(waiting.length){const badge=document.createElement('span');badge.className='input-wait-badge';badge.textContent=grouped?'入力待ち '+waiting.length:inputBadge(waiting[0]);tab.append(badge);}
   const endedGroup=members.every(member=>isProgram(member)&&programs.get(member)?.running===false);
   if((!program&&!grouped)||endedGroup){const close=document.createElement('span');close.className='x';close.textContent='×';close.title=endedGroup?'終了したプロセスのタブを閉じる':'シェルを終了';close.setAttribute('role','button');close.setAttribute('aria-label',label.textContent+'を閉じる');close.tabIndex=0;close.onpointerdown=e=>e.stopPropagation();const dismiss=async e=>{e.stopPropagation();for(const member of endedGroup?members:[name])await closeTerm(member);};close.onclick=dismiss;close.onkeydown=e=>{if(e.key==='Enter'||e.key===' '){e.preventDefault();dismiss(e);}};tab.append(close);}bar.append(tab);}
  const restore=tabStrip.contains(document.activeElement)?document.activeElement.closest('.ttab')?.dataset.workspace:null;
  const focusedClose=!!document.activeElement.closest('.ttab>.x');
  const scroll=tabStrip.scrollLeft;
  tabStrip.replaceChildren(bar);
  tabStrip.scrollLeft=scroll;
  const activeTab=tabStrip.querySelector('.ttab.active');
  if(activeTab&&tabStrip.clientWidth){
   const bounds=tabStrip.getBoundingClientRect(), selected=activeTab.getBoundingClientRect();
   if(selected.right>bounds.right)tabStrip.scrollLeft+=selected.right-bounds.right;
   else if(selected.left<bounds.left)tabStrip.scrollLeft+=selected.left-bounds.left;
  }
  if(restore){
   const tab=Array.from(tabStrip.children).find(item=>item.dataset.workspace===restore);
   (focusedClose?tab?.querySelector('.x'):tab)?.focus({preventScroll:true});
  }
  hintText();paintTerminalProgramSelection();
 };
 selectTerm=function(name,focus=true){if(!name)return;if(!exists(name))TERM.sessions.push(name);panes=workspaces.open(name);if(workspaces.current!==name){const member=panes.leaves().find(p=>p.name===name);if(member)panes.active=member.id;}TERM.active=panes.find(panes.active)?.name||name;sessionStorage.setItem('sirius-terminal-workspace',workspaces.current);sessionStorage.setItem('sirius-active-terminal',TERM.active);renderPanes();renderTermTabs();const focusOwner=document.activeElement;requestAnimationFrame(()=>{fitVisible();if(focus&&document.activeElement===focusOwner)views.get(TERM.active)?.term.focus();pollTerm();});};
 closeTerm=async function(name){if(isProgram(name)){if(programs.get(name)?.running!==false)return;programs.delete(name);}else{if(!confirm('このシェルを終了しますか？実行中のコマンドも終了します。'))return;await api('/api/term/close',{name});}delete TERM.offsets[name];const view=views.get(name);if(view){clearTimeout(view.flushTimer);clearTimeout(view.resizeTimer);observer.unobserve(view.container);view.term.dispose();view.container.remove();views.delete(name);}TERM.sessions=TERM.sessions.filter(n=>n!==name);workspaces.close(name);if(workspaces.current){panes=workspaces.layouts.get(workspaces.current);TERM.active=panes.find(panes.active)?.name||null;renderPanes();renderTermTabs();}else if(TERM.sessions.length)selectTerm(TERM.sessions[0]);else{panes=new TerminalPanes();TERM.active=null;renderPanes();renderTermTabs();}};

 async function pollView(name){
  const view=getView(name);
  if(view.container.hidden||view.busy)return;
  view.busy=true;
  const initialProcess=programs.get(name);
  try{
   const path=isProgram(name)?'/api/program_terminal/read?name='+encodeURIComponent(alias(name)):'/api/term/read?raw=1&name='+encodeURIComponent(name);
   const result=await api(path+'&offset='+view.offset);
   if(views.get(name)!==view||programs.get(name)?.pid!==initialProcess?.pid)return;
   if(result.error)throw Error(result.error);
   if(result.reset){view.term.reset();view.monitor?.reset();}
   view.offset=result.offset;TERM.offsets[name]=result.offset;
   if(result.data){
    view.monitor?.log.feed(result.data);
    await new Promise(resolve=>view.term.write(result.data,resolve));
   }
   paintMonitor(view);
   if(isProgram(name)){view.interactive=!!result.interactive;view.term.options.disableStdin=!view.interactive;}
   if(TERM.active===name)hintText();
  }catch(error){if(TERM.active===name)hint.textContent='コンソール受信待ち：'+error.message;}
  finally{view.busy=false;}
 };
 pollTerm=async function(){if(!isPageVisible('terminal')||!TERM.active)return;if(!panes.root){selectTerm(workspaceTarget(),PAGE==='terminal');return;}await Promise.allSettled(panes.leaves().map(pane=>pollView(pane.name)));};
 sendTermControl=async function(){const view=views.get(TERM.active);send(view,'\x03');if(view)flush(view);};
 // Legacy command-bar callers still use newTerm/selectTerm; no process is relaunched on attach.
 termInput=function(event){event.preventDefault();};
 const baseSetPage=setPage;setPage=function(page){baseSetPage(page);if(isPageVisible('terminal')){if(LAST_STATUS)syncProgramTerminals(LAST_STATUS);if(TERM.active){selectTerm(workspaceTarget(),PAGE==='terminal');}else hintText();}};
 if(LAST_STATUS)syncProgramTerminals(LAST_STATUS);renderTermTabs();
})();
