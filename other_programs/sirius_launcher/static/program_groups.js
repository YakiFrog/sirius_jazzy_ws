'use strict';

function activeProgramGroups(entries) {
  const configured = new Map();
  for (const [index, group] of (DATA?.groups || []).entries()) {
    for (const item of group.items) {
      if (!configured.has(item.name)) configured.set(item.name, {name:group.name, hue:tabHue(index)});
    }
  }
  const groups = new Map();
  for (const entry of entries) {
    const [name] = entry;
    let category = configured.get(name) || {name:'その他', hue:218};
    if (/^(nav2(?:_|$)|mv_goal(?:_|$)|sf_(real|sim)$)/.test(name)) category = {name:'ナビゲーション', hue:218};
    else if (/^record_|_recorder$/.test(name)) category = {name:'録画', hue:333};
    else if (/^(foxglove|rviz)/.test(name)) category = {name:'可視化', hue:278};
    if (!groups.has(category.name)) groups.set(category.name, {...category, entries:[]});
    groups.get(category.name).entries.push(entry);
  }
  const order = ['ナビゲーション','センサー・ハードウェア','録画','可視化'];
  const rank = name => name === 'その他' ? order.length + 1 : order.includes(name) ? order.indexOf(name) : order.length;
  return [...groups.values()].sort((a,b) => rank(a.name)-rank(b.name) || a.name.localeCompare(b.name,'ja'));
}

function programGroupSection(group, collapsed, bodyId, selectGroup) {
  const section = document.createElement('section');
  section.className = 'active-program-group';
  section.style.setProperty('--group-hue', group.hue);
  const heading = document.createElement('div');
  heading.className = 'active-program-group-heading';
  const body = document.createElement('div');
  body.id = bodyId;
  body.hidden = collapsed.has(group.name);
  const button = document.createElement('button');
  button.type = 'button';
  button.className = 'active-program-group-toggle';
  button.setAttribute('aria-expanded', String(!body.hidden));
  button.setAttribute('aria-controls', bodyId);
  const caret = document.createElement('span');
  caret.className = 'active-program-group-caret';
  caret.setAttribute('aria-hidden', 'true');
  const name = document.createElement('span');
  name.textContent = group.name;
  const count = document.createElement('span');
  count.className = 'active-program-group-count';
  count.textContent = group.entries.length + '件';
  button.append(caret, name, count);
  button.onclick = () => {
    body.hidden = !body.hidden;
    if (body.hidden) collapsed.add(group.name);
    else collapsed.delete(group.name);
    button.setAttribute('aria-expanded', String(!body.hidden));
  };
  if (selectGroup) heading.append(selectGroup);
  heading.append(button);
  section.append(heading, body);
  return section;
}

const selectedRunning = new Map();
const collapsedRunningGroups = new Set();
const collapsedTerminalGroups = new Set();
let runningGroups = [];
let eligibleRunning = new Map();
let selectionPending = null;
let selectedBatch = null;
const selectionDialog = document.getElementById('running-batch-dialog');

function toggleRunningSelection(entries, checked) {
  for (const [name, identity] of entries) {
    if (checked) selectedRunning.set(name, identity);
    else selectedRunning.delete(name);
  }
  paintRunningSelection();
}

function paintRunningSelection() {
  const locked = selectionPending || BULK_BUSY;
  function paintCheckbox(input, names) {
    const count = names.filter(name => selectedRunning.has(name)).length;
    input.checked = names.length > 0 && count === names.length;
    input.indeterminate = count > 0 && count < names.length;
    input.disabled = locked || !names.length;
  }
  document.getElementById('running-selection-count').textContent = selectedRunning.size + '件を選択中';
  paintCheckbox(document.getElementById('running-select-all'), [...eligibleRunning.keys()]);
  for (const input of document.querySelectorAll('#running [data-select-program]')) {
    const name = input.dataset.selectProgram;
    paintCheckbox(input, eligibleRunning.has(name) ? [name] : []);
    input.closest('.ritem').classList.toggle('is-selected', input.checked);
  }
  for (const input of document.querySelectorAll('#running [data-select-genre]')) {
    const group = runningGroups[Number(input.dataset.selectGenre)];
    paintCheckbox(input, group.entries.map(([name]) => name).filter(name => eligibleRunning.has(name)));
  }
  for (const button of document.querySelectorAll('#running-selection [data-selection-action]')) {
    button.disabled = locked || !selectedRunning.size;
    if (button.dataset.selectionAction !== 'clear') {
      button.textContent = button.dataset.selectionAction === 'stop'
        ? (selectionPending === 'stop' ? '停止中…' : '一括停止')
        : (selectionPending === 'restart' ? '再起動中…' : '一括再起動');
    }
  }
}

function syncRunningSelection(groups) {
  runningGroups = groups;
  eligibleRunning = new Map(groups.flatMap(group => group.entries)
    .filter(([name,state]) => Array.isArray(state.process_identity) && !OPS[name])
    .map(([name,state]) => [name, JSON.stringify(state.process_identity)]));
  for (const [name,identity] of selectedRunning) {
    if (eligibleRunning.get(name) !== identity) selectedRunning.delete(name);
  }
}

function createRunningGroupCheckbox(group, index) {
  const label = document.createElement('label');
  label.className = 'program-select';
  const input = document.createElement('input');
  input.type = 'checkbox';
  input.dataset.selectGenre = index;
  input.setAttribute('aria-label', group.name + 'をまとめて選択');
  input.onchange = () => toggleRunningSelection(group.entries.map(([name]) => [name, eligibleRunning.get(name)])
    .filter(([,identity]) => identity !== undefined), input.checked);
  label.append(input);
  return label;
}

function openSelectedPrograms(action) {
  if (BULK_BUSY || selectionPending || selectedBatch || !selectedRunning.size) return;
  const targets = [...selectedRunning].map(([name,identity]) => ({name, identity:JSON.parse(identity)}));
  const restore = document.getElementById('restart-restore-inputs').checked;
  selectedBatch = {action, targets, restore, domain:dom()};
  const label = action === 'stop' ? '停止' : '再起動';
  document.getElementById('running-batch-title').textContent = '選択した' + targets.length + '件を' + label;
  const note = document.getElementById('running-batch-note');
  note.textContent = action === 'restart' ? (restore ? '前回の起動入力があるプログラムは復元します。' : '現在のROS Domain IDで起動します。') : '';
  document.getElementById('running-batch-targets').replaceChildren(...targets.map(({name}) => {
    const item = document.createElement('li');
    item.textContent = name;
    return item;
  }));
  const confirmButton = document.getElementById('running-batch-confirm');
  confirmButton.textContent = label;
  confirmButton.classList.toggle('danger', action === 'stop');
  selectionDialog.showModal();
}

async function submitSelectedPrograms(batch) {
  selectionPending = batch.action;
  setBulkBusy(batch.action);
  const resultBox = document.getElementById('running-batch-result');
  const label = batch.action === 'stop' ? '停止' : '再起動';
  try {
    const result = await api('/api/programs/bulk', batch);
    if (result.error) throw new Error(result.error);
    const completed = batch.action === 'stop' ? result.stopped : result.started;
    const failed = result.failed || [];
    resultBox.textContent = label + ' ' + completed.length + '件'
      + (failed.length ? ' ／ 未完了 ' + failed.length + '件 — ' + failed.map(item => item.name + '（' + item.error + '）').join('、') : '');
    resultBox.classList.toggle('failed', !!failed.length);
    resultBox.hidden = false;
    for (const name of completed) {
      selectedRunning.delete(name);
      eligibleRunning.delete(name);
    }
  } catch (error) {
    resultBox.textContent = label + '結果を取得できませんでした。一覧で稼働状況を確認してください。';
    resultBox.classList.add('failed');
    resultBox.hidden = false;
    selectedRunning.clear();
  } finally {
    await refresh();
    selectionPending = null;
    setBulkBusy(null);
  }
}

document.getElementById('running-select-all').onchange = event => {
  toggleRunningSelection(eligibleRunning, event.target.checked);
};
document.getElementById('running-selection').addEventListener('click', event => {
  const action = event.target.closest('[data-selection-action]')?.dataset.selectionAction;
  if (action === 'clear') {
    selectedRunning.clear();
    paintRunningSelection();
  } else if (action) {
    openSelectedPrograms(action);
  }
});
document.getElementById('running').addEventListener('change', event => {
  const name = event.target.dataset.selectProgram;
  if (eligibleRunning.has(name)) toggleRunningSelection([[name,eligibleRunning.get(name)]], event.target.checked);
});
document.getElementById('running').addEventListener('click', event => {
  const button = event.target.closest('[data-program-operation]');
  if (!button) return;
  const name = button.closest('.ritem').querySelector('[data-select-program]').dataset.selectProgram;
  switch (button.dataset.programOperation) {
    case 'log': showLog(name); break;
    case 'input': openProgramInput(name); break;
    case 'restart': restartIt(name, button); break;
    case 'stop': stopIt(name, button); break;
  }
});
selectionDialog.addEventListener('cancel', () => {selectedBatch = null;});
selectionDialog.querySelector('form').addEventListener('submit', event => {
  event.preventDefault();
  const batch = selectedBatch;
  selectedBatch = null;
  selectionDialog.close();
  if (event.submitter?.value === 'confirm' && batch && !BULK_BUSY) submitSelectedPrograms(batch);
});
