'use strict';
(() => {
  const page = document.getElementById('page-resources');
  if (!page || document.getElementById('md-monitor')) return;
  const css = document.createElement('link');
  css.rel = 'stylesheet';
  css.href = '/static/md_monitor.css?v=20261209-md-channels';
  document.head.append(css);

  const LABELS = {
    voltage:'駆動電圧', voltage_internal:'MD内部電圧', voltage_5v:'5V電圧',
    current_ch1:'右電流（CH1）', current_ch2:'左電流（CH2）', battery_current_ch1:'右バッテリー電流（CH1）',
    battery_current_ch2:'左バッテリー電流（CH2）', rpm_ch1:'右回転数（CH1）', rpm_ch2:'左回転数（CH2）',
    temperature:'MD温度', fault_flags:'フォルトフラグ', closed_loop:'閉ループ',
    control_sample_valid:'制御サンプル有効', control_dt:'制御周期', target_speed_right:'目標速度 右',
    target_speed_left:'目標速度 左', feedback_speed_right:'実速度 右', feedback_speed_left:'実速度 左',
    error_right:'速度誤差 右', error_left:'速度誤差 左', integral_right:'積分 右', integral_left:'積分 左',
    feedforward_right:'FF 右', feedforward_left:'FF 左', p_term_right:'P項 右', p_term_left:'P項 左',
    i_term_right:'I項 右', i_term_left:'I項 左', output_unlimited_right:'出力無制限 右',
    output_unlimited_left:'出力無制限 左', output_limited_right:'出力制限 右', output_limited_left:'出力制限 左',
    sent_command_ch1:'右送信コマンド（CH1）', sent_command_ch2:'左送信コマンド（CH2）',
    command_write_ok_ch1:'右書込成功（CH1）', command_write_ok_ch2:'左書込成功（CH2）',
    command_age_ch1:'右書込経過（CH1）', command_age_ch2:'左書込経過（CH2）',
    status_flags:'ステータスフラグ', status_flags_valid:'ステータス有効', status_flags_age:'ステータス経過',
    motor_flags_ch1:'右モーターフラグ（CH1）', motor_flags_ch2:'左モーターフラグ（CH2）',
    motor_flags_valid_ch1:'右モーターフラグ有効（CH1）', motor_flags_valid_ch2:'左モーターフラグ有効（CH2）',
    motor_flags_age_ch1:'右モーターフラグ経過（CH1）', motor_flags_age_ch2:'左モーターフラグ経過（CH2）',
    md_output_ch1:'右MD出力（CH1）', md_output_ch2:'左MD出力（CH2）', md_output_valid_ch1:'右MD出力有効（CH1）',
    md_output_valid_ch2:'左MD出力有効（CH2）', md_output_age_ch1:'右MD出力経過（CH1）', md_output_age_ch2:'左MD出力経過（CH2）',
    software_estop:'電子停止', hardware_estop:'物理停止', estop_active:'総合停止',
    low_voltage_stop_active:'低電圧停止中', low_voltage_estop:'低電圧停止',
    limited_target_speed_right:'制限後目標 右', limited_target_speed_left:'制限後目標 左',
    latched_stop_reason_mask:'ラッチ停止理由', last_stop_reason_mask:'最終停止理由',
    last_stop_telemetry_valid:'最終停止テレメトリ有効', last_stop_voltage:'最終停止電圧',
    last_stop_fault_flags:'最終停止フォルト', voltage_trip_threshold:'電圧停止閾値',
    voltage_recovery_threshold:'電圧復帰閾値', latched_stop_reasons:'ラッチ停止理由名',
    last_stop_reasons:'最終停止理由名', last_stop_stamp:'最終停止時刻', header:'ヘッダ',
    control_stamp:'制御時刻', topic:'取得元', age_seconds:'経過時間', stale:'更新停止'
  };
  const CHARTS = [
    {id:'voltage', title:'電圧', unit:'V', fields:[['voltage','駆動','#8aa3ff'],['voltage_internal','内部','#6fd4b2'],['voltage_5v','5V','#d6b56d']]},
    {id:'current', title:'電流', unit:'A', fields:[['current_ch1','右 CH1','#8aa3ff'],['current_ch2','左 CH2','#6fd4b2'],['battery_current_ch1','右BAT CH1','#d6b56d'],['battery_current_ch2','左BAT CH2','#d88eaa']]},
    {id:'rpm', title:'回転数', unit:'rpm', fields:[['rpm_ch1','右 CH1','#8aa3ff'],['rpm_ch2','左 CH2','#6fd4b2']]},
    {id:'speed', title:'速度・追従', unit:'m/s', fields:[['target_speed_left','目標 左','#8aa3ff'],['target_speed_right','目標 右','#6fd4b2'],['feedback_speed_left','実速度 左','#d6b56d'],['feedback_speed_right','実速度 右','#d88eaa']]},
    {id:'output', title:'制御出力', unit:'!G', fields:[['output_limited_left','左出力','#8aa3ff'],['output_limited_right','右出力','#6fd4b2'],['md_output_ch1','右MD CH1','#d6b56d'],['md_output_ch2','左MD CH2','#d88eaa']]},
    {id:'temperature', title:'温度', unit:'°C', fields:[['temperature','MD温度','#d88eaa']]},
    {id:'flags', title:'フラグ', unit:'bit', fields:[['fault_flags','フォルト','#d88eaa'],['status_flags','ステータス','#8aa3ff'],['motor_flags_ch1','右モーター CH1','#6fd4b2'],['motor_flags_ch2','左モーター CH2','#d6b56d']]}
  ];

  const section = document.createElement('section');
  section.id = 'md-monitor';
  section.className = 'md-monitor surface';
  section.setAttribute('aria-label', 'Roboteq MD テレメトリ');
  section.innerHTML = `<details class="md-monitor-details" id="md-monitor-details" open><summary class="md-head"><div><p class="eyebrow">MOTOR DRIVER</p><h2>Roboteq MD</h2><p id="md-summary">接続を待っています</p><p class="md-channel-map">CH1 ＝ 右車輪 ／ CH2 ＝ 左車輪</p></div><span id="md-state" class="md-state" data-tone="unknown">未取得</span></summary><div class="md-body">
    <div class="md-cards">
      <article class="md-card"><small>駆動電圧</small><strong id="md-voltage">—</strong><span id="md-voltage-detail">内部 — / 5V —</span></article>
      <article class="md-card"><small>電流（右CH1 / 左CH2）</small><strong id="md-current">—</strong><span id="md-current-detail">右CH1 — / 左CH2 —</span></article>
      <article class="md-card"><small>回転数（右CH1 / 左CH2）</small><strong id="md-rpm">—</strong><span id="md-rpm-detail">右CH1 — / 左CH2 —</span></article>
      <article class="md-card"><small>温度</small><strong id="md-temperature">—</strong><span id="md-temperature-detail">MD温度</span></article>
      <article class="md-card"><small>状態</small><strong id="md-estop">—</strong><span id="md-state-detail">閉ループ —</span></article>
      <article class="md-card"><small>フォルト</small><strong id="md-faults">—</strong><span id="md-fault-detail">フラグ</span></article>
    </div>
    <div class="md-chart-grid" id="md-charts"></div>
    <details class="md-data-details" id="md-data-details"><summary>MDの全データ <small>RoboteqStatus / RoboteqDiagnostics</small></summary><div class="md-data-grid"><section><h3>RoboteqStatus</h3><div id="md-status-data" class="md-data-table"></div></section><section><h3>RoboteqDiagnostics</h3><div id="md-diag-data" class="md-data-table"></div></section></div></details>
    </div></details>`;
  const statusRow = page.querySelector('.resource-status-row');
  if (statusRow) statusRow.after(section); else page.prepend(section);
  const $ = id => document.getElementById(id);

  function bindDetails(element, key, defaultOpen = true) {
    if (!element) return;
    try {
      const saved = localStorage.getItem(key);
      element.open = saved === null ? defaultOpen : saved === '1';
    } catch (error) { element.open = defaultOpen; }
    element.addEventListener('toggle', () => {
      try { localStorage.setItem(key, element.open ? '1' : '0'); } catch (error) {}
    });
  }
  bindDetails($('md-monitor-details'), 'sirius-md-monitor-open', true);
  bindDetails($('md-data-details'), 'sirius-md-data-open', false);

  for (const config of CHARTS) {
    const card = document.createElement('details');
    card.className = 'md-chart-card';
    card.id = 'md-chart-card-' + config.id;
    card.open = true;
    card.innerHTML = `<summary class="md-chart-head"><h3>${config.title} <small>${config.unit}</small></h3><div class="md-legend">${config.fields.map(([key,label,color]) => `<span><i style="background:${color}"></i>${label} <b id="md-legend-${config.id}-${key}">—</b></span>`).join('')}</div></summary><div class="md-chart" id="md-chart-${config.id}"><span class="md-chart-empty">履歴を待っています</span></div><div class="md-chart-axis"><span>120秒前</span><span>現在</span></div>`;
    document.getElementById('md-charts').append(card);
    bindDetails(card, 'sirius-md-chart-' + config.id + '-open', true);
  }

  let latest = null, busy = false, lastPoll = 0;
  const finite = value => typeof value === 'number' && Number.isFinite(value);
  const num = (value, digits=2, unit='') => finite(value) ? value.toFixed(digits) + unit : '—';
  const bool = value => value === true ? 'ON' : value === false ? 'OFF' : '—';
  const hex = value => Number.isInteger(value) ? '0x' + (value >>> 0).toString(16).toUpperCase() : '—';
  const chartValue = (value, unit) => {
    if (!finite(value)) return '—';
    if (unit === 'bit') return hex(value);
    return value.toFixed(unit === 'rpm' ? 0 : 2) + (unit ? ' ' + unit : '');
  };
  const isVisible = () => typeof window.isPageVisible === 'function' ? window.isPageVisible('resources') : document.body.dataset.page === 'resources';

  function setText(id, text) { const el = $(id); if (el && el.textContent !== text) el.textContent = text; }

  function render(data) {
    latest = data;
    const s = data.status || {}, d = data.diagnostics || {};
    const state = data.state || 'waiting';
    const label = {live:'LIVE', stale:'更新停止', waiting:'受信待ち', connecting:'接続待ち', receiver_error:'受信エラー'}[state] || '未取得';
    const stateEl = $('md-state'); stateEl.textContent = label; stateEl.dataset.tone = state === 'live' ? 'ok' : state === 'stale' ? 'warn' : 'unknown';
    const ages = [s.age_seconds, d.age_seconds].filter(finite);
    const age = ages.length ? Math.max(...ages) : null;
    setText('md-summary', state === 'live' ? 'RoboteqStatus / Diagnostics を受信中' : state === 'stale' ? '更新が止まっています' : '受信を待っています');
    setText('md-voltage', num(s.voltage, 2, ' V'));
    setText('md-voltage-detail', '内部 ' + num(s.voltage_internal, 2, ' V') + ' / 5V ' + num(s.voltage_5v, 2, ' V'));
    const current = finite(s.current_ch1) && finite(s.current_ch2) ? s.current_ch1 + s.current_ch2 : null;
    setText('md-current', num(current, 2, ' A'));
    setText('md-current-detail', '右CH1 ' + num(s.current_ch1, 2, ' A') + ' / 左CH2 ' + num(s.current_ch2, 2, ' A'));
    setText('md-rpm', num(s.rpm_ch1, 0) + ' / ' + num(s.rpm_ch2, 0));
    setText('md-rpm-detail', '右CH1 ' + num(s.rpm_ch1, 0, ' rpm') + ' / 左CH2 ' + num(s.rpm_ch2, 0, ' rpm'));
    setText('md-temperature', num(s.temperature, 1, ' °C'));
    setText('md-temperature-detail', 'MD温度');
    setText('md-estop', d.estop_active === true ? '停止中' : d.estop_active === false ? '通常' : '—');
    setText('md-state-detail', '閉ループ ' + bool(d.closed_loop) + ' / 制御周期 ' + num(d.control_dt, 3, ' s'));
    setText('md-faults', hex(s.fault_flags));
    setText('md-fault-detail', (d.status_flag_labels || []).join(', ') || 'フラグ');
    const sample = (data.history || []).at(-1) || {};
    for (const config of CHARTS) {
      for (const [key] of config.fields) {
        const value = finite(sample[key]) ? sample[key] : finite(s[key]) ? s[key] : finite(d[key]) ? d[key] : null;
        setText('md-legend-' + config.id + '-' + key, chartValue(value, config.unit));
      }
    }
    renderCharts(data.history || []);
    renderTable($('md-status-data'), s);
    renderTable($('md-diag-data'), d);
  }

  function renderCharts(history) {
    for (const config of CHARTS) {
      const target = $('md-chart-' + config.id);
      if (!target) continue;
      const usable = history.filter(item => config.fields.some(([key]) => finite(item[key])));
      if (usable.length < 2) {
        target.innerHTML = '<span class="md-chart-empty">履歴を待っています</span>';
        continue;
      }
      const W = 600, H = 110, left = 4, right = 4, top = 7, bottom = 7;
      const now = usable[usable.length - 1].timestamp;
      const start = Math.max(usable[0].timestamp, now - 120);
      const values = usable.flatMap(item => config.fields.map(([key]) => item[key]).filter(finite));
      let min = Math.min(...values), max = Math.max(...values);
      if (min === max) { const pad = Math.max(Math.abs(min) * .05, 1); min -= pad; max += pad; }
      const x = t => left + Math.max(0, Math.min(1, (t - start) / Math.max(1, now - start))) * (W - left - right);
      const y = value => top + (1 - (value - min) / (max - min)) * (H - top - bottom);
      let svg = `<svg viewBox="0 0 ${W} ${H}" preserveAspectRatio="none" role="img" aria-label="${config.title}の履歴">`;
      for (const ratio of [0, .5, 1]) {
        const yy = top + ratio * (H - top - bottom);
        svg += `<line x1="${left}" y1="${yy}" x2="${W - right}" y2="${yy}" stroke="var(--line)" stroke-width=".7" stroke-dasharray="3 5"/>`;
      }
      for (const [key, label, color] of config.fields) {
        const points = usable.filter(item => finite(item[key])).map(item => `${x(item.timestamp).toFixed(1)},${y(item[key]).toFixed(1)}`);
        if (points.length > 1) svg += `<polyline points="${points.join(' ')}" fill="none" stroke="${color}" stroke-width="1.7" vector-effect="non-scaling-stroke"/>`;
      }
      const axis = value => Math.abs(value) >= 1000 ? value.toFixed(0) : Math.abs(value) >= 10 ? value.toFixed(1) : value.toFixed(2);
      svg += `<text x="${left + 2}" y="${top + 7}" fill="var(--faint)" font-size="7">${axis(max)}</text>`;
      svg += `<text x="${left + 2}" y="${H - bottom - 2}" fill="var(--faint)" font-size="7">${axis(min)}</text>`;
      svg += '</svg>';
      target.innerHTML = svg;
    }
  }

  function formatValue(value) {
    if (value === null || value === undefined) return '—';
    if (typeof value === 'boolean') return value ? 'ON' : 'OFF';
    if (typeof value === 'number') return Number.isFinite(value) ? (Number.isInteger(value) ? String(value) : value.toFixed(4).replace(/0+$/, '').replace(/\.$/, '')) : '—';
    if (Array.isArray(value)) return value.length ? value.join(', ') : '（なし）';
    if (typeof value === 'object') return JSON.stringify(value);
    return String(value);
  }

  function renderTable(target, data) {
    if (!target) return;
    target.replaceChildren();
    if (!data || !Object.keys(data).length) {
      const empty = document.createElement('p'); empty.className = 'md-data-empty'; empty.textContent = '受信待ち'; target.append(empty); return;
    }
    for (const [key, value] of Object.entries(data)) {
      if (key === 'topic' || key === 'age_seconds' || key === 'stale') continue;
      const row = document.createElement('div'); row.className = 'md-data-row';
      const dt = document.createElement('span'); dt.textContent = LABELS[key] || key;
      const dd = document.createElement('strong'); dd.textContent = formatValue(value);
      row.append(dt, dd); target.append(row);
    }
  }

  async function poll(force=false) {
    if (busy || document.hidden || (!force && !isVisible())) return;
    if (!force && Date.now() - lastPoll < 900) return;
    busy = true; lastPoll = Date.now();
    try {
      const response = await fetch('/api/md', {cache:'no-store', signal:AbortSignal.timeout(4000)});
      const data = await response.json();
      if (!response.ok) throw new Error(data.error === 'auth' ? 'ログインが必要です' : (data.error || 'MDデータを取得できません'));
      render(data);
    } catch (error) {
      if (!latest) {
        const state = $('md-state'); state.textContent = error.name === 'AbortError' ? 'タイムアウト' : '接続待ち'; state.dataset.tone = 'unknown';
        setText('md-summary', error.message || 'MDデータを取得できません');
      }
    } finally { busy = false; }
  }

  setInterval(() => { if (isVisible()) poll(); }, 1000);
  document.addEventListener('visibilitychange', () => { if (!document.hidden && isVisible()) poll(true); });
  if (isVisible()) poll(true);
})();
