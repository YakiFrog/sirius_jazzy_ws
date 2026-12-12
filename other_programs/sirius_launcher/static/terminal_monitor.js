'use strict';

const TerminalMonitor = (() => {
  const programs = new Set(['nav2_real','mv_goal']);
  const ansi = /\x1b(?:\[[0-?]*[ -\/]*[@-~]|\][^\x07]*(?:\x07|\x1b\\))/g;
  const entryPattern = /\[(DEBUG|INFO|WARN|ERROR|FATAL)\]\s+\[(\d+(?:\.\d+)?)\]\s+\[([^\]]+)\]:\s*(.*)$/;
  const logLabels = [
    [/Costmap timed out waiting for update/i, 'コストマップ更新待ちで時間切れ'],
    [/Failed to create a plan/i, '経路生成に失敗'],
    [/Exceeded time allowance before reaching the Spin goal/i, '旋回が時間切れ'],
    [/Collision Ahead/i, '進行方向に障害物'],
    [/Control loop missed its desired rate/i, '制御周期の遅延'],
    [/the timestamp on the message is earlier than all the data in the transform cache/i, 'センサー時刻がTFより古い'],
    [/Managed nodes are active|走行サーバーが有効/, '走行サーバーが有効'],
    [/^Loading yaml file:/, '地図設定を読み込み中'],
    [/^Read map /, '地図を読み込みました'],
  ];

  function waypointActions(waypoint) {
    if (!waypoint) return '—';
    const actions = [];
    if (waypoint.rotate) actions.push('旋回 ' + waypoint.rotate + '°');
    if (waypoint.wait_time > 0) actions.push('待機 ' + waypoint.wait_time + ' s');
    if (waypoint.stop) actions.push('停止');
    if (waypoint.person_area) actions.push('人物探索');
    if (waypoint.change_map) actions.push('地図切替 ' + waypoint.change_map);
    if (waypoint.initial_pose) actions.push('初期姿勢');
    if (waypoint.navigation_mode) actions.push(`走行モード ${waypoint.navigation_mode}`);
    if (waypoint.e_stop === true || waypoint.e_stop === false) actions.push('電子停止 ' + (waypoint.e_stop ? 'ON' : 'OFF'));
    if (waypoint.speech) actions.push('発話');
    return actions.join(' / ') || 'なし';
  }

  class LiveLog {
    constructor(program) {
      this.program = program;
      this.reset();
    }

    reset() {
      this.pending = '';
      this.route = '';
      this.map = '';
      this.pendingMap = '';
      this.loop = false;
      this.wp = null;
      this.index = null;
      this.total = null;
      this.distance = null;
      this.distanceAt = 0;
      this.phase = '状態取得待ち';
      this.alerts = [];
      this.info = [];
    }

    feed(chunk, now = Date.now()) {
      const lines = (this.pending + chunk).split('\n');
      this.pending = lines.pop().slice(-8192);
      for (const raw of lines) {
        const line = raw.replace(ansi, '').trim();
        const match = entryPattern.exec(line);
        if (!match) {
          if (this.program === 'nav2_real' && /^\[(ERROR|FATAL)\]/.test(line)) {
            const header = /^\[(ERROR|FATAL)\]\s*/.exec(line);
            this.append(this.alerts, {level:header[1], time:null, node:'launch', message:line.slice(header[0].length)}, now);
          }
          continue;
        }
        const [,level, time, node, message] = match;
        if (this.program === 'nav2_real') this.navLog({level, time, node, message}, now);
        else if (node.endsWith('nav2_goal_client')) {
          const stamped = Number(time)*1000;
          this.waypointLog(message, stamped >= 1e12 && stamped <= now+60000 ? stamped : now);
        }
      }
    }

    append(list, entry, now) {
      const label = logLabels.find(([pattern]) => pattern.test(entry.message))?.[1] || entry.message;
      const detail = /^\[([^\]]+)\]/.exec(entry.message)?.[1] || '';
      const signature = JSON.stringify([entry.level, entry.node, detail, entry.level === 'INFO' ? entry.message : label]);
      const time = entry.time === null ? now / 1000 : Number(entry.time);
      const index = list.findIndex(item => item.signature === signature && time >= item.lastAt && time - item.lastAt <= 30);
      const previous = index < 0 ? null : list.splice(index, 1)[0];
      const key = previous?.key ?? JSON.stringify([signature, entry.time, now]);
      list.unshift({...entry, label, signature, key, lastAt:time, count:(previous?.count ?? 0) + 1});
      if (list.length > 18) list.pop();
    }

    navLog(entry, now) {
      const {node, message, level} = entry;
      if (node === 'map_io') {
        const load = /^Loading yaml file:\s+(.+\.ya?ml)$/i.exec(message);
        if (load) this.pendingMap = load[1];
        if (this.pendingMap && message.startsWith('Read map ')) {
          this.map = this.pendingMap;
          this.pendingMap = '';
        }
      }
      if (this.pendingMap && (level === 'ERROR' || level === 'FATAL') && /map_(io|server)$/.test(node)) {
        this.pendingMap = '';
      }
      if (/Managed nodes are active|走行サーバーが有効/.test(message)) this.phase = '起動完了';
      if (level === 'INFO') this.append(this.info, entry, now);
      else if (level !== 'DEBUG') this.append(this.alerts, entry, now);
    }

    waypointLog(message, now) {
      const route = /^InitialPose設定読込:\s+(.+?\.ya?ml)\s+\/\s+周回=(True|False)\b/i.exec(message);
      if (route) {
        this.route = route[1];
        this.loop = route[2].toLowerCase() === 'true';
        this.wp = this.index = this.total = this.distance = null;
        this.phase = 'ルート読込済み';
        return;
      }
      const started = /^Starting Nav2GoalClient: (\d+) waypoints from '(.+?\.ya?ml)',/.exec(message);
      if (started && !this.route) {
        this.total = +started[1];
        this.route = started[2];
        this.phase = 'ルート読込済み';
        return;
      }
      const tracking = /^\[WP:(-?\d+)\]\s+\(?(\d+)\/(\d+)\)?\s+(.*)$/.exec(message);
      if (tracking) {
        const [, wp, index, total, detail] = tracking;
        if (+wp !== this.wp || +index !== this.index) {
          this.distance = null;
          this.distanceAt = 0;
          this.phase = 'ゴールを追跡中';
        }
        this.wp = +wp;
        this.index = +index;
        this.total = +total;
        const distance = /\bdist=([\d.]+)m\b/.exec(detail);
        if (distance && Number.isFinite(+distance[1])) {
          this.distance = +distance[1];
          this.distanceAt = now;
        }
        if (/navigation cancelled/.test(detail)) this.phase = '中止';
        else if (/navigation paused/.test(detail)) this.phase = '一時停止';
        else if (/held for person search/.test(detail)) this.phase = '人物探索';
        else if (detail.startsWith('reached')) this.phase = 'WP到達';
        else if (detail.startsWith('->') || detail.startsWith('dist=')) this.phase = 'ゴールを追跡中';
      }
      const complete = /^All (\d+) waypoints completed\./.exec(message);
      if (complete) {
        this.total = +complete[1];
        this.index = null;
        this.distance = null;
        this.phase = 'ゴール到達';
      } else if (/waiting for map and InitialPose/i.test(message)) {
        this.phase = '地図切替中';
        this.distance = null;
      } else if (/^Starting wait for /.test(message)) {
        this.phase = 'WPで待機中';
      } else if (/^Waiting for action server/.test(message)) {
        this.phase = 'Nav2待機中';
      }
    }
  }

  const filename = path => path.split('/').pop() || '—';
  const named = (tag, className, text) => {
    const element = document.createElement(tag);
    element.className = className;
    if (text !== undefined) element.textContent = text;
    return element;
  };
  const readRoute = async path => {
    // The existing authenticated Map Editor endpoint scopes reads to waypoint files.
    if (!path.includes('/maps_waypoints/waypoints/')) return null;
    const response = await api('/api/map-editor/waypoints?path=' + encodeURIComponent(path));
    return Array.isArray(response.document?.waypoints) ? response.document.waypoints : null;
  };
  const routePhases = {
    running:'走行中', paused:'一時停止中', cancelling:'Nav2の停止を確認中…',
    waiting:'ウェイポイントで待機中', person_hold:'人物探索で停止中',
    map_change:'地図切替中', initial_pose:'初期姿勢を設定中', mode_change:'走行モードを適用中',
    cancelled:'ルートは取り消されました',
  };

  class WaypointControls {
    constructor() {
      this.element = named('div', 'terminal-waypoint-controls');
      this.choose = named('div', 'terminal-waypoint-choose');
      this.choose.hidden = true;
      this.status = named('div', 'terminal-waypoint-status');
      this.status.setAttribute('role', 'status');
      this.picker = named('select', '');
      this.picker.setAttribute('aria-label', '移動先のウェイポイント');
      this.picker.onchange = () => this.paint();
      this.pause = this.button('一時停止', () => this.request('route_pause'));
      this.resume = this.button('再開', () => this.request('route_resume'));
      this.open = this.button('指定WPへ', () => this.togglePicker());
      this.open.setAttribute('aria-expanded', 'false');
      this.go = this.button('選んだWPから走行', () => this.request('goto'));
      this.choose.append(this.picker, this.go);
      const buttons = named('div', 'terminal-waypoint-buttons');
      buttons.append(this.pause, this.resume, this.open);
      this.element.append(buttons, this.choose, this.status);
      this.clear();
    }

    button(label, click) {
      const button = named('button', '', label);
      button.type = 'button';
      button.onclick = click;
      return button;
    }

    clear() {
      this.generation = (this.generation || 0) + 1;
      this.busy = false;
      this.route = null;
      this.running = false;
      this.choose.hidden = true;
      this.open.setAttribute('aria-expanded', 'false');
      this.status.textContent = '';
      this.paint();
    }

    paint() {
      this.pause.disabled = this.resume.disabled = this.open.disabled = !this.running || this.busy;
      this.picker.disabled = this.go.disabled = true;
      if (this.running && !this.busy && this.route?.can_go_to) {
        this.picker.disabled = false;
        this.go.disabled = !this.picker.value;
      }
    }

    togglePicker() {
      this.choose.hidden = !this.choose.hidden;
      this.open.setAttribute('aria-expanded', String(!this.choose.hidden));
      if (!this.choose.hidden) this.request('route_state');
    }

    async request(command, retries = 4) {
      if (!this.running || this.busy) return;
      const domain = dom();
      if (command === 'goto' && (!this.route?.can_go_to || domain !== this.routeDomain || !this.picker.value)) {
        this.status.textContent = '現在のルートを確認して選び直してください';
        return;
      }
      const generation = ++this.generation;
      this.busy = true;
      this.paint();
      const payload = {command, domain};
      if (command === 'goto') Object.assign(payload, {route_id:this.route.route_id, index:Number(this.picker.value)});
      this.status.textContent = 'mv_goalに確認中…';
      try {
        const response = await fetch('/api/navigation_control', {
          method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify(payload),
          signal:AbortSignal.timeout(14000),
        });
        const data = await response.json();
        if (this.generation !== generation) return;
        if (data.route_id) this.showRoute(data, domain);
        else this.route = null;
        if (!response.ok || !data.ok) throw new Error(data.error || '指令の結果を確認できませんでした');
        this.status.textContent = command === 'goto' ? '選んだWPへ走行指令を送信しました' :
          command === 'route_resume' ? '再開指令を送信しました' :
          data.phase === 'running' && !this.choose.hidden ? 'ウェイポイントを選ぶには一時停止してください' :
          routePhases[data.phase] || '';
        if (command === 'goto') {
          this.choose.hidden = true;
          this.open.setAttribute('aria-expanded', 'false');
        }
        if (data.phase === 'cancelling' && retries > 0) setTimeout(() => {
          if (this.generation === generation && domain === dom()) {
            this.request('route_state', retries - 1);
          }
        }, 500);
      } catch (error) {
        if (this.generation === generation) this.status.textContent = error.message || '指令の結果を確認できませんでした';
      } finally {
        if (this.generation === generation) {
          this.busy = false;
          this.paint();
        }
      }
    }

    showRoute(route, domain) {
      const previous = this.route?.route_id === route.route_id ? this.picker.value : '';
      this.route = route;
      this.routeDomain = domain;
      this.picker.replaceChildren(
        new Option(filename(route.route) + ' の移動先を選択', ''),
        ...route.waypoint_numbers.map((number, index) => new Option(
          'WP ' + number + '（' + (index+1) + ' / ' + route.waypoint_numbers.length + '）' +
          (index+1 === route.current_index ? ' · 現在の目標' : ''), index+1
        )),
      );
      this.picker.value = previous;
    }
  }

  class MonitorView {
    constructor(program, parent) {
      this.program = program;
      this.log = new LiveLog(program);
      this.element = named('div', 'terminal-monitor');
      this.element.hidden = true;
      this.element.setAttribute('aria-label', program + ' モニター');
      this.summary = named('div', 'terminal-monitor-summary');
      this.body = named('div', 'terminal-monitor-body');
      if (program === 'nav2_real') {
        this.element.classList.add('terminal-monitor-nav2');
        this.alertList = this.logSection('ERROR / WARN');
        this.infoList = this.logSection('INFO');
      }
      this.element.append(this.summary, this.body);
      if (program === 'mv_goal') {
        this.controls = new WaypointControls();
        this.element.classList.add('terminal-monitor-waypoint');
        this.body.before(this.controls.element);
      }
      parent.append(this.element);
      this.routePath = '';
      this.routeData = null;
      this.routeLoad = 0;
      this.renderKey = '';
    }

    reset() {
      this.log.reset();
      this.controls?.clear();
      this.routePath = '';
      this.routeData = null;
      this.routeLoad++;
      this.renderKey = '';
    }

    render(status) {
      if (this.element.hidden) return;
      this.lastStatus = status;
      if (this.controls) {
        const running = status?.running === true && !status.input_waiting;
        if (!running && this.controls.running) this.controls.clear();
        this.controls.running = running;
        this.controls.paint();
      }
      const log = this.log;
      if (this.routePath !== log.route) {
        const path = this.routePath = log.route;
        const load = ++this.routeLoad;
        this.routeData = null;
        if (path) readRoute(path).then(data => {
          if (this.routeLoad !== load) return;
          this.routeData = data;
          this.render(this.lastStatus);
        }).catch(() => {});
      }
      const phase = status?.running === false ? '終了' : log.phase;
      const distance = log.distance !== null && Date.now()-log.distanceAt <= 5000 ? log.distance.toFixed(2) + ' m' : '—';
      const key = JSON.stringify([log.route,log.map,log.pendingMap,phase,log.wp,log.index,log.total,log.loop,distance,this.routeData?.[log.index-1],log.alerts,log.info]);
      if (key === this.renderKey) return;
      this.renderKey = key;
      const file = this.program === 'nav2_real' ? log.pendingMap || log.map : log.route;
      const fileLabel = this.program === 'nav2_real' ? (log.pendingMap ? '地図読込中' : '使用中の地図') : 'ウェイポイント';
      const source = named('strong', 'terminal-monitor-file', filename(file));
      source.title = file;
      this.summary.replaceChildren(named('span','terminal-monitor-label',fileLabel), source, named('span','terminal-monitor-phase',phase));
      if (this.program === 'nav2_real') {
        this.updateEvents(this.alertList, log.alerts);
        this.updateEvents(this.infoList, log.info);
      } else {
        const position = named('div','terminal-monitor-fields');
        const target = log.wp === null ? 'WP —' : 'WP ' + log.wp
          + (log.index === null ? '' : '  [' + log.index + '/' + log.total + ']');
        position.append(named('span','',target),named('span','','WPまで  ' + distance));
        this.summary.append(position);
        const passed = phase === 'ゴール到達' || log.phase === 'ゴール到達' ? log.total : log.index === null ? null : Math.max(0,log.index-1);
        const progress = passed === null || !log.total ? null : Math.min(100,Math.floor(passed * 100/log.total));
        const filled = progress === null ? 0 : Math.floor(progress/5);
        const gauge = named('code','terminal-monitor-gauge','['+'#'.repeat(filled)+'-'.repeat(20-filled)+']  '+(progress === null ? '—' : progress+'%'));
        if (progress !== null) gauge.setAttribute('aria-label','経路上の進捗 '+progress+'パーセント');
        const caption = 'ゴール進捗 · WP順' + (log.loop ? '（周回）' : '');
        const route = this.block(caption, gauge);
        const waypoint = this.routeData?.[log.index-1];
        const actions = waypoint && Number(waypoint.number) === log.wp ? waypointActions(waypoint) : log.wp === null ? '—' : '未取得';
        this.body.replaceChildren(route, this.block('到達時の設定アクション', named('div','',actions)));
      }
    }

    block(label, body) {
      const el = named('section','terminal-monitor-section');
      el.append(named('h3','','+-- '+label),body);
      return el;
    }

    logSection(title) {
      const list = named('ul','terminal-monitor-events');
      list.setAttribute('aria-label', title);
      this.body.append(this.block(title, list));
      return list;
    }

    updateEvents(list, events) {
      if (list.events?.length === events.length && events.every((item, index) => item === list.events[index])) return;
      list.events = events.slice();
      const scroll = list.scrollTop;
      const focused = list.contains(document.activeElement) ? document.activeElement.parentElement?.dataset.key : null;
      const expanded = new Set(Array.from(list.querySelectorAll('details[open]'), row => row.dataset.key));
      const rows = document.createDocumentFragment();
      let restoreFocus;
      for (const item of events) {
        const time = item.time === null ? '--:--:--' : new Date(Number(item.time)*1000).toLocaleTimeString('ja-JP',{hour12:false, hour:'2-digit', minute:'2-digit', second:'2-digit'});
        const row = named('li','');
        const detail = named('details','');
        detail.dataset.key = item.key;
        detail.open = expanded.has(item.key);
        const summary = named('summary','terminal-monitor-event');
        const label = named('span','terminal-monitor-message',item.label);
        label.title = item.node+' · '+item.message;
        summary.append(named('time','terminal-monitor-time',time),
          named('span','terminal-monitor-level '+item.level.toLowerCase(),item.level), label);
        if (item.count > 1) summary.append(named('span','terminal-monitor-repeat','×'+item.count));
        detail.append(summary, named('div','terminal-monitor-detail', item.node+'\n'+item.message));
        row.append(detail);
        rows.append(row);
        if (focused === item.key) restoreFocus = summary;
      }
      if (!events.length) rows.append(named('li','terminal-monitor-empty','—'));
      list.replaceChildren(rows);
      restoreFocus?.focus({preventScroll:true});
      list.scrollTop = scroll;
    }
  }

  return {supports: program => programs.has(program), MonitorView, LiveLog, waypointActions};
})();

if (typeof module === 'object' && module.exports) module.exports = TerminalMonitor;
