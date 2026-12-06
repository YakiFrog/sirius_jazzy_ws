const {test} = require('node:test');
const assert = require('node:assert/strict');
const {LiveLog, waypointActions} = require('../static/terminal_monitor.js');

const logLine = (level, node, text) => `[${level}] [1796487534.023] [${node}]: ${text}\r\n`;

test('incremental colorized logs track route, waypoint number, distance, and completion', () => {
  const log = new LiveLog('mv_goal');
  const line = '\x1b[0m' + logLine('INFO','nav2_goal_client',
    'InitialPose設定読込: /home/sirius/sirius_jazzy_ws/maps_waypoints/waypoints/a room/test.yaml / 周回=True / 1点');
  log.feed(line.slice(0, 70));
  assert.equal(log.route, '');
  log.feed(line.slice(70));
  assert.equal(log.loop, true);
  assert.match(log.route, /a room\/test\.yaml$/);
  log.feed(logLine('INFO','nav2_goal_client','[WP:39] 2/5 -> pos=(1,2) yaw=0'));
  log.feed(logLine('INFO','nav2_goal_client','[WP:39] (2/5) dist=1.80m'), 1796487535000);
  assert.deepEqual([log.wp,log.index,log.total,log.distance,log.distanceAt],[39,2,5,1.8,1796487534023]);
  log.feed(logLine('INFO','nav2_goal_client','[WP:39] (2/5) navigation paused; holding position.'));
  assert.equal(log.phase, '一時停止');
  log.feed(logLine('INFO','nav2_goal_client','[WP:42] (3/5) reached (thr=2.00m) dist=0.80m'));
  assert.equal(log.phase,'WP到達');
  log.feed(logLine('INFO','nav2_goal_client','All 5 waypoints completed. Exiting node...'));
  assert.equal(log.phase,'ゴール到達');
  assert.equal(log.distance,null);
  log.reset();
  assert.equal(log.wp,null);
});

test('map names update only when a map is read and diagnostics are split by level', () => {
  const log = new LiveLog('nav2_real');
  log.feed(logLine('INFO','map_io','Loading yaml file: /maps/first.yaml'));
  assert.equal(log.pendingMap,'/maps/first.yaml');
  assert.equal(log.map,'');
  log.feed(logLine('INFO','map_io','Read map /maps/first.pgm: 800 X 300 map @ 0.05 m/cell'));
  log.feed(logLine('INFO','map_io','Loading yaml file: /maps/invalid.yaml'));
  log.feed(logLine('ERROR','map_io','Failed to load invalid.yaml'));
  log.feed(logLine('WARN','controller_server','Control loop missed its desired rate'));
  log.feed(logLine('WARN','controller_server','Control loop missed its desired rate'));
  assert.equal(log.pendingMap,'');
  assert.equal(log.map,'/maps/first.yaml');
  assert.equal(log.alerts[0].count,2);
  assert.deepEqual(log.alerts.map(item=>item.level),['WARN','ERROR']);
  assert.ok(log.info.every(item=>item.level==='INFO'));
});

test('configured actions retain explicit e-stop release and distinguish empty actions', () => {
  assert.equal(waypointActions({rotate:90, wait_time:2, e_stop:false}), '旋回 90° / 待機 2 s / 電子停止 OFF');
  assert.equal(waypointActions({e_stop:null}), 'なし');
});

test('interleaved repeats are grouped by diagnostic and node within 30 seconds', () => {
  const log = new LiveLog('nav2_real');
  const warning = (time, node, message) => log.feed(`[WARN] [${time}] [${node}]: ${message}\n`);
  const timeout = 'Costmap timed out waiting for update';
  warning(100, 'planner_server', '[plan] (1, 2) '+timeout);
  warning(101, 'planner_server', '[plan] ActionServer Aborting handle');
  warning(102, 'controller_server', timeout);
  warning(103, 'planner_server', '[plan] (3, 4) '+timeout);
  assert.deepEqual(log.alerts.map(item=>item.count), [2,1,1]);
  assert.equal(log.alerts[0].label, 'コストマップ更新待ちで時間切れ');
  assert.match(log.alerts[0].message, /3, 4/);
  warning(140, 'planner_server', '[plan] '+timeout);
  assert.deepEqual(log.alerts.map(item=>item.count), [1,2,1,1]);
  assert.notEqual(log.alerts[0].key, log.alerts[1].key);
});
