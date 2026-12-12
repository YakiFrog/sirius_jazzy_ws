"""Read-only navigation telemetry and lifecycle queries. Never changes state."""
import math
import threading
import time
from lifecycle_protocol import NODES as LIFECYCLE_NODES

PREFLIGHT_NODES = ('bt_navigator', 'planner_server', 'controller_server',
                   'amcl', 'map_server', 'velocity_smoother', 'collision_monitor')


class WaitPathAnnouncements:
    """Convert WaitPath transitions into short, read-only voice notifications."""

    WAIT = 'waitpath_wait'
    TURN = 'waitpath_turn'

    def __init__(self, announce):
        self.announce = announce
        self.hold_since = None
        self.escape_since = None
        self.last_spoken = {}
        self.announced = False

    def ingest(self, name, message, now):
        if name != 'controller_server':
            return
        if message.startswith('WaitPath clear:'):
            self.hold_since = self.escape_since = None
            self.announced = False
        elif message.startswith('WaitPath holding: collision predicted'):
            self.hold_since = now
            self.escape_since = None
            self.announced = False
        elif message.startswith('WaitPath escape turn:') and self.hold_since is not None:
            self.escape_since = now

    def rotation_confirmed(self, now, command, odom):
        if command is None or odom is None:
            return False
        for seen_at, velocity in (command, odom):
            if not (self.escape_since <= seen_at <= now and now - seen_at <= .35):
                return False
            x, yaw = velocity['x'], velocity['yaw']
            if x is None or yaw is None or abs(x) > .05 or abs(yaw) < .04:
                return False
        return command[1]['yaw'] * odom[1]['yaw'] > 0

    def poll(self, now, command=None, odom=None):
        if self.hold_since is None or self.announced:
            return
        if self.escape_since is not None and self.rotation_confirmed(now, command, odom):
            text = self.TURN
        elif self.escape_since is not None and now - self.escape_since < 1.2:
            return
        elif now - self.hold_since < .6:
            return
        else:
            text = self.WAIT
        self.announced = True
        if now - self.hold_since < 3 and now - self.last_spoken.get(text, -math.inf) >= 15:
            self.last_spoken[text] = now
            self.announce(text)


class NavigationState:
    def __init__(self):
        self.values = {}
        self.lifecycle_history=[]
        self.lifecycle_since={}

    def ingest(self, key, value, now):
        if key.startswith('lifecycle/') and isinstance(value,dict):
            previous=self.values.get(key)
            if previous is None or previous[1].get('id')!=value.get('id') or previous[1].get('label')!=value.get('label'):
                self.lifecycle_since[key]=now
                self.lifecycle_history.insert(0,{'node':key[len('lifecycle/'):],**value,'time':time.time()})
                del self.lifecycle_history[60:]
        self.values[key] = (now, value)

    def snapshot(self, now):
        def entry(key, stale_after=3):
            item = self.values.get(key)
            age = None if item is None else max(0, now-item[0])
            return {'age': age, 'fresh': age is not None and age < stale_after,
                    'value': item[1] if item else None}
        data = {key: entry(key) for key in (
            'goal', 'path', 'nav', 'safe', 'output', 'lock', 'driver', 'motion', 'event')}
        def fresh_value(key):
            return data[key]['value'] if data[key]['fresh'] else None
        nav, safe = fresh_value('nav'), fresh_value('safe')
        driver, lock = fresh_value('driver'), fresh_value('lock')
        mismatch = (bool(safe and safe['moving']) and lock is True
                    and driver is False and not data['output']['fresh'])
        if mismatch:
            summary = '停止状態の不一致：Roboteq解除済み・muxロック中・最終速度出力なし'
        elif driver is True:
            summary = 'Roboteqの緊急停止が有効です'
        elif lock is True:
            summary = 'muxの停止ロックが有効です'
        elif safe and safe['moving'] and not data['output']['fresh']:
            summary = 'mux入力あり・最終速度出力なし。経路や接続状態の確認が必要です'
        elif nav and nav['moving'] and not (safe and safe['moving']):
            summary = 'Nav2指令あり・安全監視通過後の非ゼロ指令を確認できません'
        elif fresh_value('output') and fresh_value('output')['moving']:
            summary = ('速度指令と車輪Odomの動きを確認' if fresh_value('motion')
                       else '最終速度指令あり。車輪Odomの動きは未確認です')
        else:
            summary = '受信データを下の各段階で確認してください'
        configured = entry('scan_topic', 30)
        topic = configured['value'] if configured['fresh'] else None
        scan = entry('laser/'+topic) if topic else entry('missing_scan')
        return {'summary': summary, 'mismatch': mismatch, 'stages': data,
                'lifecycle':{'nodes':{name:{**entry('lifecycle/'+name,6),
                    'observed_seconds':max(0,now-self.lifecycle_since.get('lifecycle/'+name,now))}
                    for name in LIFECYCLE_NODES},
                    'history':list(self.lifecycle_history),
                    'costmaps':{name:entry('costmap/'+name,6) for name in ('global','local')},
                    'logs':{name:entry('lifecycle_log/'+name,15) for name in LIFECYCLE_NODES}},
                'preflight': {'nodes': {name: entry('lifecycle/'+name, 6) for name in PREFLIGHT_NODES},
                              'scan': {**scan, 'topic': topic},
                              'communication': entry('driver_communication'),
                              'routing': entry('routing', 6)}}


class NavigationReceiver:
    def __init__(self, node):
        from geometry_msgs.msg import Twist
        from nav_msgs.msg import Path, Odometry, OccupancyGrid
        from lifecycle_msgs.msg import TransitionEvent
        from action_msgs.msg import GoalStatusArray
        from diagnostic_msgs.msg import DiagnosticArray
        from roboteq_ros2_driver.msg import RoboteqDiagnostics
        from rcl_interfaces.msg import Log
        from rcl_interfaces.srv import GetParameters
        from lifecycle_msgs.srv import GetState
        from sensor_msgs.msg import LaserScan
        from rclpy.qos import qos_profile_sensor_data
        from face_bridge import FaceBridge, FaceError
        from automatic_speech import line_enabled, render_line, voice_for_line
        from navigation_speech import watch_navigation_speech
        from navigation_speech_output import NavigationSpeechOutput
        self.state = NavigationState()
        face = FaceBridge()

        def speech_enabled():
            return face.speech_settings()['enabled']

        def send(text, direction, voice=None):
            face.rpc({'action': 'automatic_speak', 'text': text, 'voice': voice})
            gaze = {'前方': 'center', '後方': 'center', '左側': 'left', '右側': 'right'}.get(direction)
            if gaze:
                try:
                    face.action({'action': 'gaze', 'direction': gaze})
                except (FaceError, OSError, ValueError) as error:
                    node.get_logger().debug(f'視線移動をスキップ: {error}')

        output = NavigationSpeechOutput(
            send, speech_enabled, node.get_logger(), line_enabled=line_enabled)

        def announce(key, **variables):
            if not speech_enabled() or not line_enabled(key):
                return False
            return output.enqueue(key, render_line(key, **variables), variables.get('direction'),
                                  voice=voice_for_line(key))

        announcements = WaitPathAnnouncements(announce)
        self.speech_timer = node.create_timer(.2, lambda: announcements.poll(
            time.monotonic(), self.state.values.get('output'), self.state.values.get('motion_velocity')))
        self.subscriptions = []
        def receive(kind, convert):
            return lambda msg: self.state.ingest(kind, convert(msg), time.monotonic())
        def velocity(msg):
            x, yaw = msg.linear.x, msg.angular.z
            return {'x': x if math.isfinite(x) else None,
                    'yaw': yaw if math.isfinite(yaw) else None,
                    'moving': abs(x) > .001 or abs(yaw) > .001}
        def subscribe(typ, topic, cb):
            self.subscriptions.append(node.create_subscription(typ, topic, cb, qos_profile_sensor_data))
        for key, topic in [('nav', '/cmd_vel_nav'), ('safe', '/cmd_vel_nav_safe'), ('output', '/cmd_vel')]:
            subscribe(Twist, topic, receive(key, velocity))
        subscribe(Path, '/plan', receive('path', lambda m: len(m.poses)))
        for key in ('global','local'):
            subscribe(OccupancyGrid,'/'+key+'_costmap/costmap',receive('costmap/'+key,
                lambda m:{'width':m.info.width,'height':m.info.height,'frame':m.header.frame_id,
                          'valid':m.info.width>0 and m.info.height>0 and len(m.data)==m.info.width*m.info.height}))
        for name in LIFECYCLE_NODES:
            subscribe(TransitionEvent,'/'+name+'/transition_event',
                receive('lifecycle/'+name,lambda m:{'id':m.goal_state.id,'label':m.goal_state.label,
                                                  'active':m.goal_state.id==3}))
        def odom(msg):
            now = time.monotonic()
            measured = velocity(msg.twist.twist)
            self.state.ingest('motion', measured['moving'], now)
            self.state.ingest('motion_velocity', measured, now)
        subscribe(Odometry, '/odom', odom)
        def driver(msg):
            now = time.monotonic()
            self.state.ingest('driver', bool(msg.estop_active), now)
            self.state.ingest('electronic_estop', bool(msg.software_estop), now)
            self.state.ingest('physical_estop', bool(msg.hardware_estop), now)
            self.state.ingest('driver_communication', bool(msg.status_flags_valid
                and msg.status_flags_age < 3 and msg.command_write_ok_ch1
                and msg.command_write_ok_ch2), now)
        subscribe(RoboteqDiagnostics, '/roboteq/diagnostics', driver)
        def goals(msg):
            if msg.status_list:
                latest = max(msg.status_list, key=lambda s: (
                    s.goal_info.stamp.sec, s.goal_info.stamp.nanosec))
                self.state.ingest('goal', latest.status, time.monotonic())
        subscribe(GoalStatusArray, '/navigate_to_pose/_action/status', goals)
        self.navigation_speech_subscriptions, self.navigation_speech_timer = watch_navigation_speech(
            node, self.state, announce)
        def diagnostics(msg):
            for status in msg.status:
                if status.name != 'twist_mux: Twist mux status':
                    continue
                for value in status.values:
                    text = value.value.strip()
                    if value.key == 'lock locks.stop' and text.startswith(('locked ', 'free ')):
                        self.state.ingest('lock', text.startswith('locked '), time.monotonic())
        subscribe(DiagnosticArray, '/diagnostics', diagnostics)
        def logs(msg):
            if msg.name == 'controller_server' and msg.msg.startswith('WaitPath '):
                timestamp = msg.stamp.sec + msg.stamp.nanosec / 1e9
                if 0 <= time.time() - timestamp < 3:
                    announcements.ingest(msg.name, msg.msg, time.monotonic())
            name=msg.name.replace('.','/')
            if name in LIFECYCLE_NODES and (msg.level>=30 or any(t in msg.msg for t in ('Activating','Configuring','Checking transform','Timed out waiting','Failed to activate'))):
                self.state.ingest('lifecycle_log/'+name,{'level':msg.level,'text':msg.msg[:500]},time.monotonic())
            if msg.name in ('bt_navigator', 'controller_server', 'planner_server', 'nav2_goal_client'):
                if msg.level >= 30 or any(s in msg.msg for s in (
                        'Goal accepted', 'Goal REJECTED', 'InitialPose', 'Goal succeeded', 'Goal failed')):
                    self.state.ingest('event', {'node': msg.name, 'text': msg.msg[:500]}, time.monotonic())
        subscribe(Log, '/rosout', logs)
        # Only lifecycle state/configuration queries: never change state, goals,
        # parameters, power outputs or emergency stops.
        clients = {name: node.create_client(GetState, '/'+name+'/get_state')
                   for name in LIFECYCLE_NODES}
        scan_client = node.create_client(GetParameters, '/amcl/get_parameters')
        pending = {}
        self.scan_subscription = None
        self.scan_topic = None
        self.last_scan_query = -float('inf')

        def read_scan(msg, topic):
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec/1e9
            source_age = time.time()-stamp
            self.state.ingest('laser/'+topic,
                {'samples': len(msg.ranges), 'valid': any(not math.isnan(v) for v in msg.ranges),
                 'stamp_current': stamp > 0 and -.5 < source_age < 3}, time.monotonic())

        def poll():
            now = time.monotonic()
            routes = [('/cmd_vel_nav', 'controller_server', 'velocity_smoother'),
                      ('/cmd_vel_smoothed', 'velocity_smoother', 'collision_monitor'),
                      ('/cmd_vel_nav_safe', 'collision_monitor', 'twist_mux'),
                      ('/cmd_vel', 'twist_mux', 'roboteq_ros2_driver')]
            missing = []
            for topic, publisher, subscriber in routes:
                pubs = node.get_publishers_info_by_topic(topic)
                subs = node.get_subscriptions_info_by_topic(topic)
                if not any(e.node_name == publisher and e.topic_type == 'geometry_msgs/msg/Twist' for e in pubs):
                    missing.append(topic+' 配信元 '+publisher)
                if not any(e.node_name == subscriber and e.topic_type == 'geometry_msgs/msg/Twist' for e in subs):
                    missing.append(topic+' 購読先 '+subscriber)
            self.state.ingest('routing', {'connected': not missing, 'missing': missing}, now)
            for key, client in [*clients.items(), ('scan_topic', scan_client)]:
                previous = pending.get(key)
                if previous and not previous[0].done():
                    if now-previous[1] < 4:
                        continue
                    previous[0].cancel()
                if key == 'scan_topic' and now-self.last_scan_query < 10:
                    continue
                if not client.service_is_ready():
                    continue
                if key == 'scan_topic':
                    request = GetParameters.Request(); request.names = ['scan_topic']
                    self.last_scan_query = now
                else:
                    request = GetState.Request()
                future = client.call_async(request)
                pending[key] = (future, now)
                def done(f, key=key, sent=now):
                    if f.cancelled() or pending.get(key, (None,))[0] is not f or time.monotonic()-sent > 4:
                        return
                    try:
                        response = f.result()
                        if key != 'scan_topic':
                            state = response.current_state
                            self.state.ingest('lifecycle/'+key,
                                {'id':state.id,'active': state.id == 3, 'label': state.label}, time.monotonic())
                        else:
                            topic = response.values[0].string_value
                            if not topic:
                                return
                            topic = '/amcl/'+topic[2:] if topic.startswith('~/') else '/'+topic.lstrip('/')
                            if topic != self.scan_topic:
                                if self.scan_subscription:
                                    node.destroy_subscription(self.scan_subscription)
                                self.scan_topic = topic
                                self.scan_subscription = node.create_subscription(
                                    LaserScan, topic, lambda msg, topic=topic: read_scan(msg, topic), qos_profile_sensor_data)
                            self.state.ingest('scan_topic', topic, time.monotonic())
                    except Exception:
                        # Existing state expires to unknown; a failed read is not
                        # evidence that the robot can run.
                        pass
                future.add_done_callback(done)
        self.preflight_timer = node.create_timer(2.0, poll)
