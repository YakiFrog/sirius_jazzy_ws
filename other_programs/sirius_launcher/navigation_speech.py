"""Read-only navigation event detection for SiriusFace."""
import math
import re
from automatic_speech import condition_values


def angle(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def inverse_xy(x, y, origin):
    ox, oy, yaw = origin
    c, s = math.cos(yaw), math.sin(yaw)
    return c * (x - ox) + s * (y - oy), c * (y - oy) - s * (x - ox)


def nearest_offset(position, route):
    x, y = position
    best = math.inf
    signed = 0.
    for (ax, ay), (bx, by) in zip(route, route[1:]):
        dx, dy = bx - ax, by - ay
        length_sq = dx * dx + dy * dy
        if length_sq < 1e-8:
            continue
        along = ((x - ax) * dx + (y - ay) * dy) / length_sq
        u = min(1., max(0., along))
        distance = math.hypot(x - ax - u * dx, y - ay - u * dy)
        if distance < best:
            best = distance
            signed = ((y - ay) * dx - (x - ax) * dy) / math.sqrt(length_sq)
    return signed


def blocked_ahead(route, grid):
    info = grid.info
    p = info.origin.position
    origin = p.x, p.y, angle(info.origin.orientation)
    res = info.resolution
    if res <= 0 or not math.isfinite(res) or len(grid.data) != info.width * info.height:
        return False
    distance = 0.
    for (ax, ay), (bx, by) in zip(route, route[1:]):
        length = math.hypot(bx - ax, by - ay)
        if length < 1e-5:
            continue
        end = min(1.5 - distance, length)
        steps = max(1, math.ceil(end / max(.02, res / 2)))
        for i in range(steps + 1):
            u = end * i / (steps * length)
            gx, gy = inverse_xy(ax + u * (bx - ax), ay + u * (by - ay), origin)
            col, row = math.floor(gx / res), math.floor(gy / res)
            if 0 <= col < info.width and 0 <= row < info.height and grid.data[row * info.width + col] >= 99:
                return True
        distance += end
        if distance >= 1.5:
            break
    return False


def trajectory_side_angle(pose, trajectory):
    if pose is None or trajectory is None or len(trajectory.poses) < 2:
        return None
    if pose.header.frame_id.lstrip('/') != trajectory.header.frame_id.lstrip('/'):
        return None
    q = pose.pose.pose.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    x0, y0 = pose.pose.pose.position.x, pose.pose.pose.position.y
    for item in trajectory.poses:
        dx, dy = item.pose.position.x - x0, item.pose.position.y - y0
        if math.hypot(dx, dy) >= .35:
            angle = math.atan2(dy, dx) - yaw
            return math.atan2(math.sin(angle), math.cos(angle))
    return None


class NavigationSpeech:
    STOP = 'mppi_blocked'
    APPROACH = 'mppi_approach'
    TIGHT = 'mppi_tight'
    SUDDEN_STOP = 'mppi_sudden_stop'
    SIDEWAYS = 'mppi_sideways'
    POS_TURN = 'pos_turn'
    PLEASE_MOVE = 'mppi_please_move'
    DETOUR = 'mppi_detour'
    BACKUP = 'nav_backup'
    ESTOP_ELECTRONIC_ON = 'estop_electronic_on'
    ESTOP_ELECTRONIC_OFF = 'estop_electronic_off'
    ESTOP_PHYSICAL_ON = 'estop_physical_on'
    ESTOP_PHYSICAL_OFF = 'estop_physical_off'

    def __init__(self, announce):
        self.announce = announce
        self.last = {}
        self.electronic_estop = None
        self.physical_estop = None
        self.last_direction = '周囲'
        self.route = None
        self.backup = None
        self.backup_spoken = False
        self.reset_mppi()

    def reset_mppi(self, *, keep_stop=False):
        if not keep_stop:
            self.mppi = False
            self.stop_since = None
            self.clear_since = None
            self.stop_spoken = False
        self.approach_since = None
        self.approach_spoken = False
        self.tight_since = None
        self.tight_spoken = False
        self.sudden_spoken = False
        self.sudden_at = None
        self.sideways_since = None
        self.sideways_spoken = False
        self.pos_turn_since = None
        self.pos_turn_spoken = False
        if not keep_stop:
            self.please_since = None
            self.please_last = None
        self.prev_motion_speed = None
        self.prev_motion_at = None
        if not keep_stop:
            self.pose_history = []
        self.detour = None
        self.last_direction = '周囲'
        self.detour_spoken = False

    def notify(self, key, now):
        self.speak(key, now)

    def _update_estop(self, attribute, value, on_key, off_key, now):
        if value is None:
            return
        previous = getattr(self, attribute)
        setattr(self, attribute, value)
        if previous is None or previous == value:
            return
        self.speak(on_key if value else off_key, now, cooldown=0.0)

    def speak(self, key, now, *, cooldown=15., **variables):
        if now - self.last.get(key, -math.inf) < cooldown:
            return False
        if self.announce(key, **variables) is False:
            return False
        self.last[key] = now
        return True

    def poll(self, now, *, route, backup, inhibited, normal, scan_ok, zone, optimizer_failed,
             motion, final, safe, command, mppi_sample, geometry, scan=None, pose=None,
             trajectory=None, goal_active=False, wheel_pose=None, pos_cmd=None,
             electronic_estop=None, physical_estop=None):
        self._update_estop('electronic_estop', electronic_estop,
                           self.ESTOP_ELECTRONIC_ON, self.ESTOP_ELECTRONIC_OFF, now)
        self._update_estop('physical_estop', physical_estop,
                           self.ESTOP_PHYSICAL_ON, self.ESTOP_PHYSICAL_OFF, now)
        if route != self.route:
            self.route = route
            # FollowPath may get a new UUID while the same physical obstacle
            # still blocks motion. Keep the ongoing stop until it clears.
            self.reset_mppi(keep_stop=zone and (self.stop_since is not None or self.stop_spoken)
                            and scan_ok and not inhibited)
        if backup != self.backup:
            self.backup = backup
            self.backup_spoken = False
        if backup is not None:
            self.reset_mppi()
            if (not inhibited and not self.backup_spoken and reverse(final) and reverse(safe)
                    and reverse(motion)):
                self.backup_spoken = True
                self.speak(self.BACKUP, now)
            return
        # The follow_path action status can briefly be unavailable while the
        # controller/BT is being replaced. Do not suppress MPPI announcements
        # solely because route is None; obstacle/optimizer telemetry is enough
        # to confirm a blocked state.
        if inhibited or not normal or not scan_ok:
            self.reset_mppi()
            return
        if motion is None or wheel_pose is None:
            # Missing measurements cannot establish a new stop. Preserve an
            # already-announced incident across an odometry gap if its zone
            # stayed active, so reconnecting does not repeat the warning.
            already_announced = zone and self.stop_spoken
            self.reset_mppi()
            self.stop_spoken = already_announced
            return
        if command is not None and command.get('x') is not None:
            if command['x'] > .04:
                self.last_direction = '前方'
            elif command['x'] < -.04:
                self.last_direction = '後方'
        if scan:
            candidates = [name for name, distance in scan.items() if math.isfinite(distance) and distance < 2.0]
            if candidates:
                priority = '前方' if command and command.get('x', 0) > .04 else '後方' if command and command.get('x', 0) < -.04 else None
                key = {'前方':'front','後方':'back'}.get(priority)
                if not key or scan.get(key, math.inf) >= 1.5:
                    key = min(candidates, key=lambda name: scan[name])
                self.last_direction = {'front':'前方','back':'後方','left':'左側','right':'右側'}[key]
        # Judge by actual odometry, not by a nonzero command. CollisionMonitor
        # can keep a command alive while the wheels are physically stuck.
        speed = abs(motion['x']) if motion and motion.get('x') is not None else None
        if speed is not None:
            sudden = condition_values(self.SUDDEN_STOP)
            if (self.prev_motion_speed is not None and self.prev_motion_at is not None
                    and zone and speed < sudden['stop_speed'] and self.prev_motion_speed >= sudden['drop_speed']
                    and now - self.prev_motion_at <= sudden['window'] and not self.sudden_spoken):
                self.sudden_spoken = True
                self.sudden_at = now
                self.approach_spoken = True
                self.speak(self.SUDDEN_STOP, now, direction=self.last_direction)
            if speed > .12:
                self.sudden_spoken = False
            self.prev_motion_speed = speed
            self.prev_motion_at = now
        actual_translation = False
        translation_distance = 0.0
        if wheel_pose is not None:
            try:
                point = wheel_pose.pose.pose.position
                self.pose_history.append((now, point.x, point.y))
                self.pose_history = [item for item in self.pose_history if now - item[0] <= 1.0]
                if len(self.pose_history) >= 2:
                    _, x0, y0 = self.pose_history[0]
                    translation_distance = math.hypot(point.x - x0, point.y - y0)
                    actual_translation = translation_distance >= condition_values(self.APPROACH)['min_move']
            except (AttributeError, TypeError):
                self.pose_history = []
        actual_moving = actual_translation
        # Announce an active avoidance only when the vehicle is actually moving.
        approach = zone and actual_moving
        if approach:
            if self.approach_since is None:
                self.approach_since = now
            if not self.approach_spoken and now - self.approach_since >= condition_values(self.APPROACH)['hold']:
                self.approach_spoken = True
                self.speak(self.APPROACH, now, direction=self.last_direction)
        else:
            self.approach_since = None
            if self.clear_since is not None and now - self.clear_since >= 2.:
                self.approach_spoken = False

        front = scan.get('front') if scan else None
        tight = (not zone and actual_moving and translation_distance >= condition_values(self.TIGHT)['min_move']
                 and front is not None and math.isfinite(front)
                 and front < condition_values(self.TIGHT)['clearance'])
        if tight:
            if self.tight_since is None:
                self.tight_since = now
            if not self.tight_spoken and now - self.tight_since >= condition_values(self.TIGHT)['hold']:
                self.tight_spoken = True
                self.speak(self.TIGHT, now, direction='前方')
        else:
            self.tight_since = None
            if self.clear_since is not None and now - self.clear_since >= 2.:
                self.tight_spoken = False

        side_angle = trajectory_side_angle(pose, trajectory)
        side_limit = condition_values(self.SIDEWAYS)
        pos_direction = {'left': '左側', 'right': '右側'}.get((pos_cmd or '').strip().lower())
        sideways = (side_angle is not None and (zone or optimizer_failed)
                    and pos_direction is not None
                    and math.degrees(abs(side_angle)) >= side_limit['angle_min']
                    and math.degrees(abs(side_angle)) <= side_limit['angle_max'])
        if sideways:
            if self.sideways_since is None:
                self.sideways_since = now
            if not self.sideways_spoken and now - self.sideways_since >= side_limit['hold']:
                self.sideways_spoken = True
                self.speak(self.SIDEWAYS, now, direction=pos_direction)
        else:
            self.sideways_since = None
            if self.clear_since is not None and now - self.clear_since >= 2.:
                self.sideways_spoken = False

        turning = ((route is not None or goal_active) and
                   (pos_cmd or '').strip().lower() == 'hazard' and
                   motion is not None and abs(motion.get('yaw') or 0.) > .05)
        if turning:
            if self.pos_turn_since is None:
                self.pos_turn_since = now
            if (not self.pos_turn_spoken and
                    now - self.pos_turn_since >= condition_values(self.POS_TURN)['hold']):
                self.pos_turn_spoken = True
                self.speak(self.POS_TURN, now)
        else:
            self.pos_turn_since = None
            self.pos_turn_spoken = False

        please = condition_values(self.PLEASE_MOVE)
        near_obstacle = zone or bool(
            scan and any(math.isfinite(distance) and distance <= please['clearance']
                         for distance in scan.values()))
        stuck_near_obstacle = (
            (route is not None or goal_active) and wheel_pose is not None
            and near_obstacle and not actual_translation)
        if stuck_near_obstacle:
            if self.please_since is None:
                self.please_since = now
            if (now - self.please_since >= please['wait']
                    and (self.stop_since is None or self.stop_spoken)
                    and (self.please_last is None or now - self.please_last >= please['repeat'])):
                if self.speak(self.PLEASE_MOVE, now):
                    self.please_last = now
        else:
            self.please_since = None

        self.mppi |= mppi_sample or optimizer_failed
        if not self.mppi:
            return
        # Geometry is only needed while a new bypass or optimizer error can be confirmed.
        data = geometry() if mppi_sample or optimizer_failed else None
        blocked = (
            (zone and (command is None or not stopped(command))) or
            (zone and all(stopped(v) for v in (motion, final, safe))) or
            # Collision Monitor can stop publishing zeros after its timeout.
            # Its active zone and fresh stationary wheel odometry can maintain
            # an incident already established by a command.
            (zone and self.stop_since is not None and stopped(motion)) or
            (optimizer_failed and (data is None or data[0]))
        )
        if blocked and wheel_pose is not None and not actual_translation:
            self.clear_since = None
            if self.stop_since is None:
                self.stop_since = now
            if (not self.stop_spoken and now - self.stop_since >= condition_values(self.STOP)['hold']
                    and (self.sudden_at is None or now - self.sudden_at > 3.)):
                self.stop_spoken = self.speak(self.STOP, now, direction=self.last_direction)
        else:
            self.stop_since = None
            if self.clear_since is None:
                self.clear_since = now
            if now - self.clear_since >= 2.:
                self.stop_spoken = False

        if self.detour is not None and now - self.detour[0] > 3.:
            self.detour = None
        if data is None:
            return
        occupied, path, trajectory, position = data
        if not occupied and self.detour is None:
            self.detour_spoken = False
        if self.detour_spoken or len(trajectory) < 2:
            return
        actual_forward = motion['x'] is not None and motion['x'] > .04
        if self.detour is not None:
            _, reference, start, side, actual_limit = self.detour
            if (actual_forward and final and final['x'] is not None and final['x'] > .04
                    and math.dist(position, start) >= actual_limit
                    and side * nearest_offset(position, reference) >= actual_limit):
                if self.speak(self.DETOUR, now):
                    self.detour_spoken = True
                    self.detour = None
        elif occupied and abs(nearest_offset(position, path)) < .15:
            offset = max((nearest_offset(p, path) for p in trajectory if math.dist(p, position) <= 1.8),
                         key=abs, default=0.)
            thresholds = condition_values(self.DETOUR)
            if abs(offset) >= thresholds['planned']:
                self.detour = now, path, position, math.copysign(1., offset), thresholds['actual']


def stopped(value):
    return (value is not None and value['x'] is not None and value['yaw'] is not None
            and abs(value['x']) < .025 and abs(value['yaw']) < .045)


def reverse(value):
    return value is not None and value['x'] is not None and value['x'] < -.025


def watch_navigation_speech(node, state, announce):
    """Subscribe to read-only telemetry. Goal status is transient-local in ROS actions."""
    import time
    from action_msgs.msg import GoalStatusArray, GoalStatus
    from geometry_msgs.msg import Twist
    from nav2_msgs.msg import CollisionMonitorState
    from nav_msgs.msg import Path, Odometry, OccupancyGrid
    from rcl_interfaces.msg import Log
    from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import Bool, String
    from tf2_msgs.msg import TFMessage

    model = NavigationSpeech(announce)
    events = {}
    subscriptions = []
    sticky = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

    def sub(msg, topic, cb, qos=qos_profile_sensor_data):
        subscriptions.append(node.create_subscription(msg, topic, cb, qos))

    def sample(msg, topic, key, convert=lambda m: m, qos=qos_profile_sensor_data):
        sub(msg, topic, lambda m: events.__setitem__(key, (time.monotonic(), convert(m))), qos)

    def execution(name):
        def on_status(message):
            # Status arrays may contain terminal entries from earlier goals as well.
            last = max(message.status_list, key=lambda entry: (
                entry.goal_info.stamp.sec, entry.goal_info.stamp.nanosec), default=None)
            previous = events.get(name)
            goal = (bytes(last.goal_info.goal_id.uuid)
                    if last and last.status == GoalStatus.STATUS_EXECUTING else None)
            if previous is None or previous[1] != goal:
                events[name] = time.monotonic(), goal
        sub(GoalStatusArray, f'/{name}/_action/status', on_status, sticky)

    def velocity(m):
        return {'x': m.linear.x if math.isfinite(m.linear.x) else None,
                'yaw': m.angular.z if math.isfinite(m.angular.z) else None}

    def logs(msg):
        age = node.get_clock().now().nanoseconds / 1e9 - (msg.stamp.sec + msg.stamp.nanosec / 1e9)
        if not (0 <= age < 2):
            return
        name = msg.name.split('.')[-1]
        if name == 'controller_server' and msg.msg == 'Optimizer fail to compute path':
            events['optimizer'] = time.monotonic(), True
        if name not in ('bt_navigator', 'controller_server', 'planner_server', 'nav2_goal_client'):
            return
        text = msg.msg.lower()
        if text.startswith('waitpath '):
            return
        if re.search(r'timed out|timeout|failed to (?:create a plan|plan)|planner.*fail|'
                     r'compute_path.*fail|goal.*(?:fail|abort)|aborted|aborting handle|no valid control', text):
            key = 'planner_fault' if name == 'planner_server' or 'compute_path' in text else 'navigation_fault'
            events[key] = time.monotonic(), True

    def on_tf(msg):
        for entry in msg.transforms:
            if entry.header.frame_id.lstrip('/') == 'map' and entry.child_frame_id.rsplit('/', 1)[-1] == 'odom':
                transform = entry.transform
                p = transform.translation
                events['map_to_odom'] = time.monotonic(), (
                    entry.child_frame_id.lstrip('/'), (p.x, p.y, angle(transform.rotation)))

    def scan_fresh(m):
        stamp = m.header.stamp.sec * 10**9 + m.header.stamp.nanosec
        age = node.get_clock().now().nanoseconds - stamp
        if not (stamp > 0 and -100_000_000 <= age <= 1_000_000_000 and m.ranges):
            return None
        limits = {'front': math.inf, 'back': math.inf, 'left': math.inf, 'right': math.inf}
        for i, value in enumerate(m.ranges):
            if not math.isfinite(value) or value < m.range_min or value > m.range_max:
                continue
            angle = m.angle_min + i * m.angle_increment
            if abs(angle) <= math.radians(30):
                key = 'front'
            elif abs(angle) >= math.radians(150):
                key = 'back'
            elif angle > 0:
                key = 'left'
            else:
                key = 'right'
            limits[key] = min(limits[key], value)
        return limits

    execution('navigate_to_pose')
    execution('follow_path')
    execution('backup')
    for qos in (qos_profile_sensor_data, sticky):
        sample(String, '/sirius/navigation_mode', 'mode', lambda m: m.data, qos)
    sample(String, '/blinker_led_command', 'pos_cmd', lambda m: m.data.strip().lower())
    sample(Bool, '/stop', 'motor_stop', lambda m: bool(m.data))
    sample(String, '/nav_control', 'control', lambda m: m.data.strip().lower())
    sample(CollisionMonitorState, '/collision_monitor_state', 'collision', lambda m: (m.polygon_name, m.action_type))
    sample(Twist, '/cmd_vel_smoothed', 'smoothed', velocity)
    for topic in ('/cmd_vel_teleop', '/cmd_vel_web', '/cmd_vel_direct'):
        sample(Twist, topic, topic, velocity)
    sample(LaserScan, '/scan3', 'scan', scan_fresh)
    # Geometry must use the same odom estimate as Nav2 and its costmap.
    # Wheel odometry remains the source for observed movement and stop holding.
    sample(Odometry, '/odom/filtered', 'pose')
    sample(Odometry, '/odom', 'wheel_pose')
    sample(Path, '/plan', 'plan')
    sample(Path, '/optimal_trajectory', 'trajectory')
    sample(OccupancyGrid, '/local_costmap/costmap', 'grid')
    sub(Log, '/rosout', logs)
    sub(TFMessage, '/tf', on_tf)

    def poll():
        now = time.monotonic()

        def value(key, max_age=math.inf, *, after=-math.inf):
            item = events.get(key)
            return item[1] if item and item[0] >= after and now - item[0] < max_age else None

        def signal(key, max_age=.5):
            item = state.values.get(key)
            return item[1] if item and now - item[0] < max_age else None

        def geometry():
            grid, pose = value('grid', 1.2), value('pose', .5)
            plan = value('plan', 2., after=event_after)
            traj = value('trajectory', .5, after=event_after)
            if not (grid and pose and plan and len(plan.poses) >= 2):
                return None
            frame = grid.header.frame_id.lstrip('/')
            if frame != pose.header.frame_id.lstrip('/'):
                return None
            world = pose.pose.pose.position
            position = world.x, world.y
            if not all(math.isfinite(v) for v in position):
                return None
            raw_path = [(p.pose.position.x, p.pose.position.y) for p in plan.poses]
            if plan.header.frame_id.lstrip('/') != frame:
                tf = value('map_to_odom', .8)
                if plan.header.frame_id.lstrip('/') != 'map' or tf is None or tf[0] != frame:
                    return None
                raw_path = [inverse_xy(x, y, tf[1]) for x, y in raw_path]
            if any(not math.isfinite(x) or not math.isfinite(y) for x, y in raw_path):
                return None
            nearest = min(range(len(raw_path)), key=lambda i: math.dist(position, raw_path[i]))
            ahead = raw_path[nearest:nearest + 140]
            if len(ahead) < 2 or math.dist(position, raw_path[-1]) < .5:
                return None
            trajectory = ([(p.pose.position.x, p.pose.position.y) for p in traj.poses]
                          if traj and traj.header.frame_id.lstrip('/') == frame else [])
            return blocked_ahead(ahead, grid), raw_path[max(0, nearest - 4):nearest + 140], trajectory, position

        route_at, route = events.get('follow_path', (now, None))
        # If the action status is temporarily missing, old telemetry must still
        # be eligible for an obstacle announcement. Do not use now as the
        # freshness cutoff in that case.
        event_after = route_at if route is not None else -math.inf
        backup_at, backup = events.get('backup', (now, None))
        nav_goal = value('navigate_to_pose') is not None
        backup = backup if nav_goal and now - backup_at < 20. else None
        source = value('collision')
        invalid = bool(source and source[0] == 'invalid source')
        obstacle = bool(source and source[0] and source[1] in (1, 3) and not invalid)
        manual = any(
            command is not None and not stopped(command)
            for command in (value(topic, .55) for topic in ('/cmd_vel_teleop', '/cmd_vel_web', '/cmd_vel_direct'))
        )
        hold = value('control', after=backup_at if backup else route_at)
        paused = bool(hold and hold.removesuffix('_silent') in
                      ('pause', 'hold', 'stop', 'cancel', 'abort', 'clear'))
        driver_invalid = 'driver' in state.values and signal('driver', 1.) is not False
        inhibited = (manual or paused or invalid or driver_invalid or
                     signal('lock', 2.) is True or value('motor_stop', 2.) is True)
        model.poll(now, route=route if nav_goal else None, backup=backup, inhibited=inhibited,
                   normal=value('mode') in (None, 'normal', 'normal_active', 'fast'),
                   scan_ok=bool(value('scan', 1.)), zone=obstacle,
                   optimizer_failed=bool(value('optimizer', .75, after=event_after)),
                   motion=signal('motion_velocity'), final=signal('output'), safe=signal('safe'),
                   command=signal('nav') or value('smoothed', .5), mppi_sample=value('trajectory', .5, after=event_after) is not None,
                   geometry=geometry, scan=value('scan', 1.), pose=value('pose', 1.),
                   trajectory=value('trajectory', .5, after=event_after),
                   goal_active=nav_goal, wheel_pose=value('wheel_pose', 1.),
                   pos_cmd=value('pos_cmd', 30.),
                   electronic_estop=signal('electronic_estop', 1.),
                   physical_estop=signal('physical_estop', 1.))
        if value('planner_fault', 1.0) is not None:
            model.notify('planner_fault', now)
        if value('navigation_fault', 1.0) is not None:
            model.notify('navigation_fault', now)

    return subscriptions, node.create_timer(.1, poll)
