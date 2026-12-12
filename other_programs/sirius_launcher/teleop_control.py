"""SCN velocity keys and a renewable browser control session; no ROS imports."""
import math


class VelocityControl:
    LINEAR_STEP, ANGULAR_STEP = .1, .157
    ROTATION_START_SPEED = .314
    LINEAR_MAX, ANGULAR_MAX = 1.0, .9
    LINEAR_MIN_LIMIT, LINEAR_MAX_LIMIT = .1, 2.0
    ANGULAR_MIN_LIMIT, ANGULAR_MAX_LIMIT = .1, 3.14
    LINEAR_ACCEL, ANGULAR_ACCEL = .8, 1.
    TIMEOUT = 4.
    KEYS = {65, 66, 67, 68, 44, 46}

    def __init__(self):
        self.owner = None
        self.last_heartbeat = 0.
        self.target_linear = self.target_angular = 0.
        self.linear = self.angular = 0.
        self.reason = '操作は無効です'
        self.sequences = {}
        self.linear_max = self.LINEAR_MAX
        self.angular_max = self.ANGULAR_MAX

    def stop(self, reason='停止しました'):
        self.owner = None
        self.target_linear = self.target_angular = 0.
        self.linear = self.angular = 0.
        self.reason = reason

    def set_limits(self, linear_max=None, angular_max=None):
        values = (self.linear_max if linear_max is None else linear_max,
                  self.angular_max if angular_max is None else angular_max)
        try:
            linear, angular = float(values[0]), float(values[1])
        except (TypeError, ValueError):
            return 'invalid limits'
        if (not math.isfinite(linear) or not math.isfinite(angular)
                or not self.LINEAR_MIN_LIMIT <= linear <= self.LINEAR_MAX_LIMIT
                or not self.ANGULAR_MIN_LIMIT <= angular <= self.ANGULAR_MAX_LIMIT):
            return 'invalid limits'
        self.linear_max, self.angular_max = linear, angular
        self.target_linear = max(-linear, min(linear, self.target_linear))
        self.target_angular = max(-angular, min(angular, self.target_angular))
        self.linear = max(-linear, min(linear, self.linear))
        self.angular = max(-angular, min(angular, self.angular))
        return ''

    def command(self, action, session, sequence, now, key=None, blocked='',
                linear_max=None, angular_max=None):
        if (not isinstance(session, str) or not 16 <= len(session) <= 80
                or type(sequence) is not int or sequence < 1):
            return 'invalid session or sequence'
        if action not in {'arm', 'heartbeat', 'key', 'disable', 'stop', 'limits'}:
            return 'invalid action'
        if action == 'key' and (type(key) is not int or key not in self.KEYS):
            return 'invalid key'
        if sequence <= self.sequences.get(session, 0):
            return '古い操作を破棄しました'
        self.sequences[session] = sequence
        if len(self.sequences) > 128:
            oldest = next(k for k in self.sequences if k != self.owner)
            self.sequences.pop(oldest)
        if action == 'limits':
            if self.owner and self.owner != session:
                return '別の画面で操作中です'
            return self.set_limits(linear_max, angular_max)
        if action == 'arm' and (linear_max is not None or angular_max is not None):
            error = self.set_limits(linear_max, angular_max)
            if error:
                return error
        if action == 'stop':
            if self.owner == session and not blocked:
                # A normal stop zeros both axes while retaining the operator.
                self.target_linear = self.target_angular = self.linear = self.angular = 0.
                self.last_heartbeat, self.reason = now, '停止中・操作は有効です'
            else:
                self.stop(blocked or '停止しました')
            return ''
        if action == 'disable':
            if self.owner == session:
                self.stop('操作を無効にしました')
            return ''
        if blocked:
            if self.owner == session:
                self.stop(blocked)
            return blocked
        if action == 'arm':
            if self.owner and self.owner != session:
                return '別の画面で操作中です'
            self.stop()
            self.owner, self.last_heartbeat, self.reason = session, now, '操作中'
            return ''
        if self.owner != session:
            return '先に操作を有効にしてください'
        self.last_heartbeat = now
        if action == 'key':
            if key == 65:
                self.target_linear = min(self.linear_max, self.target_linear+self.LINEAR_STEP)
            elif key == 66:
                self.target_linear = max(-self.linear_max, self.target_linear-self.LINEAR_STEP)
            elif key in (68, 67):
                direction = 1 if key == 68 else -1
                angular = self.target_angular + direction * self.ANGULAR_STEP
                # On Sirius, a 0.157 rad/s pivot request could start only one wheel.
                # Skip that target for pivot keys while keeping fine steering on the move.
                if self.target_linear == 0 and 0 < abs(angular) < self.ROTATION_START_SPEED:
                    angular = direction * self.ROTATION_START_SPEED if angular * direction > 0 else 0.
                self.target_angular = max(-self.angular_max, min(self.angular_max, angular))
            elif key == 44:
                self.target_linear = 0.
            elif key == 46:
                self.target_angular = 0.
            self.target_linear = round(self.target_linear, 9)
            self.target_angular = round(self.target_angular, 9)
        return ''

    def tick(self, now, dt, blocked=''):
        if self.owner and (blocked or now-self.last_heartbeat >= self.TIMEOUT):
            self.stop(blocked or '通信が途切れたため停止しました')
        if not self.owner:
            return
        dt = min(.1, max(0., dt))
        def approach(current, target, change):
            delta = target-current
            return target if abs(delta) <= change else current+math.copysign(change, delta)
        self.linear = approach(self.linear, self.target_linear, self.LINEAR_ACCEL*dt)
        self.angular = approach(self.angular, self.target_angular, self.ANGULAR_ACCEL*dt)

    def snapshot(self):
        return {'enabled': self.owner is not None, 'target_linear': self.target_linear,
                'target_angular': self.target_angular, 'linear': self.linear,
                'angular': self.angular, 'reason': self.reason,
                'linear_step': self.LINEAR_STEP, 'angular_step': self.ANGULAR_STEP,
                'linear_max': self.linear_max, 'angular_max': self.angular_max,
                'timeout_seconds': self.TIMEOUT}
