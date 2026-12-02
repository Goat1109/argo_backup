"""Bounded, read-only monitoring data; never participates in flight decisions."""
from collections import deque
import math
import time


class FlightNavigation:
    """Read-only local NED position and the last ground point before liftoff."""

    def __init__(self):
        self.position = self.velocity = self.yaw = None
        self.local_rx = self.attitude_rx = self.boot_ms = None
        self.home = self.ground = None
        self.ground_rx = None
        self.armed = self.landed = None
        self.heartbeat_rx = self.landed_rx = None
        self.has_lifted = False
        self.frame = 0
        self.session = str(time.monotonic_ns())

    def receive(self, kind, msg, now):
        if kind == 'HEARTBEAT':
            # MAV_MODE_FLAG_SAFETY_ARMED
            armed = bool(getattr(msg, 'base_mode', 0) & 128)
            if armed and self.armed is not True:
                self.home = self.ground if self.fresh(self.ground_rx, now, 2.) else None
                self.has_lifted = self.landed is False and self.fresh(self.landed_rx, now, .5)
            self.armed, self.heartbeat_rx = armed, now
        elif kind == 'EXTENDED_SYS_STATE':
            # MAV_LANDED_STATE_ON_GROUND / IN_AIR / TAKEOFF / LANDING
            landed_state = getattr(msg, 'landed_state', 0)
            self.landed = {1: True, 2: False, 3: False, 4: False}.get(landed_state)
            self.landed_rx = now
            if self.armed is True and self.landed is False:
                self.has_lifted = True
        elif kind == 'ATTITUDE':
            yaw = getattr(msg, 'yaw', math.nan)
            if math.isfinite(yaw):
                self.yaw, self.attitude_rx = math.degrees(yaw) % 360, now
        elif kind == 'LOCAL_POSITION_NED':
            self.receive_local(msg, now)

    def receive_local(self, msg, now):
        values = tuple(getattr(msg, k, math.nan) for k in ('x', 'y', 'z', 'vx', 'vy', 'vz'))
        if not all(map(math.isfinite, values)):
            return
        position, velocity = values[:3], values[3:]
        boot_ms = getattr(msg, 'time_boot_ms', 0)
        if self.local_rx is not None:
            dt = now-self.local_rx
            if boot_ms < self.boot_ms or (0 < dt < 1 and
                    math.dist(position, self.position) > 1 + math.hypot(*self.velocity)*dt):
                self.frame += 1
                self.home = self.ground = None
                self.ground_rx = None
        self.position, self.velocity = position, velocity
        self.local_rx, self.boot_ms = now, boot_ms
        if (self.landed is True and self.fresh(self.landed_rx, now, .5)
                and self.fresh(self.heartbeat_rx, now, 2.5)):
            if self.armed is False or not self.has_lifted:
                self.ground, self.ground_rx = position, now
                if self.armed is True:
                    self.home = position

    @staticmethod
    def fresh(rx, now, limit):
        return rx is not None and 0 <= now-rx < limit

    def airborne(self, now):
        return (self.armed is True and self.fresh(self.heartbeat_rx, now, 2.5)
                and self.landed is False and self.fresh(self.landed_rx, now, .5))

    def snapshot(self, now):
        fresh = self.fresh(self.local_rx, now, .7)
        home = self.home
        if home is None and self.armed is False and self.fresh(self.ground_rx, now, 2.):
            home = self.ground
        return dict(position_ned=self.position if fresh else None,
                    velocity_ned=self.velocity if fresh else None,
                    home_ned=home,
                    heading_deg=self.yaw if self.fresh(self.attitude_rx, now, .7) else None,
                    frame=self.frame, session=self.session)


class FlightTelemetry:
    def __init__(self):
        self.rc7 = None
        self.rc7_rx = None
        self.battery = None
        self.battery_rx = None
        self.battery_history = deque(maxlen=128)
        self.navigation = FlightNavigation()
        self.fc_state = None
        self.texts = deque(maxlen=5)
        self.odom = deque(maxlen=2000)
        self.last_odom = None
        self.cached = None
        self.cached_at = -float("inf")

    def receive(self, msg, now):
        kind = msg.get_type()
        self.navigation.receive(kind, msg, now)
        if kind == 'RC_CHANNELS':
            value=getattr(msg,'chan7_raw',65535)
            self.rc7=value if 800<=value<=2200 else None
            self.rc7_rx=now if self.rc7 is not None else None
            self.cached=None
        if kind == 'BATTERY_STATUS' and msg.id == 0:
            volts = [v for v in msg.voltages if 0 < v < 65535]
            volts += [v for v in getattr(msg, 'voltages_ext', []) if 0 < v < 65535]
            percent = msg.battery_remaining if 0 <= msg.battery_remaining <= 100 else None
            time_remaining = getattr(msg, 'time_remaining', 0)
            self.battery = dict(voltage_v=sum(volts)/1000 if volts else None,
                                remaining_pct=percent,
                                time_remaining_s=time_remaining if time_remaining > 0 else None,
                                estimated_remaining_s=self.estimate_remaining(now, percent),
                                charge_state=getattr(msg, 'charge_state', 0))
            self.battery_rx = now
        elif kind == 'HEARTBEAT':
            self.fc_state = getattr(msg, 'system_status', None)
        elif kind == 'STATUSTEXT' and msg.severity <= 4:
            raw = msg.text
            text = raw.decode(errors='replace') if isinstance(raw, bytes) else raw
            text = ''.join(c for c in text.rstrip('\0') if c.isprintable())
            self.texts.append(dict(text=text, severity=msg.severity, rx=now))

    def estimate_remaining(self, now, percent):
        history = self.battery_history
        if percent is None or not self.navigation.airborne(now):
            history.clear()
            return None
        if history and (now-history[-1][0] > 5 or percent > history[-1][1]+3):
            history.clear()
        history.append((now, percent))
        while now-history[0][0] > 120:
            history.popleft()
        duration = now-history[0][0]
        if duration < 60:
            return None
        early = [value for stamp, value in history if stamp-history[0][0] <= 10]
        recent = [value for stamp, value in history if now-stamp <= 10]
        recent_mean = sum(recent)/len(recent)
        drop = sum(early)/len(early)-recent_mean
        return round(recent_mean*(duration-10)/drop) if drop >= 3 else None

    def odometry(self, now, stamp_us, epoch_us):
        age = (epoch_us-stamp_us)/1000
        self.odom.append((now, age))
        self.last_odom = (now, age)

    def snapshot(self, now):
        if self.cached is not None and now-self.cached_at < .2:
            return self.cached
        self.cached_at = now
        while self.odom and now-self.odom[0][0] > 2:
            self.odom.popleft()
        values = sorted(age for _, age in self.odom)
        hz = ((len(self.odom)-1)/(self.odom[-1][0]-self.odom[0][0])
              if len(self.odom) > 1 and self.odom[-1][0] > self.odom[0][0] else 0.)
        battery_age = now-self.battery_rx if self.battery_rx is not None else None
        rc_age=now-self.rc7_rx if self.rc7_rx is not None else None
        self.cached = dict(rc7=dict(pwm=self.rc7,age_s=rc_age,fresh=rc_age is not None and 0<=rc_age<.5),battery=self.battery, battery_age_s=battery_age,
                    battery_fresh=battery_age is not None and 0 <= battery_age < 3,
                    navigation=self.navigation.snapshot(now),
                    fc_system_status=self.fc_state,
                    odometry=dict(hz=hz, age_median_ms=values[len(values)//2] if values else None,
                                  age_max_ms=max(values) if values else None,
                                  last_measurement_age_ms=self.last_odom[1]+(now-self.last_odom[0])*1000 if self.last_odom else None),
                    messages=[dict(text=t['text'], age_s=now-t['rx']) for t in self.texts])

        return self.cached
