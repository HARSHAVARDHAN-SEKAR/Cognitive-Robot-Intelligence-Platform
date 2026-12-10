"""Experimental single-actor, simulator-ground-truth speed governor.
Not a safety-rated controller. No ROS imports, suitable for unit tests.
"""
from collections import deque
import math


def closest_approach(rx, ry, vx, vy, horizon=1.0):
    vv = vx*vx + vy*vy
    t = max(0.0, min(horizon, -(rx*vx + ry*vy)/vv)) if vv > 1e-12 else 0.0
    return math.hypot(rx+vx*t, ry+vy*t), t


class PredictiveGuard:
    def __init__(self):
        self.robots, self.actors = {}, {}
        self.history = deque(maxlen=32)
        self.holding = False

    def reset(self):
        self.robots.clear(); self.actors.clear(); self.history.clear()
        self.holding = False

    def observe(self, kind, stamp, values):
        if stamp < 0 or not all(math.isfinite(v) for v in values):
            return
        # All poses must share the exact ECM sample timestamp and world frame.
        buf = self.robots if kind == 'robot' else self.actors
        buf[stamp] = tuple(values)
        if len(buf) > 40:
            del buf[min(buf)]
        if stamp in self.robots and stamp in self.actors:
            if not self.history or stamp > self.history[-1][0]:
                self.history.append((stamp, self.robots[stamp], self.actors[stamp]))
            self.robots.pop(stamp); self.actors.pop(stamp)

    def evaluate(self, now_ns, v):
        def missing(reason):
            return dict(scale=0.0, reason=reason, current_m=None,
                        predicted_m=None, closest_time_s=None)
        if not math.isfinite(v):
            return missing('nonfinite_command')
        if not self.history:
            return missing('no_paired_pose')
        t, robot, actor = self.history[-1]
        age = (now_ns-t)*1e-9
        if age < -0.02:
            self.reset()
            return missing('clock_reset')
        if age < 0 or age > 0.3:
            return missing('stale_or_future_pose')
        if len(self.history) < 2:
            return missing('insufficient_history')
        target = t - 500_000_000
        # Select a sample close to the desired 0.5-second history window.
        old = min(self.history, key=lambda p: abs(p[0]-target))
        dt = (t-old[0])*1e-9
        if not 0.4 <= dt <= 0.65:
            return missing('insufficient_velocity_window')
        recent = [p for p in self.history if p[0] >= old[0]]
        if any(b[0]-a[0] > 250_000_000 for a,b in zip(recent,recent[1:])):
            return missing('measurement_gap')
        x,y,yaw = robot
        ax,ay = actor
        avx,avy = (ax-old[2][0])/dt, (ay-old[2][1])/dt
        rx,ry = ax-x,ay-y
        current = math.hypot(rx,ry)
        # Estimate robot motion from candidate linear speed and world heading.
        # Straight-line approximation; angular curvature and braking not modeled.
        predicted, when = closest_approach(rx,ry,avx-v*math.cos(yaw),avy-v*math.sin(yaw))
        # A stopped robot may still be approached by the pedestrian.
        # Hysteresis reduces oscillation on repeated threshold crossings.
        if predicted <= .8 or (self.holding and predicted < .95):
            self.holding = True
            scale, reason = 0.0, 'proximity_hold'
        else:
            self.holding = False
            scale = min(1.0, max(0.0, (predicted-.8)/.4))
            reason = 'proximity_slow' if scale < 1.0 else 'clear'
        return dict(scale=scale, reason=reason, current_m=current,
                    predicted_m=predicted, closest_time_s=when)


def applied_scale(mode, scale):
    if mode in ('off','shadow'):
        return 1.0
    if mode == 'active' and math.isfinite(scale):
        return min(1.0,max(0.0,scale))
    return 0.0
