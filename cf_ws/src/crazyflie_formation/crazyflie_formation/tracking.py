"""모캡 위치 → 위치·속도 추정 (기체와 봉 공용). ROS 없음."""

import math

import numpy as np


class Track:
    """위치 샘플을 받아 저역통과한 속도를 낸다. NaN(모캡이 놓친 프레임)과 순간이동은 버린다."""

    def __init__(self, time_constant=0.08, max_speed=10.0):
        self.tau, self.max_speed = float(time_constant), float(max_speed)
        self.position = None
        self.velocity = np.zeros(3)
        self.stamp = None
        self.history = []     # (stamp, position): 이륙 전 정지 판정용

    def update(self, position, stamp):
        position = np.asarray(position, dtype=float)
        if position.shape != (3,) or not np.all(np.isfinite(position)):
            return False
        if self.position is not None:
            dt = stamp - self.stamp
            if dt <= 1e-4:
                return False
            if dt > 0.3:
                self.velocity = np.zeros(3)      # 끊겼다가 다시 잡힘: 이전 속도는 의미 없다
            else:
                raw = (position - self.position) / dt
                speed = float(np.linalg.norm(raw))
                if speed > self.max_speed:
                    raw *= self.max_speed / speed
                alpha = dt / (self.tau + dt)
                self.velocity = self.velocity + alpha * (raw - self.velocity)
        self.position, self.stamp = position, stamp
        self.history.append((stamp, position))
        while len(self.history) > 2 and stamp - self.history[1][0] >= 1.0:
            self.history.pop(0)
        return True

    def age(self, now):
        return math.inf if self.stamp is None else now - self.stamp

    def stable_at(self, target, since, tolerance, max_gap):
        """Use a full second of measurements after capture, including between planner ticks."""
        if self.stamp is None or self.stamp - since < 1.0:
            return False
        previous = self.history[0][0]
        if previous > self.stamp - 1.0:
            return False
        for stamp, position in self.history:
            if stamp - previous > max_gap or np.linalg.norm(position - target) > tolerance:
                return False
            previous = stamp
        return True

    def spread(self, window):
        """최근 window초 동안 축별 최대 흔들림 [m]. 아직 window만큼 안 모였으면 None."""
        if not self.history or self.history[-1][0] - self.history[0][0] < window * 0.9:
            return None
        recent = np.array([p for t, p in self.history if self.history[-1][0] - t <= window])
        return float((recent.max(axis=0) - recent.min(axis=0)).max())


class ObstacleTracker:
    """이름별 장애물 추적. timeout 넘게 안 보이면 장애물 목록에서 뺀다."""

    def __init__(self, cfg):
        self.cfg = cfg['obstacles']
        self.tracks = {name: Track(self.cfg['velocity_filter'], self.cfg['max_speed']) for name in self.cfg['names']}

    def update(self, name, position, stamp):
        return name in self.tracks and self.tracks[name].update(position, stamp)

    def current(self, now):
        """[(name, position, velocity)]. 마지막 샘플 이후 시간만큼 등속으로 당겨 온 위치를 준다."""
        result = []
        if not self.cfg['enabled']:
            return result
        for name, track in self.tracks.items():
            age = track.age(now)
            if age <= self.cfg['timeout']:
                lead = min(max(age, 0.0), 0.1)
                result.append((name, track.position + track.velocity * lead, track.velocity.copy()))
        return result
