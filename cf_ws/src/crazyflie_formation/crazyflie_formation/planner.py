"""편대 DMPC 계획기 (ROS 없음).

- 가상 리더가 목표점(스타트 또는 골)으로 움직이고, 각 기체의 기준은 리더 + 자기 자리 오프셋이다.
- 매 틱 기체별 QP(mpc.AgentQP)를 차례로 푼다. 봉에 가까운 기체가 먼저 풀고, 뒤 기체는 앞 기체의
  새 계획을 피해서 푼다(순차 DMPC). 아직 안 푼 기체는 직전 계획을 예측으로 쓴다.
- 풀린 계획 전체를 다시 검사해서 기체 간 거리가 모자라면 이번 틱 결과를 버리고 직전 계획을 유지한다.
  모든 계획은 지평 끝에서 정지하므로, 계속 실패해도 기체는 제자리에 멈춰 선다.
- 계획은 '명령 상태'에서 이어서 푼다(plan-from-plan). 실제 위치가 명령과 크게 벌어진 기체만
  resync()로 실제 상태에서 다시 시작한다.
"""

import itertools
import math
import time

import numpy as np

from .mpc import COLLISION, COMFORT, OBSTACLE, AgentQP
from .settings import formation_offsets, validate


class Plan:
    """등가속도 구간 N개. 끝난 뒤에는 마지막 위치에 정지."""

    def __init__(self, t0, dt, positions, velocities, accelerations):
        self.t0, self.dt = t0, dt
        self.p, self.v, self.a = positions, velocities, accelerations
        self.N = len(accelerations)

    @classmethod
    def hover(cls, t0, dt, steps, position):
        p = np.tile(np.asarray(position, dtype=float), (steps + 1, 1))
        return cls(t0, dt, p, np.zeros_like(p), np.zeros((steps, 3)))

    def sample(self, t):
        e = t - self.t0
        if e <= 0:
            return self.p[0].copy(), self.v[0].copy(), self.a[0].copy()
        if e >= self.N * self.dt:
            return self.p[-1].copy(), np.zeros(3), np.zeros(3)
        k = min(int(e / self.dt), self.N - 1)
        tau = e - k * self.dt
        a = self.a[k]
        return self.p[k] + self.v[k] * tau + 0.5 * a * tau**2, self.v[k] + a * tau, a.copy()

    def positions(self, t, steps):
        """t, t+dt, ... t+steps*dt 에서의 위치 (steps+1, 3)."""
        e = np.maximum(t - self.t0 + np.arange(steps + 1) * self.dt, 0.0)
        k = np.minimum((e / self.dt).astype(int), self.N - 1)
        tau = (e - k * self.dt)[:, None]
        result = self.p[k] + self.v[k] * tau + 0.5 * self.a[k] * tau**2
        result[e >= self.N * self.dt] = self.p[-1]
        return result


class Leader:
    """편대 중심점. 목표까지 직선으로 가속 → 순항 → 감속한다."""

    def __init__(self, position, cruise, acceleration):
        self.pos = np.asarray(position, dtype=float).copy()
        self.target = self.pos.copy()
        self.speed = 0.0
        self.cruise, self.accel = float(cruise), float(acceleration)

    def go(self, target):
        self.target = np.asarray(target, dtype=float).copy()
        self.speed = 0.0

    def _step(self, pos, speed, dt, scale):
        d = self.target - pos
        dist = float(np.linalg.norm(d))
        if dist < 1e-4:
            return self.target.copy(), 0.0, np.zeros(3)
        wanted = min(self.cruise * scale, math.sqrt(2 * self.accel * dist))
        speed = speed + min(max(wanted - speed, -self.accel * dt), self.accel * dt)
        step = min(max(speed, 0.0) * dt, dist)
        return pos + d / dist * step, speed, d / dist * (step / dt)

    def advance(self, dt, scale):
        self.pos, self.speed, _ = self._step(self.pos, self.speed, dt, scale)

    def predict(self, steps, dt, scale):
        pos, speed = self.pos.copy(), self.speed
        positions, velocities = [pos.copy()], [np.zeros(3)]
        for _ in range(steps):
            pos, speed, vel = self._step(pos, speed, dt, scale)
            positions.append(pos.copy())
            velocities.append(vel)
        return np.array(positions), np.array(velocities)

    @property
    def arrived(self):
        return float(np.linalg.norm(self.target - self.pos)) < 1e-3


class FormationPlanner:
    def __init__(self, names, cfg):
        self.names = tuple(sorted(names))
        validate(cfg, len(self.names))
        self.cfg = cfg
        self.qp = AgentQP(cfg)
        self.N, self.dt = self.qp.N, self.qp.dt
        route = cfg['route']
        self.height = float(route['height'])
        self.anchors = {'start': np.array([*route['start'], self.height]), 'goal': np.array([*route['goal'], self.height])}
        self.offsets_list = formation_offsets(cfg, len(self.names))
        self.offsets = dict(zip(self.names, self.offsets_list))   # assign()이 실제 위치에 맞게 다시 배정
        self.leader = Leader(self.anchors['start'], route['cruise_speed'], route['cruise_acceleration'])
        sep = cfg['separation']
        self.d_min, self.d_comfort = float(sep['minimum']), float(sep['comfort'])
        self.E = np.array([1.0, 1.0, 1.0 / float(sep['vertical_ratio'])])
        self.Eo = np.array([1.0, 1.0, 1.0 / float(cfg['obstacles']['vertical_ratio'])])
        self.vmax = np.array([cfg['limits']['speed']] * 2 + [cfg['limits']['vertical_speed']])
        self.plans = {}
        self.hold_points = None      # 착륙 전 제자리 정지용 기준점
        self.obstacles = []          # [(name, position, velocity)]
        self._resync = {}
        self._last = None
        self.destination = 'start'
        self.info = {}

    # ---- 설정 ----
    def reset(self, positions, now):
        """이륙 직후: 각 기체의 명령 상태를 그 자리 정지로 초기화한다."""
        self.plans = {name: Plan.hover(now, self.dt, self.N, positions[name]) for name in self.names}
        self.hold_points, self._resync, self._last = None, {}, now

    def hover_at_takeoff(self, positions, now):
        """Capture the measured takeoff layout while keeping mission anchors intact."""
        self.reset(positions, now)
        centre = np.mean(list(positions.values()), axis=0)
        self.leader = Leader(centre, self.leader.cruise, self.leader.accel)
        self.offsets = {name: position - centre for name, position in positions.items()}
        self.destination = 'hover'

    def assign(self, anchor='start'):
        """현재 위치에서 이동 거리(제곱 합)가 가장 작게 자리를 배정한다. 서로 엇갈려 지나가는 일을 줄인다."""
        centre = self.anchors[anchor]
        current = [self.plans[name].p[0] for name in self.names]
        best, best_cost = None, math.inf
        candidates = itertools.permutations(range(len(self.names))) if len(self.names) <= 7 else [tuple(range(len(self.names)))]
        for order in candidates:
            cost = sum(float(np.sum((current[i] - centre - self.offsets_list[slot])**2)) for i, slot in enumerate(order))
            if cost < best_cost:
                best, best_cost = order, cost
        self.offsets = {name: self.offsets_list[slot] for name, slot in zip(self.names, best)}
        self.leader = Leader(centre, self.leader.cruise, self.leader.accel)
        self.destination = anchor

    def go(self, anchor):
        self.leader.go(self.anchors[anchor])
        self.destination = anchor
        self.hold_points = None

    def hold(self, now):
        """모든 기체를 지금 자리 근처에 세운다(착륙 직전). 충돌·장애물 제약은 계속 적용된다."""
        self.hold_points = {}
        for name in self.names:
            p, v, _ = self.plans[name].sample(now)
            self.hold_points[name] = p + v * 0.3

    def resync(self, name, position, velocity):
        """다음 계획을 명령 상태가 아닌 실제 상태에서 시작한다(추종 오차가 클 때)."""
        self._resync[name] = (np.asarray(position, dtype=float), np.clip(np.asarray(velocity, dtype=float), -self.vmax, self.vmax))

    def set_obstacles(self, obstacles):
        self.obstacles = [(n, np.asarray(p, dtype=float), np.asarray(v, dtype=float)) for n, p, v in obstacles]

    # ---- 조회 ----
    def sample(self, now):
        return {name: self.plans[name].sample(now) for name in self.names}

    def slots(self):
        return {name: self.leader.pos + self.offsets[name] for name in self.names}

    def formation_error(self, now):
        slots = self.slots()
        return {name: float(np.linalg.norm(self.plans[name].sample(now)[0] - slots[name])) for name in self.names}

    def formed(self, now, positions=None):
        """편대 자리에 들어왔는가. positions(실제 위치)를 주면 그것으로 판단한다."""
        slots, tol = self.slots(), self.cfg['flight']['formed_tolerance']
        if positions is None:
            positions = {name: self.plans[name].sample(now)[0] for name in self.names}
        return all(np.linalg.norm(np.asarray(positions[name]) - slots[name]) <= tol for name in self.names)

    # ---- 계획 ----
    def _scale(self, now):
        """편대가 흐트러진 만큼 리더를 늦춘다 (slow_error부터 줄이고 stop_error에서 멈춤)."""
        route = self.cfg['route']
        worst = max(self.formation_error(now).values())
        return float(np.clip((route['stop_error'] - worst) / (route['stop_error'] - route['slow_error']), 0.0, 1.0))

    def _obstacle_forecast(self):
        """[(중심 (N+1,3), 반경 (N+1,))]: 등속 예측(prediction_time까지) + 시간에 따라 커지는 반경."""
        obs = self.cfg['obstacles']
        tau = np.arange(self.N + 1) * self.dt
        result = []
        for _, position, velocity in self.obstacles:
            centre = position + np.minimum(tau, obs['prediction_time'])[:, None] * velocity
            radius = obs['radius'] + np.minimum(obs['growth'] * tau, obs['max_growth'])
            result.append((centre, radius))
        return result

    def _rows(self, name, nominal, neighbours, forecasts):
        """선형화한 반공간 제약들. 거리 함수가 볼록이라 선형화는 항상 실제 거리보다 보수적이다."""
        ks_all, normals, rhs, kinds = [], [], [], []
        ks = np.arange(1, self.N + 1)
        near = False
        for other, theirs in neighbours.items():
            d = (nominal[1:] - theirs[1:]) * self.E
            g = np.linalg.norm(d, axis=1)
            bad = g < 1e-6           # 겹친 예측: 자기 자리 방향으로 벌린다
            if bad.any():
                spare = (self.offsets[name] - self.offsets[other]) * self.E
                d[bad], g[bad] = spare, np.linalg.norm(spare) or 1.0
            normal = d * self.E / g[:, None]
            base = np.einsum('ki,ki->k', normal, theirs[1:])
            # 이미 최소 거리 안쪽이면 '지금보다 더 가까워지지 않기'만 요구해서 풀 수 있게 하고, 벌어지게 둔다.
            now_gap = float(np.linalg.norm((nominal[0] - theirs[0]) * self.E))
            for distance, kind in ((min(self.d_min, now_gap), COLLISION), (self.d_comfort, COMFORT)):
                ks_all.append(ks)
                normals.append(normal)
                rhs.append(distance + base)
                kinds.append(np.full(self.N, kind))
        for centre, radius in forecasts:
            d = (nominal[1:] - centre[1:]) * self.Eo
            g = np.linalg.norm(d, axis=1)
            use = g <= radius[1:] + 2.0
            if not use.any():
                continue
            near = True
            bad = g < 1e-6
            d[bad], g[bad] = np.array([1.0, 0.0, 0.0]), 1.0
            normal = d * self.Eo / g[:, None]
            ks_all.append(ks[use])
            normals.append(normal[use])
            rhs.append((radius[1:] + np.einsum('ki,ki->k', normal, centre[1:]))[use])
            kinds.append(np.full(int(use.sum()), OBSTACLE))
        if not ks_all:
            return None, near
        return (np.concatenate(ks_all), np.vstack(normals), np.concatenate(rhs), np.concatenate(kinds)), near

    def step(self, now):
        """모든 기체를 다시 계획한다. 반환: 진단 dict (status, failed, solve_ms, ...)."""
        started = time.perf_counter()
        elapsed = min(max(now - self._last, 0.0), 0.2) if self._last is not None else 0.0
        self._last = now
        scale = 0.0 if self.hold_points is not None else self._scale(now)
        self.leader.advance(elapsed, scale)
        lead_p, lead_v = self.leader.predict(self.N, self.dt, scale)
        forecasts = self._obstacle_forecast()

        def urgency(name):
            p = self.plans[name].sample(now)[0]
            return min((float(np.linalg.norm((p - c[0]) * self.Eo)) for c, _ in forecasts), default=math.inf)

        order = sorted(self.names, key=lambda n: (urgency(n), n))
        old, new, failed = self.plans, {}, []
        iterations = max(1, int(self.cfg['mpc']['sqp_iterations']))
        for name in order:
            plan = old[name]
            if name in self._resync:
                p0, v0 = self._resync[name]
                a_prev = np.zeros(3)
                nominal = np.tile(p0, (self.N + 1, 1))
                warm = None
            else:
                p0, v0, a_prev = plan.sample(now)
                nominal = plan.positions(now, self.N)
                warm = np.array([plan.sample(now + (k + 0.5) * self.dt)[2] for k in range(self.N)])
            if self.hold_points is not None:
                ref_p, ref_v = np.tile(self.hold_points[name], (self.N, 1)), np.zeros((self.N, 3))
            else:
                ref_p, ref_v = lead_p[1:] + self.offsets[name], lead_v[1:]
            neighbours = {other: (new[other] if other in new else old[other]).positions(now, self.N) for other in self.names if other != name}
            solution = None
            for _ in range(iterations):
                rows, near = self._rows(name, nominal, neighbours, forecasts)
                attempt = self.qp.solve(p0, v0, a_prev, ref_p, ref_v, rows, warm)
                if attempt is None:
                    break
                solution = attempt
                nominal, warm = attempt[0], attempt[2]
                if not near:
                    break   # 장애물이 멀면 한 번이면 충분하다
            if solution is None:
                failed.append(name)
                new[name] = plan
            else:
                new[name] = Plan(now, self.dt, solution[0], solution[1], solution[2])

        # 새 계획끼리 실제로 떨어져 있는지 확인. 이미 너무 가까운 쌍은 '더 가까워지지 않으면' 통과시켜 벌어질 수 있게 한다.
        predicted = {name: new[name].positions(now, self.N) for name in self.names}
        conflict, closest = None, math.inf
        for a, b in itertools.combinations(self.names, 2):
            gaps = np.linalg.norm((predicted[a] - predicted[b]) * self.E, axis=1)
            closest = min(closest, float(gaps[1:].min()))
            if gaps[1:].min() < min(self.d_min - 0.03, gaps[0] - 0.01):
                conflict = (a, b, float(gaps[1:].min()))
                break
        if conflict:
            status = 'FALLBACK'          # 이번 틱 결과를 버리고 직전 계획(끝에서 정지)을 그대로 따른다
        else:
            self.plans = new
            self._resync = {name: value for name, value in self._resync.items() if name in failed}
            status = 'DEGRADED' if failed else 'OK'
        self.info = dict(status=status, failed=failed, conflict=conflict, scale=scale, order=order, closest_planned=closest,
                         solve_ms=(time.perf_counter() - started) * 1e3)
        return self.info
