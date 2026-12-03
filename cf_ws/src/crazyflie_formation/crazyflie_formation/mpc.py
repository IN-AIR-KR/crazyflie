"""기체 한 대의 MPC QP (이중 적분기, 가속도 입력).

TinyMPC와 같은 문제 형태다: LQ 추종 비용 + 상자 제약 + 선형화한 반공간(half-space) 제약.
지금은 중앙 PC에서 OSQP로 푼다. 나중에 solve()만 TinyMPC ADMM으로 바꿔 비교할 수 있다.

결정 변수 x = [a_0 .. a_{N-1} (3N개), 여유거리 슬랙 N, 장애물 슬랙 N]
  - 기체 간 최소 거리 : 슬랙 없는 하드 제약. 못 풀면 계획기가 직전 계획(끝에서 정지)을 유지한다.
  - 여유 슬랙   : 최소 거리보다 조금 넓은 '편한 거리'. 벌점이 작아 이웃이 밀려오면 부드럽게 비켜 준다.
  - 장애물 슬랙 : 봉(동적 장애물). 벌점이 커서 편대 유지보다 회피가 항상 우선한다.
"""

import numpy as np
import osqp
from scipy import sparse

COLLISION, COMFORT, OBSTACLE = -1, 0, 1   # COLLISION은 슬랙 없음


class AgentQP:
    def __init__(self, cfg):
        """cfg: settings.load()가 돌려준 dict (mpc, limits, bounds 사용)."""
        mpc, limits = cfg['mpc'], cfg['limits']
        self.N, self.dt = N, dt = int(mpc['steps']), float(mpc['dt'])
        self.nu = nu = 3 * N
        self.ns = ns = 2 * N
        self.n = nu + ns
        # p_k = p0 + k*dt*v0 + P[k] @ u,  v_k = v0 + V[k] @ u  (구간별 등가속도, 오차 없음)
        self.P = np.zeros((N + 1, 3, nu))
        self.V = np.zeros((N + 1, 3, nu))
        for k in range(1, N + 1):
            for j in range(k):
                self.P[k, :, 3*j:3*j+3] = np.eye(3) * dt**2 * (k - j - 0.5)
                self.V[k, :, 3*j:3*j+3] = np.eye(3) * dt
        self.Pm = self.P[1:].reshape(3 * N, nu)
        self.Vm = self.V[1:].reshape(3 * N, nu)

        w = mpc['weights']
        ramp = np.repeat(np.linspace(1.0, float(w['terminal_gain']), N), 3)
        self.wp = np.tile([w['position'], w['position'], w['height']], N) * ramp
        self.wv = np.full(3 * N, float(w['velocity']))
        self.w_jerk = float(w['jerk'])
        D = np.eye(nu)
        for k in range(1, N):
            D[3*k:3*k+3, 3*k-3:3*k] -= np.eye(3)
        Huu = (self.Pm.T @ (self.wp[:, None] * self.Pm) + self.Vm.T @ (self.wv[:, None] * self.Vm)
               + np.eye(nu) * float(w['acceleration']) + D.T @ D * self.w_jerk)
        quad = np.repeat([w['comfort_slack_quadratic'], w['obstacle_slack_quadratic']], N)
        H = np.zeros((self.n, self.n))
        H[:nu, :nu] = 2 * Huu
        H[nu:, nu:] = np.diag(2 * quad.astype(float))
        self.H = sparse.csc_matrix(np.triu(H))
        self.q_slack = np.repeat([w['comfort_slack'], w['obstacle_slack']], N).astype(float)

        self.eps, self.max_iter = float(mpc['solver_tolerance']), int(mpc['solver_iterations'])
        low, high = np.asarray(cfg['bounds'], dtype=float)
        self.low, self.high = low, high
        self.vmax = np.tile([limits['speed'], limits['speed'], limits['vertical_speed']], N).astype(float)
        self.amax = np.tile([limits['acceleration'], limits['acceleration'], limits['vertical_acceleration']], N).astype(float)
        z = np.zeros
        self.A_fixed = np.vstack([
            np.hstack([self.Pm, z((3 * N, ns))]),             # 위치 경계
            np.hstack([self.Vm, z((3 * N, ns))]),             # 속도 상자
            np.hstack([np.eye(nu), z((nu, ns))]),             # 가속도 상자
            np.hstack([self.V[N], z((3, ns))]),               # 지평 끝에서 정지 (실패 시 이전 계획이 안전한 근거)
            np.hstack([z((ns, nu)), np.eye(ns)]),             # 슬랙 >= 0
        ])

    def solve(self, p0, v0, a_prev, ref_p, ref_v, rows=None, warm=None):
        """p0, v0: 시작 상태. a_prev: 직전 가속도(저크 비용). ref_p/ref_v: (N,3) k=1..N의 기준.
        rows: (ks (m,), normals (m,3), rhs (m,), kinds (m,)) → normal · p_k (+ slack[kind][k]) >= rhs. kind=COLLISION이면 슬랙 없음.
        반환: (positions (N+1,3), velocities (N+1,3), accelerations (N,3), slack 최댓값 2개) 또는 None."""
        N, nu, dt = self.N, self.nu, self.dt
        p0, v0 = np.asarray(p0, dtype=float), np.asarray(v0, dtype=float)
        steps = np.arange(1, N + 1)[:, None] * dt
        free_p = p0 + steps * v0                      # 입력이 0일 때의 위치
        q = np.zeros(self.n)
        q[:nu] = (2 * self.Pm.T @ (self.wp * (free_p - ref_p).reshape(-1))
                  + 2 * self.Vm.T @ (self.wv * (np.tile(v0, N) - np.asarray(ref_v).reshape(-1))))
        q[:3] -= 2 * self.w_jerk * np.asarray(a_prev, dtype=float)
        q[nu:] = self.q_slack

        v_tile = np.tile(v0, N)
        inf = np.full(self.ns, np.inf)
        lower = np.concatenate([np.tile(self.low, N) - free_p.reshape(-1), -self.vmax - v_tile, -self.amax, -v0, np.zeros(self.ns)])
        upper = np.concatenate([np.tile(self.high, N) - free_p.reshape(-1), self.vmax - v_tile, self.amax, -v0, inf])
        A = self.A_fixed
        if rows is not None and len(rows[0]):
            ks, normals, rhs, kinds = rows
            extra = np.zeros((len(ks), self.n))
            extra[:, :nu] = np.einsum('mi,mij->mj', normals, self.P[ks])
            soft = kinds >= 0
            extra[np.nonzero(soft)[0], nu + kinds[soft] * N + ks[soft] - 1] = 1.0
            bound = rhs - np.einsum('mi,mi->m', normals, free_p[ks - 1])
            A = np.vstack([A, extra])
            lower = np.concatenate([lower, bound])
            upper = np.concatenate([upper, np.full(len(ks), np.inf)])

        solver = osqp.OSQP()
        solver.setup(P=self.H, q=q, A=sparse.csc_matrix(A), l=lower, u=upper, verbose=False,
                     eps_abs=self.eps, eps_rel=self.eps, max_iter=self.max_iter, polishing=False, warm_starting=True)
        if warm is not None:
            x0 = np.zeros(self.n)
            x0[:nu] = np.asarray(warm).reshape(-1)
            solver.warm_start(x=x0)
        result = solver.solve(raise_error=False)
        if result.info.status_val not in (1, 2) or result.x is None or not np.all(np.isfinite(result.x)):
            return None
        u = result.x[:nu]
        # 솔버 허용오차만큼 넘는 값을 잘라 다음 틱의 시작 상태가 제약 밖으로 나가지 않게 한다.
        u = np.clip(u, -self.amax, self.amax)
        positions = np.vstack([p0, free_p + (self.Pm @ u).reshape(N, 3)])
        velocities = np.vstack([v0, v0 + (self.Vm @ u).reshape(N, 3)])
        velocities[-1] = 0.0
        slack = result.x[nu:].reshape(2, N).max(axis=1)
        return positions, velocities, u.reshape(N, 3), slack
