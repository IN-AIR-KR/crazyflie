"""ROS·기체 없이 편대 DMPC를 돌려 보는 시뮬레이션.

    python3 -m crazyflie_formation.offline_sim                 # 모든 시나리오 요약
    python3 -m crazyflie_formation.offline_sim cross --plot    # 한 시나리오 + 그림(out/cross.png)
    python3 -m crazyflie_formation.offline_sim --config config/formation.yaml

기체는 명령(cmdFullState)을 2차 응답으로 따라가는 점질량이고, 봉은 시나리오가 정한 경로로 움직인다.
계획기에는 실제 노드와 똑같이 '모캡 샘플 → 속도 추정 → 장애물 목록'을 거쳐 넣는다.
"""

import argparse
import math
from pathlib import Path

import numpy as np

from . import settings
from .planner import FormationPlanner
from .tracking import ObstacleTracker, Track

NAMES = ('cf1', 'cf2', 'cf3', 'cf4')


def wand_path(kind, cfg):
    """t(편대가 골로 출발한 뒤 경과 시간), 기체 실제 위치 → 봉 위치 또는 None."""
    start, goal = np.asarray(cfg['route']['start'], float), np.asarray(cfg['route']['goal'], float)
    h = cfg['route']['height']
    along = (goal - start) / np.linalg.norm(goal - start)
    across = np.array([-along[1], along[0]])
    mid = (start + goal) / 2

    def at(xy, z=h):
        return np.array([xy[0], xy[1], z])

    if kind == 'none':
        return lambda t, drones: None
    if kind == 'cross':        # 경로를 가로질러 0.5 m/s로 통과 (편대 한가운데)
        return lambda t, drones: at(mid - along * 0.2 + across * (-1.6 + 0.5 * (t - 1.0))) if 1.0 <= t <= 7.5 else None
    if kind == 'head_on':      # 골 쪽에서 스타트 쪽으로 편대를 마주 보고 통과
        return lambda t, drones: at(goal + along * 0.5 - along * 0.45 * (t - 0.5)) if 0.5 <= t <= 8.5 else None
    if kind == 'side_row':     # 편대 한쪽 줄(자리 y>0)을 따라 마주 오며 통과
        return lambda t, drones: at(goal + along * 0.5 + across * 0.4 - along * 0.45 * (t - 0.5)) if 0.5 <= t <= 8.5 else None
    if kind == 'chase':        # 맨 뒤 기체를 뒤에서 0.5 m/s로 쫓아감 (사람이 봉을 들고 따라가는 상황)
        state = {'pos': None, 't': None}

        def chase(t, drones):
            if not 1.0 <= t <= 8.0:
                return None
            rear = min(drones.values(), key=lambda p: float(p[:2] @ along))
            if state['pos'] is None:
                state['pos'], state['t'] = rear[:2] - along * 1.3, t
            gap = rear[:2] - state['pos']
            reach = 0.5 * (t - state['t'])
            state['pos'] = state['pos'] + gap / max(np.linalg.norm(gap), 1e-6) * min(reach, np.linalg.norm(gap))
            state['t'] = t
            return at(state['pos'])
        return chase
    if kind == 'block':        # 진행 방향 앞에 6초 서 있다가 빠짐
        return lambda t, drones: at(mid + along * 0.3 + across * 0.35) if 0.0 <= t <= 6.0 else None
    if kind == 'swing':        # 걷는 속도로 좌우로 흔듦 (최고 약 0.8 m/s)
        return lambda t, drones: at(mid + across * 1.0 * math.sin(0.8 * (t - 1.0)) - along * 0.1) if 1.0 <= t <= 12.0 else None
    if kind == 'fast':         # 빠르게 휘두름 (최고 약 2 m/s): 기체 성능 한계를 보는 시나리오
        return lambda t, drones: at(mid + across * 1.0 * math.sin(2.0 * (t - 1.0)) - along * 0.1) if 1.0 <= t <= 9.0 else None
    if kind == 'above':        # 편대보다 1 m 위로 지나감: 회피할 필요 없음
        return lambda t, drones: at(mid + across * (-1.6 + 0.5 * (t - 1.0)), h + 1.0) if 1.0 <= t <= 7.5 else None
    raise SystemExit(f'알 수 없는 시나리오: {kind}')


SCENARIOS = ('none', 'cross', 'head_on', 'side_row', 'chase', 'block', 'swing', 'fast', 'above', 'hover')


def run(kind, cfg, seed=0, record=False, duration=40.0):
    rng = np.random.default_rng(seed)
    hover_mode = kind == 'hover'
    wand = wand_path('cross' if hover_mode else kind, cfg)
    planner = FormationPlanner(NAMES, cfg)
    tracker = ObstacleTracker(cfg)
    h = cfg['route']['height']
    start = np.asarray(cfg['route']['start'], float)
    # 바닥에 대충 한 줄로 놓고 이륙한 직후 상태
    pos = {n: np.array([start[0] - 0.3 + 0.05 * i, start[1] - 0.9 + 0.6 * i, h]) + rng.normal(0, 0.02, 3) for i, n in enumerate(NAMES)}
    vel = {n: np.zeros(3) for n in NAMES}
    measured = {n: Track() for n in NAMES}
    sim_dt, omega, zeta = 0.005, 7.0, 0.8
    stream_every = round(1 / cfg['mpc']['stream_rate'] / sim_dt)
    plan_every = round(1 / cfg['mpc']['plan_rate'] / sim_dt)
    mocap_every = 2                      # 100 Hz
    planner.reset(pos, 0.0)
    planner.assign('start')
    command = planner.sample(0.0)
    phase, phase_time, go_time, arrived_time, formed_since = 'FORMING', 0.0, None, None, None
    stats = dict(min_pair=math.inf, min_wand=math.inf, min_wand_xy=math.inf, solve_ms=[], fallback=0, degraded=0, resync=0,
                 max_error_after=0.0, wand_last=None)
    log = []
    wand_pos = None
    for i in range(int(duration / sim_dt)):
        t = i * sim_dt
        # --- 봉 ---
        wand_time = (t - go_time) if go_time is not None else (t - 6.0 if hover_mode else None)
        wand_pos = wand(wand_time, pos) if wand_time is not None else None
        if wand_pos is not None:
            stats['wand_last'] = t
        # --- 모캡 ---
        if i % mocap_every == 0:
            for n in NAMES:
                measured[n].update(pos[n] + rng.normal(0, 0.001, 3), t)
            if wand_pos is not None:
                tracker.update('wand', wand_pos + rng.normal(0, 0.002, 3), t)
        # --- 계획 ---
        if i % plan_every == 0:
            for n in NAMES:
                error = float(np.linalg.norm(measured[n].position - planner.plans[n].sample(t)[0]))
                if error > cfg['safety']['tracking_reset_distance']:
                    planner.resync(n, measured[n].position, measured[n].velocity)
                    stats['resync'] += 1
            planner.set_obstacles(tracker.current(t))
            info = planner.step(t)
            stats['solve_ms'].append(info['solve_ms'])
            stats['fallback'] += info['status'] == 'FALLBACK'
            stats['degraded'] += info['status'] == 'DEGRADED'
            formed = planner.formed(t, {n: measured[n].position for n in NAMES})
            formed_since = (formed_since if formed_since is not None else t) if formed else None
            if phase == 'FORMING' and formed_since is not None and t - formed_since >= 1.0:
                phase, phase_time = 'READY', t
            elif phase == 'READY' and not hover_mode and t - phase_time >= cfg['flight']['hold_before_go']:
                planner.go('goal')
                phase, go_time = 'TRANSIT', t
            elif phase == 'TRANSIT' and planner.leader.arrived and formed_since is not None and t - formed_since >= 1.0:
                phase, arrived_time = 'ARRIVED', t
        # --- 명령 전송 ---
        if i % stream_every == 0:
            command = planner.sample(t)
        # --- 기체 동역학 ---
        for n in NAMES:
            p_cmd, v_cmd, a_cmd = command[n]
            lead = (i % stream_every) * sim_dt     # 기체는 마지막 setpoint를 유지한다
            acc = a_cmd + omega**2 * (p_cmd + v_cmd * lead - pos[n]) + 2 * zeta * omega * (v_cmd - vel[n]) + rng.normal(0, 0.3, 3)
            vel[n] = vel[n] + acc * sim_dt
            pos[n] = pos[n] + vel[n] * sim_dt
        # --- 지표 ---
        for a_i, a in enumerate(NAMES):
            for b in NAMES[a_i + 1:]:
                stats['min_pair'] = min(stats['min_pair'], float(np.linalg.norm(pos[a] - pos[b])))
            if wand_pos is not None:
                stats['min_wand'] = min(stats['min_wand'], float(np.linalg.norm(pos[a] - wand_pos)))
                stats['min_wand_xy'] = min(stats['min_wand_xy'], float(np.linalg.norm((pos[a] - wand_pos)[:2])))
        if record and i % 10 == 0:
            log.append((t, {n: pos[n].copy() for n in NAMES}, None if wand_pos is None else wand_pos.copy(),
                        planner.leader.pos.copy(), max(planner.formation_error(t).values())))
        if hover_mode and t > 16.0:
            break
        if phase == 'ARRIVED' and t - arrived_time > 2.0:
            break
    slots = planner.slots()
    stats['final_error'] = max(float(np.linalg.norm(pos[n] - slots[n])) for n in NAMES)
    stats.update(phase=phase, arrived=arrived_time, go=go_time, end=t, log=log, cfg=cfg)
    return stats


def summarize(kind, stats):
    ms = np.array(stats['solve_ms'])
    wand = f"{stats['min_wand']:.2f} (xy {stats['min_wand_xy']:.2f})" if math.isfinite(stats['min_wand']) else '-'
    took = f"{stats['arrived'] - stats['go']:.1f}s" if stats['arrived'] else '-'
    return (f"{kind:9s} {stats['phase']:8s} 이동 {took:>6s} | 기체간 최소 {stats['min_pair']:.2f} m | 봉-기체 최소 {wand:>16s} m | "
            f"최종 편대오차 {stats['final_error']:.3f} m | 계획 {ms.mean():.1f}/{ms.max():.1f} ms (평균/최대) | "
            f"fallback {stats['fallback']} degraded {stats['degraded']} resync {stats['resync']}")


def plot(kind, stats, directory):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    log, cfg = stats['log'], stats['cfg']
    fig, (ax, ax2) = plt.subplots(1, 2, figsize=(13, 5.5), gridspec_kw={'width_ratios': [1.3, 1]})
    for n in NAMES:
        xy = np.array([entry[1][n][:2] for entry in log])
        ax.plot(xy[:, 0], xy[:, 1], lw=1.4, label=n)
        ax.plot(*xy[-1], 'o', ms=5, color=ax.lines[-1].get_color())
    wand = np.array([entry[2][:2] for entry in log if entry[2] is not None])
    if len(wand):
        ax.plot(wand[:, 0], wand[:, 1], 'k--', lw=1, label='wand')
    low, high = np.asarray(cfg['bounds'])
    ax.add_patch(plt.Rectangle(low[:2], *(high - low)[:2], fill=False, ec='gray', ls=':'))
    ax.plot(*cfg['route']['start'], 'g^', ms=9)
    ax.plot(*cfg['route']['goal'], 'r*', ms=11)
    ax.set_aspect('equal')
    ax.set_title(f'{kind}: top view')
    ax.set_xlabel('x [m]')
    ax.set_ylabel('y [m]')
    ax.legend(fontsize=8, loc='upper left')
    t = np.array([entry[0] for entry in log])
    pair = [min(np.linalg.norm(entry[1][a] - entry[1][b]) for i, a in enumerate(NAMES) for b in NAMES[i + 1:]) for entry in log]
    ax2.plot(t, pair, label='min drone-drone')
    ax2.plot(t, [entry[4] for entry in log], label='max formation error (cmd)')
    near = [min(np.linalg.norm(entry[1][n] - entry[2]) for n in NAMES) if entry[2] is not None else np.nan for entry in log]
    ax2.plot(t, near, label='min drone-wand')
    ax2.axhline(cfg['separation']['minimum'], color='C0', ls=':', lw=0.8)
    ax2.axhline(cfg['obstacles']['radius'], color='C2', ls=':', lw=0.8)
    ax2.set_ylim(0, 2.0)
    ax2.set_xlabel('t [s]')
    ax2.set_ylabel('[m]')
    ax2.legend(fontsize=8)
    ax2.grid(alpha=0.3)
    directory.mkdir(parents=True, exist_ok=True)
    path = directory / f'{kind}.png'
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)
    return path


def main():
    parser = argparse.ArgumentParser(description='편대 DMPC 오프라인 시뮬레이션')
    parser.add_argument('scenarios', nargs='*', help=f"{' / '.join(SCENARIOS)} (비우면 전부)")
    parser.add_argument('--config', default=None, help='formation.yaml 경로 (비우면 기본값)')
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--plot', action='store_true')
    parser.add_argument('--out', default='out')
    opt = parser.parse_args()
    for kind in opt.scenarios or SCENARIOS:
        cfg = settings.load(opt.config)
        stats = run(kind, cfg, opt.seed, record=opt.plot)
        print(summarize(kind, stats))
        if opt.plot:
            print('  그림:', plot(kind, stats, Path(opt.out)))


if __name__ == '__main__':
    main()
