"""formation.yaml 읽기·기본값·검증, 편대 오프셋 계산. ROS 없이 쓸 수 있다."""

import copy
import math
from pathlib import Path

import numpy as np
import yaml

DEFAULTS = {
    'frame': 'world',
    'mode': 'mission',            # mission: 스타트→골 편대비행 / hover: 이륙 후 편대 자세만 유지
    'state_source': 'poses',      # poses: 모캡 /poses, tf: /tf (시뮬레이션), pose: /cfN/pose (기체 추정값)
    'route': {
        'start': [-1.0, 0.0], 'goal': [1.0, 0.0], 'height': 1.0,
        'cruise_speed': 0.3, 'cruise_acceleration': 0.3,
        'slow_error': 0.15, 'stop_error': 0.5,
    },
    'formation': {'shape': 'square', 'spacing': 0.8, 'align_with_route': True, 'offsets': []},
    'bounds': [[-1.8, -1.5, 0.5], [1.8, 1.5, 1.5]],
    'limits': {'speed': 0.7, 'acceleration': 1.5, 'vertical_speed': 0.4, 'vertical_acceleration': 1.0},
    'separation': {'minimum': 0.40, 'comfort': 0.55, 'vertical_ratio': 2.5},
    'obstacles': {
        'enabled': True, 'names': ['wand'], 'radius': 0.45, 'vertical_ratio': 2.0,
        'prediction_time': 0.5, 'growth': 0.25, 'max_growth': 0.25,
        'timeout': 0.5, 'max_speed': 3.0, 'velocity_filter': 0.08,
    },
    'mpc': {
        'dt': 0.1, 'steps': 15, 'plan_rate': 20.0, 'stream_rate': 50.0, 'sqp_iterations': 2,
        'solver_tolerance': 1e-3, 'solver_iterations': 1500,
        'weights': {
            'position': 1.0, 'height': 3.0, 'velocity': 0.3, 'acceleration': 0.05, 'jerk': 0.3,
            'terminal_gain': 3.0,
            'comfort_slack': 3.0, 'comfort_slack_quadratic': 30.0,
            'obstacle_slack': 60.0, 'obstacle_slack_quadratic': 200.0,
        },
    },
    'flight': {
        'takeoff_duration': 3.5, 'takeoff_timeout': 12.0,
        'land_speed': 0.2, 'land_height': 0.04, 'land_settle': 0.5, 'land_timeout': 4.0,
        'formed_tolerance': 0.12, 'hold_before_go': 3.0,
        'auto_go': True, 'auto_land': False, 'auto_land_delay': 5.0,
    },
    'safety': {
        'pose_timeout': 0.5, 'max_tracking_error': 0.6, 'tracking_error_time': 0.5,
        'tracking_reset_distance': 0.3, 'geofence_margin': 0.3,
        'start_stable_window': 0.5, 'start_stable_spread': 0.05, 'start_timeout': 10.0,
        'ground_height': 0.15,
    },
}


def _merge(base, extra, path=''):
    for key, value in extra.items():
        if key not in base:
            raise ValueError(f'formation.yaml: 알 수 없는 항목 {path}{key}')
        if isinstance(base[key], dict):
            if not isinstance(value, dict):
                raise ValueError(f'formation.yaml: {path}{key}는 하위 항목이 필요합니다.')
            _merge(base[key], value, f'{path}{key}.')
        else:
            base[key] = value
    return base


def parse_xy(text, label):
    """'x,y' 실행 인자 → [x, y]."""
    try:
        values = [float(v) for v in str(text).split(',')]
    except ValueError:
        raise ValueError(f'{label}: "{text}"는 x,y 형식이어야 합니다. 예) {label}:=-1.0,0.0') from None
    if len(values) != 2 or not all(math.isfinite(v) for v in values):
        raise ValueError(f'{label}: "{text}"는 x,y 두 숫자가 필요합니다.')
    return values


def load(path=None, overrides=None, *, hardware=False):
    """공통 YAML → 실물 실행 시 hardware 항목 → 실행 인자 순으로 적용한다."""
    cfg = copy.deepcopy(DEFAULTS)
    if path:
        data = yaml.safe_load(Path(path).read_text()) or {}
        if not isinstance(data, dict):
            raise ValueError(f'{path}: 최상위는 매핑이어야 합니다.')
        hardware_settings = data.pop('hardware', {})
        _merge(cfg, data)
        if hardware:
            if not isinstance(hardware_settings, dict):
                raise ValueError(f'{path}: hardware는 매핑이어야 합니다.')
            _merge(cfg, hardware_settings)
    if overrides:
        _merge(cfg, overrides)
    validate(cfg)
    return cfg


def validate(cfg, count=None):
    if cfg['mode'] not in ('mission', 'hover'):
        raise ValueError('mode는 mission 또는 hover입니다.')
    if cfg['state_source'] not in ('poses', 'tf', 'pose'):
        raise ValueError('state_source는 poses / tf / pose 중 하나입니다.')
    route, sep, limits, mpc = cfg['route'], cfg['separation'], cfg['limits'], cfg['mpc']
    low, high = np.asarray(cfg['bounds'], dtype=float)
    if low.shape != (3,) or high.shape != (3,) or np.any(high <= low):
        raise ValueError('bounds는 [[x최소, y최소, z최소], [x최대, y최대, z최대]]입니다.')
    for key in ('start', 'goal'):
        if len(route[key]) != 2:
            raise ValueError(f'route.{key}는 [x, y]입니다.')
    if not low[2] <= route['height'] <= high[2]:
        raise ValueError(f"route.height {route['height']}가 bounds의 높이 범위 [{low[2]}, {high[2]}] 밖입니다.")
    if not 0 < sep['minimum'] < sep['comfort']:
        raise ValueError('separation: 0 < minimum < comfort 이어야 합니다.')
    if route['cruise_speed'] >= limits['speed']:
        raise ValueError('route.cruise_speed는 limits.speed보다 작아야 기체가 편대를 따라갑니다.')
    if route['cruise_acceleration'] >= limits['acceleration']:
        raise ValueError('route.cruise_acceleration은 limits.acceleration보다 작아야 합니다.')
    if not 0 < route['slow_error'] < route['stop_error']:
        raise ValueError('route: 0 < slow_error < stop_error 이어야 합니다.')
    if mpc['plan_rate'] > mpc['stream_rate']:
        raise ValueError('mpc.plan_rate는 stream_rate 이하여야 합니다.')
    # 지평 안에 최고 속도에서 멈출 수 있어야 '끝에서 정지' 제약이 항상 풀린다.
    if limits['speed'] / limits['acceleration'] > mpc['dt'] * mpc['steps'] * 0.8:
        raise ValueError('mpc 지평(dt*steps)이 최고 속도에서 멈추기에 너무 짧습니다.')
    if count is not None:
        offsets = formation_offsets(cfg, count)
        gaps = [np.linalg.norm(a - b) for i, a in enumerate(offsets) for b in offsets[i + 1:]]
        if gaps and min(gaps) < sep['comfort']:
            raise ValueError(f"편대 간격 {min(gaps):.2f} m가 separation.comfort {sep['comfort']} m보다 좁습니다. "
                             'formation.spacing을 키우거나 comfort를 줄이세요.')
        for label in ('start', 'goal'):
            anchor = np.array([*route[label], route['height']])
            for offset in offsets:
                point = anchor + offset
                if np.any(point[:2] < low[:2]) or np.any(point[:2] > high[:2]):
                    raise ValueError(f'route.{label} {route[label]}에 편대를 놓으면 ({point[0]:.2f}, {point[1]:.2f})가 '
                                     f'bounds 밖입니다. {label} 또는 bounds/spacing을 고치세요.')
    return cfg


def formation_offsets(cfg, count):
    """편대 중심 기준 자리 오프셋 (count, 3). align_with_route면 x축 = 스타트→골 방향."""
    form = cfg['formation']
    shape, s = form['shape'], float(form['spacing'])
    if shape == 'custom':
        offsets = np.asarray(form['offsets'], dtype=float)
        if offsets.shape == (count, 2):
            offsets = np.hstack([offsets, np.zeros((count, 1))])
        if offsets.shape != (count, 3):
            raise ValueError(f'formation.offsets는 기체 수({count})만큼의 [x, y] 또는 [x, y, z]입니다.')
    elif shape in ('line', 'column'):
        across = (np.arange(count) - (count - 1) / 2) * s
        zeros = np.zeros(count)
        offsets = np.stack([zeros, across, zeros], axis=1) if shape == 'line' else np.stack([across, zeros, zeros], axis=1)
    elif shape in ('square', 'diamond'):
        if count == 1:
            offsets = np.zeros((1, 3))
        else:
            # 변의 길이가 spacing인 정다각형. 4대면 square는 변이 축과 나란하고 diamond는 꼭짓점이 앞을 본다.
            radius = s / (2 * math.sin(math.pi / count))
            phase = math.pi / count if shape == 'square' else 0.0
            angles = phase + 2 * math.pi * np.arange(count) / count
            offsets = np.stack([radius * np.cos(angles), radius * np.sin(angles), np.zeros(count)], axis=1)
    else:
        raise ValueError('formation.shape는 square / diamond / line / column / custom 중 하나입니다.')
    if form['align_with_route']:
        d = np.asarray(cfg['route']['goal'], dtype=float) - np.asarray(cfg['route']['start'], dtype=float)
        if np.linalg.norm(d) > 1e-6:
            c, sn = d / np.linalg.norm(d)
            rotation = np.array([[c, -sn, 0.0], [sn, c, 0.0], [0.0, 0.0, 1.0]])
            offsets = offsets @ rotation.T
    return offsets
