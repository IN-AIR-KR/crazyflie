# crazyflie_formation

모션 캡처(Qualisys) 측위로 Crazyflie 여러 대를 편대 비행시키는 ROS 2 패키지다.

- **hover**: 전 기체 동시 이륙 → 스타트 지점에서 편대 자세 유지
- **mission**: 편대 정렬 → 스타트에서 골까지 편대 이동. 모캡으로 추적한 봉(`wand`)이 다가오면
  가까운 기체가 비켜 가고, 지나가면 원래 편대 자리로 돌아온다.

`crazyflie_mapf`의 코드는 쓰지 않는다(MAPF 계획 없음). Crazyswarm2 서버와 `motion_capture_tracking`만 공유한다.

## 동작 원리

```text
QTM ─→ motion_capture_tracking ─/poses─→ crazyflie_server ─(무선)─→ 기체 (위치 보정)
                                   │
                                   └────→ formation 노드: 기체 위치 + 봉 위치/속도
                                              │  20 Hz  편대 DMPC (기체별 QP, OSQP)
                                              └─ 50 Hz  /cfN/cmd_full_state ─→ crazyflie_server ─→ 기체
```

- **가상 리더**가 스타트→골로 움직이고, 각 기체의 기준 위치는 `리더 + 자기 자리 오프셋`이다.
- 기체마다 1.5초 앞까지 가속도를 정하는 **MPC QP**를 푼다. 비용은 "자기 자리에서 벗어난 정도"라서
  장애물이 없으면 편대를 유지하고, 장애물이 지나가면 스스로 자리로 돌아온다.
- **기체 간 충돌**: 서로의 예측 궤적에 대한 최소 거리 제약(하드). 봉에 가까운 기체가 먼저 풀고,
  나머지는 그 결과를 피해서 푼다(순차 DMPC). 이웃이 밀려오면 미리 조금 비켜 준다(여유 거리).
- **봉 회피**: 모캡 위치를 미분해 0.5초 앞까지 등속 예측하고, 예측이 멀수록 반경을 키운다.
- **편대 대기**: 어느 기체든 자리에서 벗어나면 리더가 속도를 줄이고, 많이 벗어나면 멈춰서 기다린다.
- **실패 시**: QP가 안 풀리거나 새 계획끼리 거리가 모자라면 직전 계획을 그대로 따른다.
  모든 계획은 끝에서 정지하므로 최악의 경우에도 제자리에 멈춘다.

문제 형태(LQ 추종 + 상자 제약 + 선형화한 반공간 제약)는 TinyMPC와 같다. 지금은 중앙 PC에서 OSQP로 풀고,
`mpc.py`의 `AgentQP.solve()`만 바꾸면 다른 솔버로 비교할 수 있다.

## 파일

| 파일 | 내용 |
| --- | --- |
| `config/formation.yaml` | **스타트·골**, 높이, 편대 모양·간격, 비행 공간, 안전 거리, 봉 이름·반경 |
| `config/robots.yaml` | 실기체 4대 (uri, 유형). 이름 = QTM rigid body 이름 |
| `config/motion_capture.yaml` | QTM PC IP (`hostname`) |
| `crazyflie_formation/mpc.py` | 기체 한 대의 QP |
| `crazyflie_formation/planner.py` | 리더, 자리 배정, 순차 DMPC, 검증 |
| `crazyflie_formation/tracking.py` | 모캡 위치 → 속도 추정, 봉 추적 |
| `crazyflie_formation/node.py` | ROS 노드 (이륙·정렬·이동·착륙 단계, 안전 감시) |
| `crazyflie_formation/offline_sim.py` | 기체·ROS 없이 알고리즘만 돌리는 시뮬레이션 |
| `docker/formation.sh` (저장소 최상위) | 실행 모음 |

## 실행

```bash
docker/formation.sh build          # 처음 한 번
docker/formation.sh check          # 알고리즘 시뮬레이션 요약 (기체 불필요)
docker/formation.sh test           # 단위 시험
docker/formation.sh sim            # 기체 없이: Crazyswarm2 시뮬레이션 + 가짜 봉 + RViz
```

실기체 (터미널 1에서 실행, 터미널 2에서 조작):

```bash
# 터미널 1
docker/formation.sh hover                              # 편대 자세만
docker/formation.sh mission                            # 스타트→골 + 봉 회피
docker/formation.sh mission start:=-1.2,0 goal:=1.2,0.3  # 이번 실행만 스타트·골 변경

# 터미널 2
docker/formation.sh status     # 기체 4대 위치와 봉이 보이는지 확인
docker/formation.sh start      # 이륙 → 편대 정렬 (mission이면 3초 뒤 골로 출발)
docker/formation.sh go         # 골로 이동 (hover 모드나 auto_go: false일 때)
docker/formation.sh back       # 스타트로 돌아오기
docker/formation.sh land       # 정지 → 착륙 → 모터 끔
docker/formation.sh emergency  # 모터 즉시 정지
```

기체는 바닥 아무 곳에나 놓아도 된다(서로 0.4 m 이상, `bounds` 안). 이륙하면 각자 가장 가까운 편대 자리를 받는다.
터미널 1에서 Ctrl+C를 누르면 먼저 착륙시킨 뒤 종료한다. 한 번 더 누르면 즉시 종료되어 날던 기체가 떨어진다.

## 현장 준비

1. **QTM**: 기체 rigid body 이름을 `cf1`~`cf4`, 봉을 `wand`로 만든다(마커 3개 이상). z축이 위, 원점은 바닥.
2. `config/motion_capture.yaml`의 `hostname` = QTM PC IP (또는 실행 인자 `mocap_host:=...`).
3. `config/robots.yaml`의 `uri`가 실제 기체 주소와 맞는지 확인. 안 쓰는 기체는 전원을 끈다.
4. `config/formation.yaml`
   - `bounds`: 실제 비행 공간(그물/벽 안쪽). 편대 전체가 스타트와 골에서 이 안에 들어가야 한다(아니면 실행 전에 거부).
   - `route.start`, `route.goal`: 편대 **중심**의 좌표.
   - `obstacles.radius`: 봉 rigid body 중심에서 기체까지 띄울 거리. 봉이 길면 키운다.
5. 설정을 바꿨으면 `docker/formation.sh check --config /workspace/cf_ws/src/crazyflie_formation/config/formation.yaml`로 먼저 돌려 본다.
   (`--symlink-install`로 빌드했으므로 YAML 수정은 다시 빌드하지 않아도 반영된다.)

권장 순서: `hover` 1대(나머지 `enabled: false`) → `hover` 4대 → `mission obstacle:=false` → `mission`.

## 안전 동작

| 상황 | 동작 |
| --- | --- |
| start 시 위치가 안 들어옴 / 흔들림 / 바닥이 아님 / 기체끼리 0.4 m 이내 / bounds 밖 | 이륙하지 않고 이유를 출력, 10초 뒤 start 취소 |
| 이륙 12초 안에 높이에 못 올라감 | 전체 착륙 |
| 기체 위치가 0.5초 끊김 | 전체 정지 후 착륙 |
| 명령과 실제 위치가 0.6 m 넘게 0.5초 이상 벌어짐 | 전체 정지 후 착륙 |
| 기체가 bounds를 0.3 m 넘게 벗어남 | 전체 정지 후 착륙 |
| 봉 위치가 0.5초 끊김 (가려짐, NaN) | 봉을 장애물에서 빼고 편대로 복귀 |
| QP 실패 / 계획 간 거리 부족 | 직전 계획 유지 (끝에서 정지), 경고 출력 |

이륙은 기체별 unicast 명령이라 같은 채널의 다른 기체는 뜨지 않는다. 착륙은 저수준 setpoint로 바닥까지 내린 뒤
disarm한다(고수준 land로 넘기면 `SUP: Crashed`가 났던 이력 때문).

## 한계

- **봉 속도**: 기체 한계(기본 0.7 m/s, 1.5 m/s²) 때문에 걷는 속도(약 0.5 m/s)까지는 설정 반경을 지키고,
  0.8 m/s 흔들기에서는 반경 안으로 7 cm쯤 들어오며, 2 m/s로 휘두르면 피하지 못한다(오프라인 시뮬레이션 기준).
  더 빠르게 피하게 하려면 `limits.speed`/`acceleration`을 올린다(공간이 넓을 때만).
- **추적되는 것은 봉의 마커 뭉치 한 점**이다. 봉의 나머지 부분과 든 사람은 보이지 않으므로 `radius`로 감싼다.
- 봉이 한 기체의 자리를 계속 막고 있으면 편대는 그 앞에서 멈춰 기다린다(돌아가는 길을 찾는 전역 계획은 없다).
- 오프라인 시뮬레이션과 노드 상태기계 시험(가짜 기체)까지만 검증했다. **Crazyswarm2 시뮬레이션(`sim`)과 실기체 비행은 아직 안 돌렸다.**
