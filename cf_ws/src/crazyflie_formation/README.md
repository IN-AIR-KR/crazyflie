# crazyflie_formation

모션 캡처(Qualisys) 측위로 Crazyflie 여러 대를 편대 비행시키는 ROS 2 패키지다.

- **hover**: 네 기체 이륙 → 각자 상승을 마친 실측 XY에서 호버링
- **mission**: 편대 정렬 → 스타트에서 골까지 편대 이동. 모캡으로 추적한 봉이 다가오면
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

`cf_basic`의 기본 ROS 도메인은 `42`이며 자동 검색 범위는 `LOCALHOST`다. 컨테이너에서 launch, RViz, 제어 터미널은 같은 설정을 상속한다. Linux에서는 같은 네트워크 네임스페이스와 도메인에 편대 launch를 두 번 실행하면 두 번째 실행이 노드를 띄우기 전에 종료된다.

다른 PC에서 ROS 토픽을 구독하려면 `docker/.env`에 `CF_ROS_DISCOVERY_RANGE=SUBNET`을 설정하고 두 PC의 도메인을 맞춘다. 도메인을 바꾸는 옵션은 `CF_ROS_DOMAIN_ID`다. Compose 환경 변경은 컨테이너를 새로 생성할 때 적용된다.

### 실물 4대 성공 기준 (2026-12-11)

이후 실물 편대 변경을 검증할 때는 `1204` 작업 트리의 14:56 KST 비행을 기준으로 삼는다. 재현 명령은 첫 터미널에서 `./docker/start.sh real obstacle:=false start:=-1.0,0 goal:=0.7,0`, 네 대의 지상 위치 확인 후 두 번째 터미널에서 `./docker/formation.sh`다. 이 비행의 검증 범위는 장애물 회피를 끈 임무다.

- `cf_basic`, ROS 도메인 42, `cpp` 백엔드, `mission` 모드. Qualisys(`192.168.0.111`)의 `/poses`에서 `cf1`, `cf2`, `cf3`, `cf5`를 추적했다.
- `4bf2a1b`의 이륙 설정으로 0.5m까지 상승하고 각 기체의 실측 XY에서 호버링했다. 안정 확인 후 중심 `(-1.0, 0.0)`에서 이웃 간격 0.8m의 마름모를 형성하고 `(0.7, 0.0)`까지 이동했다. 설정된 X·Y 경계는 각각 ±3m다.
- 편대 로그에 14:56:26 이륙, 14:56:34 정렬 완료, 14:56:43 목표 도착, 14:56:48 자동 착륙을 위한 감속, 14:56:52 전 기체 착륙 확인 및 `IDLE` 복귀가 기록됐다.
- 이륙 직전 관측 전압은 cf1 4.101V, cf2 4.148V, cf3 4.159V, cf5 3.980V였다. 네 대 모두 `BATTERY`, `locked=False`, `armed=True`, `can_arm=False`를 보고했다. 이 수치는 해당 비행의 관측값이다.

원본 편대 로그는 당시 컨테이너의 `/home/dev/.ros/log/python3_11738_1796968530092.log`다.

### 두 터미널에서 실행

저장소 루트의 첫 터미널에서 환경을 선택한다. 실물은 `./docker/start.sh real`, 시뮬레이션은 다음 명령을 사용한다.

```bash
./docker/start.sh sim obstacle:=false
```

준비 launch가 실행되면 RViz에서 cf1, cf2, cf3, cf5의 지상 위치를 확인한다. 준비만으로 시동이나 이륙 명령은 나가지 않는다. 이 터미널을 열어 두고 두 번째 터미널에서 실행한다.

```bash
./docker/formation.sh
```

임무 launch는 준비된 노드의 시작 서비스 응답을 출력하고 종료한다. 첫 번째 노드가 이륙부터 착륙까지 수행한다. 두 명령 모두 Compose의 ROS 도메인을 사용한다. 컨테이너 안에서 직접 실행하는 경우 각각 `formation.launch.py`와 `mission.launch.py`에 해당한다.

실물에서는 시동 명령 직전에 편대 노드가 각 기체의 마지막 `/cfN/status`를 ROS 로그에 한 줄씩 남긴다. 준비 터미널이나 컨테이너의 `~/.ros/log`에서 `이륙 전 상태`를 검색하면 전압(V), 전원 상태, supervisor 비트값, 잠금·시동 가능·시동 여부, 샘플 경과 시간을 확인할 수 있다. 2초를 넘긴 샘플에는 경고가 붙고, 한 번도 받지 못한 기체는 `미수신`으로 표시된다. 이 기록은 이륙 판단에 사용하지 않는다.

실물은 Qualisys `/poses`에서 네 기체의 좌표를 받아 각자 제자리에서 호버링한 뒤 `(-1.5, 0.0)`을 중심으로 마름모를 형성한다. 실물의 X·Y 경계는 각각 ±3m다. 시뮬레이션은 기본 배치에서 이륙해 `(-0.7, 0.0)`을 중심으로 정렬하며 X·Y 경계는 각각 ±1.3m다. 실물 기본 목표는 `(1.5, 0.0)`, 시뮬 기본 목표는 `(0.7, 0.0)`이다.

실물에서 `./docker/start.sh real obstacle:=true`로 준비하면 준비 터미널과 ROS 로그에 매초 `장애물 거리 [obstacle]`가 표시된다. 편대 노드는 `/poses`에서 `name == "obstacle"`인 항목의 `pose.position` (x, y, z)을 회피 계획에 사용한다. 각 값은 최신 유효 위치로 계산한 기체 중심과 장애물 중심 사이의 3차원 직선거리(m)다. 장애물 또는 기체의 위치가 타임아웃되면 해당 거리에 미수신을 표시한다.

1. 네 대가 0.5m로 이륙한다. 검증된 1211 호버링과 같이 상승 완료 시의 개별 실측 XY와 yaw를 한 번 포착해 유지한다.
2. 네 대 모두 호버링 기준 0.12m 이내에서 연속 1초 안정되면 기존 계획을 이어 마름모를 형성한다. 이웃 간격은 0.8m다.
3. 출발점에서 정렬을 1초 확인하고 3초 대기 후 목표로 이동한다. 목표에 도착해 정렬을 유지하면 5초 뒤 자동 착륙한다.
4. 위치 수신이 끊기면 기존 정지·착륙 절차를 따른다. 타임아웃으로 disarm을 보낸 경우에도 전 기체의 지상 위치를 확인할 때까지 상태는 `LANDING_UNCONFIRMED`다.

`./docker/formation.sh status`, `land`, `emergency`로 상태 조회, 수동 착륙, 비상 정지가 가능하다. 준비 터미널의 첫 Ctrl+C는 착륙 후 종료를 요청하고 두 번째 Ctrl+C는 즉시 종료한다. 단독 호버링 확인은 `./docker/start.sh real mode:=hover`로 준비하고 `./docker/formation.sh start`로 이륙한다. 이 모드는 자동 편대 형성과 목표 이동을 수행하지 않는다.

패키지 최초 설치나 새 launch 파일 추가 후에는 `./docker/formation.sh build`를 사용한다. 테스트는 `./docker/formation.sh test`로 실행한다.

장애물과 RViz를 끈 Crazyswarm2 시뮬레이션에서 네 대의 자동 착륙과 지상 위치를 확인했다. [호버링 전환 기록](validation/sim_hover_to_formation.csv)은 각 기체의 실제 `cmd_full_state` 메시지에서 마름모 형성 직전 2개와 직후 10개를 추출한 값이다. 시간은 시뮬레이션 초, 위치·속도·가속도는 각각 m, m/s, m/s² 단위다.

## 현장 준비

1. **QTM**: 기체 rigid body 이름을 활성 실기체와 같은 `cf1`, `cf2`, `cf3`, `cf5`로, 봉의 rigid body 이름을 `obstacle`로 설정한다. 이름을 바꾸면 `hardware.obstacles.names`에도 같은 철자를 쓴다. z축이 위, 원점은 바닥.
2. `config/motion_capture.yaml`의 `hostname` = QTM PC IP (또는 실행 인자 `mocap_host:=...`).
3. `config/robots.yaml`의 `uri`가 실제 기체 주소와 맞는지 확인. 안 쓰는 기체는 전원을 끈다.
4. `config/formation.yaml`
   - `bounds`: 실제 비행 공간(그물/벽 안쪽). 편대 전체가 스타트와 골에서 이 안에 들어가야 한다(아니면 실행 전에 거부).
   - `route.start`, `route.goal`: 편대 **중심**의 좌표.
   - `obstacles.radius`: 봉 rigid body 중심에서 기체까지 띄울 거리. 봉이 길면 키운다.
5. 설정을 바꿨으면 `docker/formation.sh check --config /workspace/cf_ws/src/crazyflie_formation/config/formation.yaml`로 먼저 돌려 본다.
   (`--symlink-install`로 빌드했으므로 YAML 수정은 다시 빌드하지 않아도 반영된다.)

실물 검증 순서는 네 대의 지상 위치 확인 → 통합 코드로 네 대 제자리 호버링 확인 → 마름모 형성·목표 이동·착륙 확인이다.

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
- 실물 장애물 회피 비행은 위의 장애물 없는 4대 성공 기록과 별도로 검증해야 한다.
