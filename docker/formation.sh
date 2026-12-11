#!/usr/bin/env bash
# crazyflie_formation 실행 모음 (편대 비행 + 모캡 봉 회피). 호스트 어디서나 실행한다.
#
# 사용법: docker/formation.sh [명령] [ros2 launch 인자...]
#
#   인자 없이 실행하면 준비된 편대에 임무를 한 번 요청한다.
#   준비
#     build                 crazyflie_formation 빌드 (처음 한 번, 새 파일을 추가했을 때)
#     check                 기체·ROS 없이 알고리즘만 시뮬레이션 (시나리오별 최소 거리 요약)
#     test                  단위 시험 (계획기 + 노드 상태기계, 무선 사용 안 함)
#
#   실행 (launch 후 바로 뜨지 않는다. 다른 터미널에서 start를 보내야 이륙한다)
#     hover                 4대 이륙 → 이륙 완료 지점에서 각자 호버링
#     mission               4대 이륙 → 편대 정렬 → start에서 goal로 이동, 봉(wand)을 피했다가 편대로 복귀
#     sim [hover|mission]   기체 없이 Crazyswarm2 시뮬레이션 + 가짜 봉 + RViz
#
#     공통 인자 (formation.yaml을 고치지 않고 이번 실행에만 적용):
#       start:=-0.65,0  goal:=0.65,0.1     스타트·골 지점 x,y
#       obstacle:=false                  봉 회피 끄기
#       mocap_host:=192.168.0.10         QTM PC IP
#       backend:=cflib                   서버 백엔드 (기본 cpp)
#       rviz:=true
#
#   조작 (실행 중 다른 터미널에서)
#     start                 이륙
#     go / back             goal로 / start로 편대 이동 (정렬된 mission 모드)
#     land                  제자리 정지 → 착륙 → 모터 끔. 다시 start로 이륙할 수 있다
#     emergency             전체 모터 즉시 정지 (떨어진다. 이후 기체 전원을 껐다 켜야 한다)
#     status                단계, 기체 위치, 봉 위치 1회 출력
#
#   실행 터미널에서 Ctrl+C: 먼저 착륙시키고 끝난 뒤 종료한다. 한 번 더 누르면 즉시 종료(날던 기체는 떨어진다).
set -euo pipefail
cf_script="$(realpath "${BASH_SOURCE[0]}")"
cd "$(dirname "$cf_script")"

cf_command="${1:-run-mission}"
if [[ $# -gt 0 ]]; then shift; fi

# GPU가 있으면 GPU compose 구성을 함께 쓴다. 기존 컨테이너는 재사용한다. MAPF_GPU=1/0으로 강제할 수 있다.
cf_gpu="${MAPF_GPU:-}"
if [[ -z "$cf_gpu" ]]; then
  cf_gpu=0
  if command -v nvidia-smi >/dev/null 2>&1 && nvidia-smi -L >/dev/null 2>&1 \
     && docker info 2>/dev/null | grep -qi 'runtimes:.*nvidia'; then
    cf_gpu=1
  fi
fi
cf_compose=(docker compose -f compose.yml)
if [[ "$cf_gpu" == 1 ]]; then
  cf_compose+=(-f compose.gpu.yml)
fi

cf_ros_env='source /opt/ros/jazzy/setup.bash && source /workspace/cf_ws/install/setup.bash'
cf_source=/workspace/cf_ws/src/crazyflie_formation

cf_up() {
  "${cf_compose[@]}" up -d --no-recreate basic >/dev/null 2>&1 || "${cf_compose[@]}" up -d --no-recreate basic
  if [[ -n "${DISPLAY:-}" ]] && command -v xhost >/dev/null 2>&1; then
    xhost +local:docker >/dev/null 2>&1 || true
  fi
}

cf_exec() {
  local tty=(-T)
  if [[ -t 0 && -t 1 ]]; then tty=(); fi
  local domain
  domain=$("${cf_compose[@]}" config --format json | python3 -c 'import json, sys; print(json.load(sys.stdin)["services"]["basic"]["environment"]["ROS_DOMAIN_ID"])') || return
  "${cf_compose[@]}" exec "${tty[@]}" --env "ROS_DOMAIN_ID=$domain" ${DISPLAY:+--env "DISPLAY=$DISPLAY"} basic bash -c "$@"
}

cf_ctl() {
  cf_exec "$cf_ros_env && python3 -m crazyflie_formation.ctl $*"
}

cf_launch() {
  cf_up
  cf_exec '
    '"$cf_ros_env"'
    if ! ros2 pkg prefix crazyflie_formation >/dev/null 2>&1; then
      echo "crazyflie_formation이 빌드되지 않았습니다. 먼저: docker/formation.sh build" >&2
      exit 1
    fi
    # launch는 별도 세션에서 돌려 Ctrl+C가 서버에 바로 가지 않게 한다(서버가 죽으면 기체가 떨어진다).
    setsid ros2 launch crazyflie_formation formation.launch.py "$@" &
    launch_pid=$!
    interrupted=0
    stop_launch() {
      kill -INT -- "-$launch_pid" 2>/dev/null || true
      for i in {1..50}; do kill -0 -- "-$launch_pid" 2>/dev/null || break; sleep 0.1; done
      kill -KILL -- "-$launch_pid" 2>/dev/null || true
    }
    on_interrupt() {
      if [[ $interrupted == 0 ]]; then
        interrupted=1
        echo "[formation] Ctrl+C: 착륙시킨 뒤 종료합니다. (한 번 더 누르면 즉시 종료 = 날던 기체는 떨어집니다)"
        ( python3 -m crazyflie_formation.ctl land >/dev/null 2>&1
          python3 -m crazyflie_formation.ctl wait-idle 30 >/dev/null 2>&1 || echo "[formation] 착륙 확인 시간 초과"
          stop_launch ) &
      else
        echo "[formation] 즉시 종료"
        stop_launch
      fi
    }
    trap on_interrupt INT
    trap stop_launch TERM EXIT
    while true; do
      wait "$launch_pid"
      launch_status=$?
      kill -0 "$launch_pid" 2>/dev/null || break
    done
    trap - EXIT
    exit "$launch_status"
  ' _ "$@"
}

case "$cf_command" in
  run-mission)
    cf_exec "$cf_ros_env && exec ros2 launch crazyflie_formation mission.launch.py"
    ;;
  build)
    cf_up
    cf_exec 'source /opt/ros/jazzy/setup.bash && cd /workspace/cf_ws && colcon build --symlink-install --packages-select crazyflie_formation'
    ;;
  check)
    cf_up
    cf_exec "cd $cf_source && python3 -m crazyflie_formation.offline_sim $*"
    ;;
  test)
    cf_up
    cf_exec "$cf_ros_env && cd $cf_source && python3 -m pytest test -q -p no:cacheprovider $*"
    ;;
  hover)
    cf_launch mode:=hover "$@"
    ;;
  mission)
    cf_launch mode:=mission "$@"
    ;;
  sim)
    cf_mode="mission"
    if [[ "${1:-}" == hover || "${1:-}" == mission ]]; then cf_mode="$1"; shift; fi
    cf_launch mode:="$cf_mode" backend:=sim fake_wand:=true rviz:=true "$@"
    ;;
  start|go|back|land|emergency|status)
    cf_ctl "$cf_command"
    ;;
  help|-h|--help)
    sed -n '2,30p' "$cf_script" | sed 's/^# \{0,1\}//'
    ;;
  *)
    printf '알 수 없는 명령: %s (docker/formation.sh help)\n' "$cf_command" >&2
    exit 2
    ;;
esac
