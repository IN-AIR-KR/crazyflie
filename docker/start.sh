#!/usr/bin/env bash
# 지상 준비만 수행한다. 비행은 두 번째 터미널의 formation.sh로 시작한다.
set -euo pipefail
case "${1:-}" in
  real) backend=cpp ;;
  sim)  backend=sim ;;
  *) echo "사용법: $0 real|sim [ros2 launch 인자...]" >&2; exit 2 ;;
esac
shift
exec "$(dirname "$0")/formation.sh" mission "$@" "backend:=$backend"
