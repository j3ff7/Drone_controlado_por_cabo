#!/usr/bin/env bash
set -euo pipefail

repo_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
timestamp="$(date +%Y%m%d_%H%M%S)"
run_dir="${1:-${repo_dir}/results/static_tether_validation/mechanical_${timestamp}}"
world="${repo_dir}/scenarios/static_catenary/world_mechanical_required.sdf"
log_file="${run_dir}/gazebo.log"

if [[ -e "${run_dir}" ]]; then
  echo "Refusing to overwrite existing run directory: ${run_dir}" >&2
  exit 1
fi
mkdir -p "${run_dir}"
cd "${repo_dir}"

export GZ_SIM_RESOURCE_PATH="${repo_dir}/src/pacote_do_drone/models/models_sim:${GZ_SIM_RESOURCE_PATH:-}"
gz sim -s -r "${world}" >"${log_file}" 2>&1 &
gz_pid=$!
cleanup() {
  kill -INT "${gz_pid}" 2>/dev/null || true
  wait "${gz_pid}" 2>/dev/null || true
}
trap cleanup EXIT

topic="/world/static_catenary_mechanical_required/pose/info"
for _ in $(seq 1 30); do
  if gz topic -l 2>/dev/null | grep -q "^${topic}$"; then
    break
  fi
  if ! kill -0 "${gz_pid}" 2>/dev/null; then
    echo "Gazebo exited during startup. See ${log_file}" >&2
    exit 1
  fi
  sleep 1
done

sleep 2
set +e
python3 tools/check_static_tether_fixture.py \
  --run-dir "${run_dir}" \
  --gazebo-log "${log_file}"
status=$?
set -e

if (( status != 0 )); then
  echo "Mechanical fixture verification failed; geometry collection was not started." >&2
  echo "Evidence: ${run_dir}" >&2
fi
exit "${status}"
