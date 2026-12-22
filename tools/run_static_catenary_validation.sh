#!/usr/bin/env bash
set -euo pipefail

repo_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
timestamp="$(date +%Y%m%d_%H%M%S)"
run_dir="${1:-${repo_dir}/results/static_catenary/reference_${timestamp}}"
world="${repo_dir}/scenarios/static_catenary/world.sdf"
log_file="${run_dir}/gazebo.log"

mkdir -p "${run_dir}"
cd "${repo_dir}"
bash tools/build_static_catenary_fixture.sh >/dev/null

export GZ_SIM_RESOURCE_PATH="${repo_dir}/src/pacote_do_drone/models/models_sim:${GZ_SIM_RESOURCE_PATH:-}"
export GZ_SIM_SYSTEM_PLUGIN_PATH="${repo_dir}/build/gz_plugins:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"

gz sim -s -r "${world}" >"${log_file}" 2>&1 &
gz_pid=$!
cleanup() {
  kill -INT "${gz_pid}" 2>/dev/null || true
  wait "${gz_pid}" 2>/dev/null || true
}
trap cleanup EXIT

for _ in $(seq 1 60); do
  if gz topic -l 2>/dev/null | grep -q '^/static_catenary/upper_constraint$'; then
    break
  fi
  if ! kill -0 "${gz_pid}" 2>/dev/null; then
    echo "Gazebo exited during startup. See ${log_file}" >&2
    exit 1
  fi
  sleep 1
done

# The target ramp lasts 30 simulated seconds. The recorder then samples a
# temporal window instead of assuming equilibrium from a single snapshot.
sleep 40
python3 tools/record_static_tether_geometry.py --run-dir "${run_dir}"
python3 tools/analyze_static_catenary.py --run-dir "${run_dir}"

