#!/usr/bin/env bash
set -euo pipefail

if [[ $# -lt 1 || $# -gt 2 ]]; then
  echo "Usage: $0 <case: baseline|n|s|e|w> [results_dir]" >&2
  exit 2
fi

case_name="${1,,}"
case "${case_name}" in
  baseline|n|s|e|w) ;;
  *) echo "Unsupported case: ${case_name}" >&2; exit 2 ;;
esac

repo_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
timestamp="$(date +%Y%m%d_%H%M%S)"
run_dir="${2:-${repo_dir}/results/tether_catenary_validation/${case_name}_${timestamp}}"

cd "${repo_dir}"
python3 tools/capture_tether_catenary_gazebo.py \
  --case "${case_name}" \
  --run-dir "${run_dir}"
python3 tools/analyze_tether_catenary_validation.py --run-dir "${run_dir}"

