#!/usr/bin/env bash
set -euo pipefail

package_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
repo_dir="$(cd "${package_dir}/../.." && pwd)"
output_dir="${1:-${repo_dir}/build/gz_plugins}"
build_dir="${repo_dir}/build/tether_angle_sensor"

set +u
source /opt/ros/humble/setup.bash
set -u
cmake -S "${package_dir}/gz_plugins" -B "${build_dir}" \
  -DCMAKE_BUILD_TYPE=Release >/dev/null
cmake --build "${build_dir}" --parallel >/dev/null
mkdir -p "${output_dir}"
cp "${build_dir}/lib/libTetherAngleSensor.so" "${output_dir}/"

echo "${output_dir}/libTetherAngleSensor.so"
