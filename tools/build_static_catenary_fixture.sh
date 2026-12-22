#!/usr/bin/env bash
set -euo pipefail

repo_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source_dir="${repo_dir}/scenarios/static_catenary"
build_dir="${repo_dir}/build/static_catenary_fixture"
output_dir="${repo_dir}/build/gz_plugins"

cmake -S "${source_dir}" -B "${build_dir}" -DCMAKE_BUILD_TYPE=Release >/dev/null
cmake --build "${build_dir}" --parallel >/dev/null
mkdir -p "${output_dir}"
cp "${build_dir}/lib/libStaticUpperConstraint.so" "${output_dir}/"

echo "${output_dir}/libStaticUpperConstraint.so"

