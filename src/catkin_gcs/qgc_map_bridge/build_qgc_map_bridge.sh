#!/usr/bin/env bash
set -euo pipefail

bridge_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
qgc_source="${QGC_SOURCE_DIR:-/home/lu/qgroundcontrol}"
overlay_dir="${bridge_dir}/.qgc_source_overlay"
build_dir="${bridge_dir}/build"
build_jobs="${QGC_BUILD_JOBS:-2}"

if [[ ! -f "${qgc_source}/CMakeLists.txt" || ! -f "${qgc_source}/src/FlightMap/FlightMap.qml" ]]; then
    echo "QGroundControl source tree not found: ${qgc_source}" >&2
    exit 2
fi

mkdir -p "${overlay_dir}" "${build_dir}"

# The overlay leaves the user's QGC checkout untouched while allowing one
# helper target and one compatibility include path to be added to its build.
for entry in "${qgc_source}"/*; do
    name="$(basename "${entry}")"
    case "${name}" in
        CMakeLists.txt|build|build-*) continue ;;
    esac
    ln -sfn "${entry}" "${overlay_dir}/${name}"
done
ln -sfn "${bridge_dir}" "${overlay_dir}/qgc_map_bridge"
cp "${qgc_source}/CMakeLists.txt" "${overlay_dir}/CMakeLists.txt"
printf '\n# External embedded map helper; QGC source files remain read-only.\n' >> "${overlay_dir}/CMakeLists.txt"
printf 'cmake_policy(SET CMP0079 NEW)\n' >> "${overlay_dir}/CMakeLists.txt"
printf 'target_include_directories(Actuators PUBLIC\n' >> "${overlay_dir}/CMakeLists.txt"
while IFS= read -r source_dir; do
    relative_dir="${source_dir#"${qgc_source}"/}"
    case "${relative_dir}" in
        src/QtLocationPlugin/qtlocation*) continue ;;
    esac
    printf '    "${CMAKE_SOURCE_DIR}/%s"\n' "${relative_dir}" >> "${overlay_dir}/CMakeLists.txt"
done < <(find "${qgc_source}/src" -type d -print)
printf ')\n' >> "${overlay_dir}/CMakeLists.txt"
printf 'target_link_libraries(Actuators PUBLIC Qt5::Bluetooth Qt5::Charts Qt5::Concurrent Qt5::Location Qt5::Multimedia Qt5::Network Qt5::Positioning Qt5::QuickControls2 Qt5::QuickWidgets Qt5::OpenGL Qt5::Sql Qt5::Svg Qt5::TextToSpeech Qt5::Widgets Qt5::Xml Qt5::SerialPort)\n' >> "${overlay_dir}/CMakeLists.txt"
printf 'target_compile_definitions(qgc PRIVATE APP_VERSION_STR=\\"v4.2.4\\")\n' >> "${overlay_dir}/CMakeLists.txt"
printf 'add_subdirectory(qgc_map_bridge)\n' >> "${overlay_dir}/CMakeLists.txt"

cmake -S "${overlay_dir}" -B "${build_dir}" \
    -DCMAKE_BUILD_TYPE=Release \
    -DCCACHE=OFF \
    -DBUILD_TESTING=OFF
cmake --build "${build_dir}" --target qgc_map_helper -- -j"${build_jobs}"

echo "Built: ${build_dir}/qgc_map_helper"
