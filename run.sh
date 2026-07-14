#!/usr/bin/env bash
# 文件：run.sh
# 功能：统一管理 NexusCalib 的构建、运行、测试、可选本地样例验收与调试日志。

set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BUILD_DIR="${BUILD_DIR:-${ROOT_DIR}/build}"
DEFAULT_CONFIG="${NEXUS_CONFIG:-examples/config/vehicle_alpha.yaml}"

: "${NEXUS_LOG_LEVEL:=info}"
: "${NEXUS_LOG_COLOR:=1}"
: "${NEXUS_LOG_TIMESTAMP:=1}"
export NEXUS_LOG_LEVEL NEXUS_LOG_COLOR NEXUS_LOG_TIMESTAMP

usage() {
    cat <<'EOF'
用法:
  ./run.sh [check] [config]
  ./run.sh build
  ./run.sh run [config]
  ./run.sh debug [config]

命令:
  check   构建并执行单元测试；本地数据齐全时继续验证两套匿名样例（默认）
  build   仅配置和编译
  run     运行已编译的 nexus_calib
  debug   使用 debug 日志运行，并保存到 /tmp/nexus_calib_debug_*.log

环境变量:
  NEXUS_CONFIG          默认配置文件
  NEXUS_LOG_LEVEL       debug / info / warn / error
  NEXUS_LOG_COLOR       1 / 0
  NEXUS_LOG_TIMESTAMP   1 / 0
  BUILD_DIR             构建目录
EOF
}

build_project() {
    cmake -S "${ROOT_DIR}" -B "${BUILD_DIR}" -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
    cmake --build "${BUILD_DIR}" --parallel
}

# 判断两套匿名样例所需的本地图像和点云目录是否均已准备。
has_example_data() {
    [[ -d "${ROOT_DIR}/examples/data/VEHICLE_ALPHA/SESSION_001/images" ]] &&
        [[ -d "${ROOT_DIR}/examples/data/VEHICLE_ALPHA/SESSION_001/pcd" ]] &&
        [[ -d "${ROOT_DIR}/examples/data/VEHICLE_BETA/SESSION_001/images" ]] &&
        [[ -d "${ROOT_DIR}/examples/data/VEHICLE_BETA/SESSION_001/pcd" ]]
}

require_binary() {
    if [[ ! -x "${BUILD_DIR}/nexus_calib" ]]; then
        echo "错误: 未找到 ${BUILD_DIR}/nexus_calib，请先执行 ./run.sh build。" >&2
        exit 1
    fi
}

run_nexus_calib() {
    local config_path="${1:-${DEFAULT_CONFIG}}"
    require_binary
    echo "[*] 运行 nexus_calib，配置: ${config_path}"
    "${BUILD_DIR}/nexus_calib" --config "${config_path}"
}

run_check() {
    build_project
    ctest --test-dir "${BUILD_DIR}" --output-on-failure -L unit

    if ! has_example_data; then
        echo "[*] 未检测到完整本地样例数据，已跳过样例运行与 RMSE 基线验证。"
        echo "[*] 数据目录约定见 examples/data/README.md。"
        return 0
    fi

    NEXUS_LOG_COLOR=0 NEXUS_LOG_TIMESTAMP=0 run_nexus_calib "examples/config/vehicle_alpha.yaml"
    python3 "${ROOT_DIR}/tools/verify_baseline.py" \
        --baseline "${ROOT_DIR}/examples/baselines.yaml" \
        --vehicle VEHICLE_ALPHA \
        --output "${ROOT_DIR}/output/VEHICLE_ALPHA/SESSION_001/extrinsics"

    NEXUS_LOG_COLOR=0 NEXUS_LOG_TIMESTAMP=0 run_nexus_calib "examples/config/vehicle_beta.yaml"
    python3 "${ROOT_DIR}/tools/verify_baseline.py" \
        --baseline "${ROOT_DIR}/examples/baselines.yaml" \
        --vehicle VEHICLE_BETA \
        --output "${ROOT_DIR}/output/VEHICLE_BETA/SESSION_001/extrinsics"
}

run_debug() {
    local config_path="${1:-${DEFAULT_CONFIG}}"
    local log_file="/tmp/nexus_calib_debug_$(date +%Y%m%d_%H%M%S).log"
    export NEXUS_LOG_LEVEL=debug
    export NEXUS_LOG_COLOR=0
    export NEXUS_LOG_TIMESTAMP=1
    require_binary
    "${BUILD_DIR}/nexus_calib" --config "${config_path}" 2>&1 | tee "${log_file}"
    echo "[*] 调试日志: ${log_file}"
}

command_name="${1:-check}"
case "${command_name}" in
    check)
        run_check
        ;;
    build)
        build_project
        ;;
    run)
        run_nexus_calib "${2:-${DEFAULT_CONFIG}}"
        ;;
    debug)
        run_debug "${2:-${DEFAULT_CONFIG}}"
        ;;
    -h|--help|help)
        usage
        ;;
    *)
        if [[ -f "${command_name}" ]]; then
            build_project
            run_nexus_calib "${command_name}"
        else
            echo "错误: 未知命令或配置文件不存在: ${command_name}" >&2
            usage
            exit 2
        fi
        ;;
esac
