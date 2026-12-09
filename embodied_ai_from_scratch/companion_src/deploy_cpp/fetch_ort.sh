#!/usr/bin/env bash
# ==============================================================================
# 《从零构建具身智能》ONNX Runtime C++ SDK (v1.20.1) 自动拉取与部署脚本
# 文件路径: companion_src/deploy_cpp/fetch_ort.sh
#
# 用法:
#   ./fetch_ort.sh aarch64   # 拉取 RK3568 ARM64 版 (供板端运行或 Y7000 交叉编译链接)
#   ./fetch_ort.sh x64       # 拉取 Ubuntu x86_64 宿主机版
# ==============================================================================

set -euo pipefail

ORT_VERSION="1.20.1"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
THIRD_PARTY_DIR="${SCRIPT_DIR}/third_party"

HOST_MACHINE="$(uname -m)"
DEFAULT_ARCH="x64"
if [[ "${HOST_MACHINE}" == "aarch64" || "${HOST_MACHINE}" == "arm64" ]]; then
    DEFAULT_ARCH="aarch64"
fi

TARGET_ARCH="${1:-${DEFAULT_ARCH}}"

case "${TARGET_ARCH}" in
    aarch64|arm64)
        ORT_PKG_NAME="onnxruntime-linux-aarch64-${ORT_VERSION}"
        ;;
    x64|x86_64)
        ORT_PKG_NAME="onnxruntime-linux-x64-${ORT_VERSION}"
        ;;
    *)
        echo "[ERROR] 不支持的目标架构 '${TARGET_ARCH}'，请指定 'aarch64' 或 'x64'"
        exit 1
        ;;
esac

ARCHIVE_FILE="${ORT_PKG_NAME}.tgz"
DOWNLOAD_URL="https://github.com/microsoft/onnxruntime/releases/download/v${ORT_VERSION}/${ARCHIVE_FILE}"
DEST_LINK="${THIRD_PARTY_DIR}/onnxruntime"

mkdir -p "${THIRD_PARTY_DIR}"
cd "${THIRD_PARTY_DIR}"

echo "========================================================================"
echo "  准备获取 ONNX Runtime C++ SDK: ${ORT_PKG_NAME}"
echo "  下载地址: ${DOWNLOAD_URL}"
echo "========================================================================"

if [[ ! -f "${ARCHIVE_FILE}" ]]; then
    if command -v curl >/dev/null 2>&1; then
        curl -fL --retry 3 -o "${ARCHIVE_FILE}" "${DOWNLOAD_URL}"
    elif command -v wget >/dev/null 2>&1; then
        wget -O "${ARCHIVE_FILE}" "${DOWNLOAD_URL}"
    else
        echo "[ERROR] 未找到 curl 或 wget，请先执行 sudo apt install curl"
        exit 1
    fi
else
    echo "[INFO] 检测到本地已缓存归档包: ${ARCHIVE_FILE}"
fi

rm -rf "${ORT_PKG_NAME}" "${DEST_LINK}"
tar -xzf "${ARCHIVE_FILE}"
ln -s "${ORT_PKG_NAME}" "${DEST_LINK}"

if [[ ! -f "${DEST_LINK}/include/onnxruntime_cxx_api.h" ]]; then
    echo "[ERROR] 解压校验失败：未找到 onnxruntime_cxx_api.h！"
    exit 1
fi

echo "[SUCCESS] ONNX Runtime C++ SDK 已就绪: ${DEST_LINK}"
echo "开启 ORT 构建命令:"
echo "  cmake -B build -DEMBEDDED_USE_ONNXRUNTIME=ON && cmake --build build -j"
