#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PROJECT_DIR="${ROOT_DIR}/firmware/stm32/MotionBrainSensor"
WORKSPACE_DIR="${STM32_WORKSPACE_DIR:-/tmp/motionbrain-stm32-workspace}"
CUBEIDE="${STM32_CUBEIDE:-/Applications/STM32CubeIDE.app/Contents/MacOS/STM32CubeIDE}"
PROJECT_NAME="${STM32_PROJECT_NAME:-MotionBrainSensor}"
CONFIG="${STM32_BUILD_CONFIG:-Debug}"
ELF="${PROJECT_DIR}/${CONFIG}/${PROJECT_NAME}.elf"

if [[ ! -x "${CUBEIDE}" ]]; then
  echo "STM32CubeIDE executable not found: ${CUBEIDE}" >&2
  exit 1
fi

set --
if [[ "$(uname -s)" == Darwin && "$(uname -m)" == arm64 ]]; then
  # Some Apple Silicon CubeIDE packages still bundle an x86-only make.
  # Prepend the native make directory to CDT's build environment only.
  set -- -Ep PATH=/usr/bin
fi

# Headless CDT can return 0 even when make could not start.
python3 "${ROOT_DIR}/tools/stm32_checked_build.py" "$ELF" "${CUBEIDE}" \
  -nosplash \
  -data "${WORKSPACE_DIR}" \
  -application org.eclipse.cdt.managedbuilder.core.headlessbuild \
  -import "${PROJECT_DIR}" \
  -cleanBuild "${PROJECT_NAME}/${CONFIG}" \
  -no-indexer \
  "$@" \
  -printErrorMarkers

echo "Built: $ELF"
