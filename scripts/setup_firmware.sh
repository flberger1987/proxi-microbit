#!/usr/bin/env bash
# Install the pinned NCS workspace separately from the desktop and the user's SDK.
set -euo pipefail
cd "$(dirname "$0")/.."
uvbin="$1"
home="$PWD/.tooling/ncs"
workspace="$home/v3.4.2"
sdk="$home/zephyr-sdk-1.0.1"
command -v git >/dev/null
mkdir -p "$home"
[[ -x "$home/venv/bin/python" ]] || "$uvbin" venv --python 3.12 "$home/venv"
source "$home/venv/bin/activate"
"$uvbin" pip install --python "$VIRTUAL_ENV/bin/python" west ninja 'cmake>=3.24,<5' intelhex
if [[ ! -f "$workspace/.west/config" ]]; then
    west init -m https://github.com/nrfconnect/sdk-nrf --mr v3.4.2 "$workspace"
fi
cd "$workspace"
[[ "$(git -C nrf rev-parse HEAD)" == "$(git -C nrf rev-parse 'v3.4.2^{commit}')" ]] || { echo "Unexpected NCS revision"; exit 1; }
west update --narrow -o=--depth=1
"$uvbin" pip install --python "$VIRTUAL_ENV/bin/python" -r zephyr/scripts/requirements-base.txt -r nrf/scripts/requirements.txt intelhex
export ZEPHYR_BASE="$workspace/zephyr"
if [[ ! -x "$sdk/gnu/arm-zephyr-eabi/bin/arm-zephyr-eabi-gcc" ]]; then
    west sdk install --version 1.0.1 --install-dir "$sdk" --gnu-toolchains arm-zephyr-eabi
fi
echo "Ready. Build both images with ./imu_orientation/firmware/build_ncs.sh"
