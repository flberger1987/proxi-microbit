#!/usr/bin/env bash
# Bootstrap inside this checkout. No sudo, system pip or device access.
set -euo pipefail
cd "$(dirname "$0")"
case "$(uname -s)-$(uname -m)" in
  Darwin-arm64) host=aarch64-apple-darwin; sha=743f85035a1996ecb350659e01cd9faea9709829be09b1b4b03c73eaf3c9cd73 ;;
  Darwin-x86_64) host=x86_64-apple-darwin; sha=b0f52b0e3945b4107d89024ea38e625683011fbfc05a0d98f9fa2d6dcee28c66 ;;
  Linux-x86_64) host=x86_64-unknown-linux-gnu; sha=f68d291c75783122dad58ab77def0e13f3233f358731db5d6d7e8715603b928f ;;
  *) echo "Use setup.ps1 on 64-bit Windows or setup.sh on macOS/Linux x64." >&2; exit 1 ;;
esac
mkdir -p .tooling
uvbin="$(command -v uv || true)"
if [[ -z "$uvbin" ]]; then
    uvbin="$PWD/.tooling/uv"
    if [[ ! -x "$uvbin" ]]; then
        tmp="$(mktemp -d)"
        trap 'rm -rf "$tmp"' EXIT
        curl -fsSL --retry 3 "https://github.com/astral-sh/uv/releases/download/0.13.5/uv-$host.tar.gz" -o "$tmp/uv.tar.gz"
        echo "$sha  $tmp/uv.tar.gz" | shasum -a 256 -c -
        tar -xzf "$tmp/uv.tar.gz" -C "$tmp" "uv-$host/uv"
        install -m 755 "$tmp/uv-$host/uv" "$uvbin"
    fi
fi
if [[ "$#" == 1 && "$1" == "--firmware" ]]; then
    exec scripts/setup_firmware.sh "$uvbin"
fi
[[ "$#" == 0 ]] || { echo "Usage: ./setup.sh [--firmware]"; exit 1; }
if [[ ! -x .venv/bin/python ]]; then
    "$uvbin" venv --python 3.12 .venv
fi
py="$PWD/.venv/bin/python"
"$py" -c 'import sys; assert sys.version_info[:2]==(3,12), "Use a Python 3.12 project environment"'
"$uvbin" pip install --python "$py" -r packaging/requirements.txt -r tests/requirements.txt
if ! command -v cc >/dev/null || { [[ "$host" == *darwin ]] && ! xcode-select -p >/dev/null 2>&1; }; then
    "$uvbin" pip install --python "$py" ziglang==0.14.1
    export PROXI_USE_ZIG=1
fi
"$py" tools/native.py
if [[ -n "${PROXI_USE_ZIG:-}" ]]; then
    touch build/desktop/native/.use-prebuilt
elif [[ -e build/desktop/native/.use-prebuilt ]]; then
    rm build/desktop/native/.use-prebuilt
fi
echo "Ready. Run ./start_dashboard.sh --welcome"
