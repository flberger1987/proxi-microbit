#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Compile and verify both slots and the bootloader, without flashing hardware.
set -euo pipefail
app="$(cd "$(dirname "$0")" && pwd)"
export ZEPHYR_BASE="${ZEPHYR_BASE:-$HOME/ncs/v3.4.2/zephyr}"
export ZEPHYR_SDK_INSTALL_DIR="${ZEPHYR_SDK_INSTALL_DIR:-$HOME/ncs/toolchains/zephyr-sdk-1.0.1}"
ncs_venv="${NCS_VENV:-$HOME/ncs/.venv}"
if [[ -f "$ncs_venv/bin/activate" ]]; then
    source "$ncs_venv/bin/activate"
fi
cd "$ZEPHYR_BASE"
dest="$app/build/ncs"
number="${BUILD_NUMBER:-43}"
[[ "$number" =~ ^[0-9]+$ ]] || { echo "Invalid BUILD_NUMBER" >&2; exit 1; }

west build --no-sysbuild -b bbc_microbit_v2 -d "$dest/bootloader" "$app/bootloader"
for slot in A B; do
    overlays="$app/boards/ncs.overlay;$app/boards/ir_probe.overlay"
    if [[ "$slot" == B ]]; then
        overlays+=";$app/boards/slot_b.overlay"
    fi
    west build --no-sysbuild -b bbc_microbit_v2 -d "$dest/$slot" "$app" -- \
        "-DPROXI_IR_PROBE=ON" "-DBUILD_NUMBER=$number" "-DEXTRA_CONF_FILE=$app/ncs.conf" \
        "-DEXTRA_DTC_OVERLAY_FILE=$overlays"
done

python3 - "$dest" "$number" <<'PY'
from pathlib import Path
import struct
import sys
from intelhex import IntelHex

initial = IntelHex()
for name, start, end in (("bootloader", 0, 0x2000), ("A", 0x2000, 0x3f000), ("B", 0x3f000, 0x7c000)):
    path = Path(sys.argv[1]) / name / "zephyr/zephyr.bin"
    image = path.read_bytes()
    hexfile = IntelHex(str(path.with_suffix(".hex")))
    # Intel HEX may omit 0xff alignment padding between linker sections.
    if (hexfile.minaddr() != start or hexfile.maxaddr() != start + len(image) - 1
            or hexfile.tobinstr() != image):
        sys.exit(f"HEX layout or data mismatch for {path}")
    if name == "A":
        hexfile.start_addr = None  # Only the bootloader owns the entry point.
    if name != "B":
        initial.merge(hexfile, overlap="error")
    sp, pc = struct.unpack_from("<II", image)
    if len(image) > end-start or not start <= pc < start+len(image) or not pc & 1:
        sys.exit(f"Invalid size or reset vector for {path}")
    if not 0x20000000 < sp <= 0x20020000:
        sys.exit(f"Invalid stack pointer for {path}")
    if name != "bootloader" and (b"FFTG:" not in image or b"VOL?" not in image):
        sys.exit(f"Missing spectrum or audio service for {path}")
    if name != "bootloader" and b"RADAR?" not in image:
        sys.exit(f"Missing polar radar for {path}")
    if name != "bootloader" and b"MTRAIN" not in image:
        sys.exit(f"Missing magnetometer diagnostics for {path}")
    if name != "bootloader" and b"IRP1:P12:4:2000" not in image:
        sys.exit(f"Missing P12 measurement mode for {path}")
    if name != "bootloader" and b"FWVER=1.0.0-ble." + sys.argv[2].encode() + b"\0" not in image:
        sys.exit(f"Missing firmware version for {path}")
    print(f"{name:10}  0x{start:05X}  {len(image):6} bytes  {end-start-len(image):5} free  {path}")
initial.write_hex_file(str(Path(sys.argv[1]) / "proxi-initial.hex"))
PY
