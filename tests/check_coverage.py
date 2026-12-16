"""Host coverage on macOS, with unexecuted NCS application files counted as zero."""

import argparse
import csv
import json
import os
import shlex
import subprocess as sp
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
FW = ROOT / "imu_orientation/firmware"
SRC = FW / "src"
INVENTORY = FW / "build/ncs/A/compile_commands.json"
# Exclude standalone analysis, calibration, update and HIL utilities from the dashboard figure.
OTHER = {"analyze_telemetry", "heading_simulation", "sensor_model", "ota_upload", "ir_calibrate"}
WRAPPER = """#!/usr/bin/env python3
from pathlib import Path
import os,subprocess,sys,shutil
args=sys.argv[1:]
out=Path(args[args.index('-o')+1])
# Mock symbols may share a name and a control-flow hash with real driver functions.
# Prefix just the mocks in the small unit test executables before merging profiles.
renames={
 'test_ble': 'robot_get_state robot_set_state robot_is_controller_connected smp_bt_pause_advertising smp_bt_resume_advertising',
 'test_fft': 'robot_get_state smp_bt_is_connected sensors_is_calibrating mag_training mag_fft_values motor_get_duty sensors_get_thread_id audio_stop',
 'test_mag': 'robot_get_state smp_bt_is_connected motor_get_duty motor_is_active',
 'mag.so': 'robot_get_state smp_bt_is_connected motor_get_duty motor_is_active',
}
defines=['-D'+n+'=vp_mock_'+n for n in renames.get(out.name,'').split()]
subprocess.run([os.environ['VP_CLANG'],*args,*defines,'-O0','-fprofile-instr-generate','-fcoverage-mapping'],check=True)
shutil.copyfile(out,Path(os.environ['VP_OBJECTS'])/out.name)
"""


def clang_export(files, profile=None):
    cmd = [
        "xcrun",
        "llvm-cov",
        "export",
        "-summary-only",
        "-ignore-filename-regex=(/tests/|/tools/|/ncs/|[.]h$)",
        "-instr-profile=" + str(profile) if profile else "--empty-profile",
        str(files[0]),
    ]
    for f in files[1:]:
        cmd += ["-object", str(f)]
    data = json.loads(sp.check_output(cmd))["data"][0]["files"]
    return {
        Path(r["filename"]).name: r["summary"] for r in data if Path(r["filename"]).parent == SRC
    }


def arm_baseline(entry, tmp):
    # Compile an empty ARM coverage map only for files absent from every host binary.
    args = shlex.split(entry["command"])
    includes = Path(args[0]).parents[1] / "arm-zephyr-eabi/include"
    flags = []
    for i, arg in enumerate(args[1:], 1):
        if arg.startswith(
            (
                "-D",
                "-I",
                "--sysroot=",
                "-mcpu=",
                "-mthumb",
                "-mfpu=",
                "-mfloat-abi=",
                "-mabi=",
                "-std=",
            )
        ):
            flags.append(arg)
        if arg in ("-imacros", "-isystem"):
            flags.extend((arg, args[i + 1]))
    obj = tmp / (Path(entry["file"]).stem + ".o")
    sp.run(
        [
            "xcrun",
            "clang",
            "--target=arm-none-eabi",
            "-D__PICOLIBC__",
            *flags,
            "-isystem",
            str(includes),
            "-w",
            "-O0",
            "-fcoverage-mapping",
            "-fprofile-instr-generate",
            "-c",
            entry["file"],
            "-o",
            str(obj),
        ],
        cwd=entry["directory"],
        check=True,
    )
    return clang_export([obj])


def measure(tmp, out):
    inventory = {
        Path(x["file"]).name: x
        for x in json.loads(INVENTORY.read_text())
        if Path(x["file"]).parent == SRC
    }
    assert "main.c" in inventory and "ir_probe.c" in inventory
    objects = tmp / "objects"
    objects.mkdir()
    wrapper = tmp / "cc"
    wrapper.write_text(WRAPPER)
    wrapper.chmod(0o755)
    env = dict(
        os.environ,
        VP_CLANG="/usr/bin/cc",
        VP_OBJECTS=str(objects),
        PATH=str(tmp) + os.pathsep + os.environ["PATH"],
        LLVM_PROFILE_FILE=str(tmp / "%p-%m.profraw"),
        QT_QPA_PLATFORM="offscreen",
        COVERAGE_FILE=str(tmp / ".coverage"),
    )
    for cmd in [
        ["bash", "tests/run.sh"],
        [
            sys.executable,
            "-m",
            "coverage",
            "run",
            "--branch",
            "--source=tools",
            "-m",
            "unittest",
            "discover",
            "-s",
            "tests",
            "-p",
            "test_*.py",
        ],
        [sys.executable, "-m", "coverage", "json", "-o", str(out / "python.json")],
    ]:
        sp.run(cmd, check=True, env=env, timeout=240)
    profile = tmp / "host.profdata"
    sp.run(
        ["xcrun", "llvm-profdata", "merge", "-sparse", *tmp.glob("*.profraw"), "-o", profile],
        check=True,
    )
    files = sorted(objects.iterdir())
    assert (objects / "virtual-proxi").exists()
    c = clang_export(files, profile)
    assert c.keys() <= inventory.keys()
    for k in inventory.keys() - c.keys():
        c.update(arm_baseline(inventory[k], tmp))
    assert c.keys() == inventory.keys()
    (out / "firmware.json").write_text(json.dumps(c, indent=2))
    py = json.loads((out / "python.json").read_text())["files"]
    stats = {}
    for k, v in c.items():
        stats[k] = [
            "Firmware",
            v["lines"]["covered"],
            v["lines"]["count"],
            v["branches"]["covered"],
            v["branches"]["count"],
        ]
    for k, v in py.items():
        p = v["summary"]
        stats[k] = [
            "Werkzeuge" if Path(k).stem in OTHER else "Telemetrie",
            p["covered_lines"],
            p["num_statements"],
            p["covered_branches"],
            p["num_branches"],
        ]
    with (out / "coverage.csv").open("w", encoding="utf-8-sig", newline="") as f:
        writer = csv.writer(f, delimiter=";")
        writer.writerow(
            [
                "Datei",
                "Bereich",
                "Zeilen erreicht",
                "Zeilen gesamt",
                "Zweige erreicht",
                "Zweige gesamt",
            ]
        )
        for k in sorted(stats):
            writer.writerow([k, *stats[k]])
    missed = []
    for kind, goal in [
        ("Firmware", 80),
        ("Telemetrie", 80),
        ("nav_core.c", 95),
        ("motor_driver.c", 95),
        ("autonomous_nav.c", 95),
    ]:
        group = [v[1:] for k, v in stats.items() if k == kind or v[0] == kind]
        n, m, b, h = map(sum, zip(*group))
        print(
            f"{kind:20} {n}/{m} lines ({100 * n / m:.2f}%), {b}/{h} branches ({100 * b / h:.2f}%)"
        )
        if n * 100 < goal * m:
            missed.append(kind)
    return missed


if __name__ == "__main__":
    os.chdir(ROOT)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=ROOT / "build/coverage")
    parser.add_argument(
        "--check",
        action="store_true",
        help="Enforce 80 percent lines overall and 95 percent for navigation and motor modules",
    )
    args = parser.parse_args()
    if not INVENTORY.exists():
        parser.error("Build the NCS application with build_ncs.sh first.")
    args.out.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory() as d:
        missed = measure(Path(d), args.out.resolve())
    if missed and args.check:
        sys.exit("Coverage below target: " + ", ".join(missed))
