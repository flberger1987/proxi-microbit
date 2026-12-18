"""Deterministic, process-isolated Proxi. No physical Bluetooth or flash access."""

import json
import os
import select
import native
import queue
import threading
import struct
import subprocess
import tempfile
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SCENES = (
    "Freie Fläche",
    "Links frei",
    "Rechts frei",
    "Sackgasse",
    "Wand",
    "Ausgang hinten",
    "Dunkle Wand",
)
FAULTS = (
    "Ohne Störung",
    "Drehmotor blockiert",
    "IR rechts ausgefallen",
    "Kompassausfall",
    "Magnetfeld gestört",
    "Helles Umgebungslicht",
    "Hindernis direkt davor",
)


def build(directory, sanitize=False):
    if native.FROZEN or native.WINDOWS or (not sanitize and (native.NATIVE / ".use-prebuilt").exists()):
        return native.NATIVE / native.filename("virtual-proxi")
    binary = Path(directory).resolve() / "virtual-proxi"
    subprocess.run(
        [
            "bash",
            str(ROOT / "tests/virtual/build.sh"),
            str(binary),
            "sanitize" if sanitize else "normal",
        ],
        check=True,
        timeout=120,
    )
    return binary


class Robot:
    def __init__(self, binary, flash=None, *, early_boot=False):
        args = [str(binary)]
        if early_boot:
            args.append("--early-boot")
        if flash:
            args.append(str(flash))
        self.proc = subprocess.Popen(
            args,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            bufsize=0,
            creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
        )
        # WinSock select cannot wait on an anonymous Windows pipe.
        if native.WINDOWS:
            self.pipe = queue.Queue()
            threading.Thread(target=self._pump, daemon=True).start()
        self.buffer = bytearray()
        self.map = {"posts": [], "wall": 0}
        self.notify = None
        self.is_connected = True
        try:
            self._read()
        except BaseException:
            self.close()
            raise

    def _pump(self):
        try:
            while chunk := self.proc.stdout.read(65536):
                self.pipe.put(chunk)
        finally:
            self.pipe.put(b"")

    def _read(self):
        frames = []
        until = time.monotonic() + 10
        while True:
            while b"\n" not in self.buffer:
                left = until - time.monotonic()
                if native.WINDOWS:
                    try:
                        chunk = self.pipe.get(timeout=max(0, left))
                    except queue.Empty as exc:
                        raise TimeoutError("Virtueller Proxi antwortet nicht") from exc
                else:
                    if left <= 0 or not select.select([self.proc.stdout], [], [], left)[0]:
                        raise TimeoutError("Virtueller Proxi antwortet nicht")
                    chunk = os.read(self.proc.stdout.fileno(), 65536)
                if not chunk:
                    raise RuntimeError("Virtueller Proxi unerwartet beendet")
                self.buffer.extend(chunk)
            i = self.buffer.index(10)
            line = bytes(self.buffer[:i])
            del self.buffer[: i + 1]
            if line.startswith(b"="):
                self.map = json.loads(line[1:])
            elif line.startswith(b">"):
                frames.append(bytes.fromhex(line[1:].decode()))
            else:
                self.state = json.loads(line)
                if self.notify:
                    for data in frames:
                        self.notify(None, data)
                return frames

    def command(self, line):
        if len(line) > 540 or "\n" in line or "\r" in line:
            raise ValueError("Invalid simulator command")
        self.proc.stdin.write((line + "\n").encode("ascii"))
        return self._read()

    def step(self, ms):
        if not 0 <= ms <= 120000:
            raise ValueError(ms)
        return self.command(f"step {int(ms)}")

    def nus(self, payload):
        if not self.is_connected:
            raise ConnectionError("Offline")
        if isinstance(payload, str):
            payload = payload.encode()
        return self.command("nus " + payload.hex())

    def hid(self, dpad=0, buttons=0, walk=0, turn=0, share=False, lateral=0, right_x=0, right_y=0):
        """Generate a 16-byte Xbox BLE report, buttons in wire bit order."""
        if any(abs(v) > 100 for v in (walk, turn, lateral, right_x, right_y)):
            raise ValueError("Axis out of range")
        data = struct.pack(
            "<6HBHB",
            32768 + round(lateral * 327.67),
            32768 - round(walk * 327.67),
            32768 + round(right_x * 327.67),
            32768 - round(right_y * 327.67),
            max(0, round(-turn * 10.23)),
            max(0, round(turn * 10.23)),
            dpad,
            buttons,
            int(share),
        )
        return self.command("hid " + data.hex())

    def attach(self):
        self.command("pad 1")
        self.hid()
        if not self.state["enabled"]:
            raise RuntimeError("Virtual controller unavailable")

    def start(self, survey=False):
        self.hid()
        self.hid(dpad=1, buttons=0x400 if survey else 0)
        self.hid()

    def stop(self):
        self.command("key 1 1")
        self.command("key 1 0")
        self.step(0)

    async def start_notify(self, uuid, callback):
        self.notify = callback

    async def stop_notify(self, uuid):
        self.notify = None

    async def write_gatt_char(self, uuid, data, response=True):
        self.nus(data)

    async def disconnect(self):
        if self.is_connected:
            self.command("link 0")
        self.is_connected = False
        self.notify = None

    def close(self):
        self.is_connected = False
        self.notify = None
        self.proc.stdin.close()
        try:
            self.proc.wait(timeout=3)
        except subprocess.TimeoutExpired:
            self.proc.kill()
            self.proc.wait()
        finally:
            self.proc.stdout.close()
        if self.proc.returncode:
            raise RuntimeError(f"Simulator exit {self.proc.returncode}")

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.close()


def main():
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", type=int, default=2, choices=range(len(SCENES)))
    parser.add_argument("--fault", type=int, default=0, choices=range(len(FAULTS)))
    parser.add_argument("--seconds", type=int, default=35, choices=range(1, 121), metavar="1..120")
    parser.add_argument("--survey", action="store_true")
    parser.add_argument("--seed", type=int, default=1)
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as d, Robot(build(d)) as bot:
        bot.command(f"seed {args.seed & 0x7FFFFFFF}")
        bot.command(f"world {args.scene}")
        bot.command(f"fault {args.fault}")
        bot.attach()
        bot.step(1000)
        bot.start(args.survey)
        for i in range(args.seconds):
            bot.step(1000)
            print(json.dumps(bot.state))
            if bot.state["nav"] in (8, 9):
                break


if __name__ == "__main__":
    main()
