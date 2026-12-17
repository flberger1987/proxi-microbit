"""Read-only hardware check. Default transport is the virtual firmware."""

import argparse
import asyncio
import json
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from ir_compare import RX, TX
from ir_compare import decode as ir_adc
from radar_protocol import RadarDecoder
from telemetry_receiver import parse_telemetry
from telemetry_stream import frames


async def check(client, advance):
    packets = []
    radar = []
    ir = []
    decoder = RadarDecoder()
    version = None
    buf = bytearray()

    def notify(_, data):
        nonlocal version
        for tag, p in frames(buf, data):
            if tag == 0xAB:
                packets.append(parse_telemetry(p))
            elif tag in (179, 180):
                f = decoder.feed(p)
                if f:
                    radar.append(f)
            elif tag == 0xAD:
                rows = ir_adc(p)
                if rows:
                    ir.append(rows)
            elif tag is None and p.startswith(b"VER:"):
                version = p.decode(errors="replace")

    await client.start_notify(TX, notify)
    try:
        # Never enable motors, issue HID reports, start measurements or modify settings.
        for i in range(12):
            if i == 0:
                await client.write_gatt_char(RX, b"VER", response=True)
            if i % 4 == 0:
                await client.write_gatt_char(RX, b"RADAR?", response=True)
            await client.write_gatt_char(RX, b"IRADC", response=True)
            await advance(0.25)
            if any(
                f["motor_linear"]
                or f["motor_angular"]
                or f["motors_enabled"]
                or f["autonav_enabled"]
                for f in packets
            ):
                raise RuntimeError("Antrieb aktiv. Controller trennen und im Stillstand testen.")
    finally:
        await client.stop_notify(TX)
    valid = {pair[0][0] for pair in ir if all(row[2] for row in pair)}
    recent = [f for f in packets if not (f["heading_stale"] or f["ir_stale"])]
    if not version or len(valid) < 6 or len({p["timestamp_ms"] for p in recent}) < 30:
        raise RuntimeError("Unvollständige oder veraltete IR- bzw. Kursdaten")
    if len(radar) < 15 or any(f["state"] or f["flags"] & 6 != 6 for f in radar):
        raise RuntimeError("Keine stabilen Radarwerte im Stillstand")
    return dict(
        version=version,
        telemetry=len(packets),
        fresh=len(recent),
        ir_pairs=len(valid),
        radar=len(radar),
    )


async def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--device", help="BLE identifier of an idle Proxi with its controller disconnected"
    )
    args = parser.parse_args()
    if args.device:
        from bleak import BleakClient

        async with BleakClient(args.device, timeout=12) as client:
            result = await asyncio.wait_for(check(client, asyncio.sleep), 15)
    else:
        from virtual_proxi import Robot, build

        with tempfile.TemporaryDirectory() as d, Robot(build(d)) as bot:

            async def advance(s):
                bot.step(round(1000 * s))

            result = await check(bot, advance)
    print(json.dumps({"transport": "BLE" if args.device else "Simulation", **result}, indent=2))


if __name__ == "__main__":
    asyncio.run(main())
