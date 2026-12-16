"""Monitor a Proxi via BLE or recorded USB messages without issuing drive commands."""

import argparse
import asyncio
import sys
import re
import time
from pathlib import Path


def diagnose(lines):
    found = ready = False
    for line in lines:
        # USB sensor output can interleave with a status message.
        if "HID: " in line:
            line = line[line.index("HID: ") :]
        if line.startswith("HID: Scan known"):
            found = ready = False
            print("Automatische Suche.", flush=True)
            continue
        if line.startswith("HID: Scan manual"):
            print("Manueller Suchlauf am Proxi.", flush=True)
            found = ready = False
        elif (
            line.startswith(("HID: Candidate Xbox", "HID: Connecting directly to saved Xbox"))
            or "Saw device 'Xbox" in line
        ):
            print("Xbox gefunden.", flush=True)
            found = True
        elif line.startswith("HID: Connection status="):
            print("Funkverbindung aufgebaut." if line.endswith("=0") else line, flush=True)
        elif line.startswith(("HID: Xbox key missing", "HID: Incomplete Xbox bond")):
            print(
                "Alter Xbox-Schlüssel gefunden. Nur für diesen Controller innerhalb von "
                "90 Sekunden noch einmal A halten, um die alte Kopplung zu entfernen.",
                flush=True,
            )
        elif line.startswith("HID: Renewing"):
            print("Der Proxi sucht gezielt denselben Xbox-Controller.", flush=True)
        elif line.startswith("HID: Security") or "BLE Central: Security failed" in line:
            if re.search(r"(?:error=|err )2\)?$", line):
                print("Verschlüsselung fehlgeschlagen. PIN oder Schlüssel fehlt.", flush=True)
            elif line.startswith("HID:"):
                print(line, flush=True)
        elif line.startswith(("HID: Ready", "HID: Subscribed")):
            ready = True
            print("Eingabekanal angemeldet. Sticks und Trigger loslassen.", flush=True)
        elif line.startswith("HID: Disconnected"):
            ready = False
            print("Verbindung beendet.", flush=True)
        elif (
            line.startswith(("HID: First valid input", "HID: Controller profile saved"))
            and ready
            and found
        ):
            print("Xbox-Eingabebericht bestätigt.", flush=True)
            return True
        elif line.startswith("HID:"):
            print(line, flush=True)
    print("Kein vollständiger neuer Xbox-Verbindungsaufbau während der Beobachtung.")
    return False


async def check_gamepad(client, duration, advance=asyncio.sleep):
    """Observe the firmware's confirmed gamepad and motor state without opening USB."""
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
    from ir_compare import RX, TX
    from mag_protocol import decode_mag
    from telemetry_stream import frames

    status = None
    buf = bytearray()

    def observe(sender, data):
        nonlocal status
        for tag, packet in frames(buf, data):
            if tag == 0xAE:
                value = decode_mag(packet)
                if value:
                    status = value

    await client.start_notify(TX, observe)
    try:
        for i in range(duration):
            status = None
            await client.write_gatt_char(RX, b"MAG?", response=True)
            await advance(1)
            if status is None:
                continue
            if status["walk"] or status["turn"]:
                print("Antrieb aktiv. Prüfung abgebrochen.")
                return False
            if status["flags"] & 32:
                print("Gamepad angemeldet, Antrieb freigegeben, beide PWM-Werte null.")
                return True
            if i % 10 == 0:
                print(
                    f"Laufzeit {status['ms'] / 1000:.1f} s, noch kein freigegebenes Gamepad.",
                    flush=True,
                )
        return False
    finally:
        if client.is_connected:
            await client.stop_notify(TX)


async def via_ble(address, duration):
    from bleak import BleakClient, BleakScanner
    from bleak.exc import BleakError

    device = address or await BleakScanner.find_device_by_name("Ozzy", timeout=12)
    if not device:
        raise SystemExit("Ozzy nicht gefunden.")
    try:
        async with BleakClient(device, timeout=12) as client:
            return await check_gamepad(client, duration)
    except (BleakError, TimeoutError) as exc:
        print(f"Keine BLE-Verbindung zu Ozzy ({exc}). Dashboard schließen und ohne --device suchen.")
        return False


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--log", type=Path, help="Replay a previously saved USB trace")
    source.add_argument(
        "--usb",
        action="store_true",
        help="Detailed USB trace. Closing this port may restart the board.",
    )
    source.add_argument("--device", help="BLE identifier instead of automatic discovery")
    parser.add_argument("--seconds", type=int, default=210)
    args = parser.parse_args()
    if args.log:
        return diagnose(args.log.read_text(errors="replace").splitlines())
    if not args.usb:
        return asyncio.run(via_ble(args.device, args.seconds))
    print("Achtung: Beim Schließen des USB-Anschlusses kann der micro:bit neu starten.")
    import serial
    from serial.tools import list_ports

    ports = [p.device for p in list_ports.comports() if (p.vid, p.pid) == (0x0D28, 0x0204)]
    if len(ports) != 1:
        raise SystemExit("Genau einen micro:bit mit DAPLink anschließen.")
    with serial.Serial(ports[0], 115200, timeout=0.25, exclusive=True) as port:
        import termios

        attr = termios.tcgetattr(port.fileno())
        attr[2] &= ~termios.HUPCL
        termios.tcsetattr(port.fileno(), termios.TCSANOW, attr)
        stop = time.monotonic() + args.seconds
        print("USB bereit. Controller und Proxi wie in der README beschrieben koppeln.", flush=True)

        def messages():
            while time.monotonic() < stop:
                yield port.readline().decode(errors="replace").strip()

        return diagnose(messages())


if __name__ == "__main__":
    raise SystemExit(0 if main() else 1)
