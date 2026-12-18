#!/usr/bin/env python3
"""
BLE Telemetry Receiver for Kosmos Proxi Robot

Receives and parses binary telemetry packets from the robot via BLE NUS.
Connect to the robot BEFORE pairing the Xbox controller.

Usage:
    python telemetry_receiver.py          # Console mode
    python telemetry_receiver.py --gui    # GUI mode
    python telemetry_receiver.py -g       # GUI mode (short)

Requirements:
    pip install bleak                     # For console mode
    pip install -r requirements.txt       # For GUI mode (adds PyQt6, pyqtgraph, qasync)

Protocol:
    - Magic byte: 0xAB
    - 36-byte packets at ~20Hz
    - Little-endian (ARM native)
"""

import argparse
from telemetry_stream import frames, rate_hz
from radar_protocol import NAV_STATES
import asyncio
import struct

try:
    from bleak import BleakClient, BleakScanner as BleakScanner
except ImportError:
    print("Please install bleak: pip install bleak")
    exit(1)

from proxi_ble import NUS_RX_UUID, NUS_TX_UUID, NUS_SERVICE_UUID, find_peer, subscribe

# Telemetry packet format (36 bytes, little-endian)
TELEMETRY_MAGIC = 0xAB
TELEMETRY_FORMAT = '<BBIhhHhHHbbBBHhhhhhh'
TELEMETRY_SIZE = 36

# Thread stats packet format (12 bytes, little-endian)
THREAD_STATS_MAGIC = 0xAC
THREAD_STATS_FORMAT = '<BBBBIHH'
THREAD_STATS_SIZE = 12

# Thread IDs
THREAD_NAMES = {
    0: "main",
    1: "motor",
    2: "sensor",
    3: "ble_ctrl",
    4: "telemetry",
    5: "audio",
    6: "ir_sensors",
    7: "autonav",
    8: "idle",
}

def parse_telemetry(data: bytes) -> dict | None:
    """Parse a telemetry packet from raw bytes."""
    if len(data) != TELEMETRY_SIZE:
        return None

    if data[0] != TELEMETRY_MAGIC or data[1] != 1:
        return None

    fields = struct.unpack(TELEMETRY_FORMAT, data)

    return {
        'type': 'telemetry',
        'magic': fields[0],
        'version': fields[1],
        'timestamp_ms': fields[2],
        'roll': fields[3] / 10.0,
        'pitch': fields[4] / 10.0,
        'heading': fields[5] / 10.0,
        'yaw_rate': fields[6] / 10.0,
        'ir_left_mm': fields[7],
        'ir_right_mm': fields[8],
        'motor_linear': fields[9],
        'motor_angular': fields[10],
        'nav_state': NAV_STATES.get(fields[11], f"UNKNOWN({fields[11]})"),
        'autonav_enabled': bool(fields[12] & 0x01),
        'motors_enabled': bool(fields[12] & 0x02),
        'heading_stale': bool(fields[12] & 0x04),
        'ir_stale': bool(fields[12] & 0x08),
        'target_heading': fields[13] / 10.0 if fields[13] != 0xFFFF else None,
        'raw_accel': (fields[14], fields[15], fields[16]),
        'raw_mag': (fields[17], fields[18], fields[19]),
    }


def parse_thread_stats(data: bytes) -> dict | None:
    """Parse a thread stats packet from raw bytes."""
    if len(data) != THREAD_STATS_SIZE:
        return None

    if data[0] != THREAD_STATS_MAGIC or data[1] != 1:
        return None

    fields = struct.unpack(THREAD_STATS_FORMAT, data)

    return {
        'type': 'thread_stats',
        'magic': fields[0],
        'version': fields[1],
        'thread_id': fields[2],
        'thread_name': THREAD_NAMES.get(fields[2], f"unknown({fields[2]})"),
        'thread_count': fields[3],
        'timestamp_ms': fields[4],
        'cpu_permille': fields[5],        # 0-1000 = 0.0%-100.0%
        'cpu_percent': fields[5] / 10.0,  # Convenience field
        'stack_used': fields[6],
    }


def format_telemetry(pkt: dict) -> str:
    """Format telemetry packet for display."""
    lines = [
        f"[{pkt['timestamp_ms']:8d}ms] Roll:{pkt['roll']:6.1f}\u00b0 Pitch:{pkt['pitch']:6.1f}\u00b0 Hdg:{pkt['heading']:5.1f}\u00b0",
        f"  Yaw:{pkt['yaw_rate']:5.1f}\u00b0/s  IR L:{pkt['ir_left_mm']:4d}mm R:{pkt['ir_right_mm']:4d}mm",
        f"  Motor: lin={pkt['motor_linear']:4d} ang={pkt['motor_angular']:4d}",
        f"  Nav: {pkt['nav_state']} {'AUTO' if pkt['autonav_enabled'] else 'MANUAL'} {'MTR_ON' if pkt['motors_enabled'] else 'MTR_OFF'}",
    ]
    if pkt['heading_stale'] or pkt['ir_stale']:
        lines.append("  Stale: " + ("heading " if pkt['heading_stale'] else "")
                     + ("IR" if pkt['ir_stale'] else ""))
    if pkt['target_heading'] is not None:
        lines.append(f"  Target: {pkt['target_heading']:.1f}\u00b0")
    # Raw sensor data
    a = pkt['raw_accel']
    m = pkt['raw_mag']
    lines.append(f"  Accel: {a[0]:+5d} {a[1]:+5d} {a[2]:+5d} mg")
    lines.append(f"  Mag:   {m[0]:+5d} {m[1]:+5d} {m[2]:+5d} mG")
    return '\n'.join(lines)


class TelemetryReceiver:
    def __init__(self, log_file: str | None = None):
        self.buffer = bytearray()
        self.packet_count = 0
        self.thread_packet_count = 0
        self.last_timestamp = None
        self.probe = False
        self.last_telemetry = None
        self.thread_stats = {}  # thread_id -> latest stats
        self.rate = 0.0
        self.log_file = None
        self.log_path = log_file

        # Open log file if specified
        if log_file:
            self._init_log_file(log_file)

    def _init_log_file(self, log_file: str):
        """Initialize CSV log file with header."""
        self.log_file = open(log_file, 'w')
        # Write CSV header
        self.log_file.write(
            "timestamp_ms,roll,pitch,heading,target_heading,yaw_rate,"
            "ir_left_mm,ir_right_mm,motor_linear,motor_angular,"
            "nav_state,autonav_enabled,motors_enabled,"
            "raw_ax,raw_ay,raw_az,raw_mx,raw_my,raw_mz,heading_stale,ir_stale\n"
        )
        self.log_file.flush()
        print(f"Logging to: {log_file}")

    def _log_packet(self, pkt: dict):
        """Write telemetry packet to log file."""
        if not self.log_file:
            return

        target = pkt['target_heading'] if pkt['target_heading'] is not None else -1
        raw_a = pkt['raw_accel']
        raw_m = pkt['raw_mag']

        line = (
            f"{pkt['timestamp_ms']},"
            f"{pkt['roll']:.1f},{pkt['pitch']:.1f},{pkt['heading']:.1f},{target:.1f},"
            f"{pkt['yaw_rate']:.1f},"
            f"{pkt['ir_left_mm']},{pkt['ir_right_mm']},"
            f"{pkt['motor_linear']},{pkt['motor_angular']},"
            f"{pkt['nav_state']},{int(pkt['autonav_enabled'])},{int(pkt['motors_enabled'])},"
            f"{raw_a[0]},{raw_a[1]},{raw_a[2]},"
            f"{raw_m[0]},{raw_m[1]},{raw_m[2]},"
            f"{int(pkt['heading_stale'])},{int(pkt['ir_stale'])}\n"
        )
        self.log_file.write(line)

        # Flush every 20 packets (~1 second)
        if self.packet_count % 20 == 0:
            self.log_file.flush()

    def close(self):
        """Close log file."""
        if self.log_file:
            self.log_file.close()
            print(f"Log saved to: {self.log_path}")

    def handle_notification(self, sender, data: bytes):
        """Handle incoming BLE notification."""
        if data.startswith(b"IRP1:P12:"):
            self.probe = True
            return
        if self.probe:
            return
        for magic, packet in frames(self.buffer, data):
            if magic == TELEMETRY_MAGIC:
                pkt = parse_telemetry(packet)
                self.packet_count += 1
                self.last_telemetry = pkt
                self.rate = rate_hz(self.last_timestamp, pkt['timestamp_ms'])
                self.last_timestamp = pkt['timestamp_ms']
                self._log_packet(pkt)
                self._update_display()
            elif magic == THREAD_STATS_MAGIC:
                pkt = parse_thread_stats(packet)
                self.thread_packet_count += 1
                self.thread_stats[pkt['thread_id']] = pkt
                self._update_display()

    def _update_display(self):
        """Update console display."""
        # Clear screen and print
        print("\033[2J\033[H", end="")  # ANSI clear screen
        print(f"=== Kosmos Proxi Telemetry ({self.rate:.1f} Hz) ===")

        if self.last_telemetry:
            print(format_telemetry(self.last_telemetry))

        # Thread stats section
        if self.thread_stats:
            print("\n--- Thread Stats ---")
            for tid in sorted(self.thread_stats.keys()):
                ts = self.thread_stats[tid]
                print(f"  {ts['thread_name']:12s}: CPU {ts['cpu_percent']:5.1f}%  Stack {ts['stack_used']:4d}B")

        print(f"\nPackets: {self.packet_count} tele, {self.thread_packet_count} thread")
        print("\nPress Ctrl+C to exit")


async def find_robot():
    print("Scanning for Ozzy...")
    return await find_peer(10.0)


async def run_console(address: str | None = None, log_file: str | None = None):
    """Run in console mode."""
    print("Kosmos Proxi Telemetry Receiver")
    print("=" * 40)

    ident = ""
    if address:
        device_address = address
        device_name = address
        print(f"Connecting to {address}...")
    else:
        device = await find_robot()
        if not device:
            print("Robot not found! Make sure it's powered on and advertising.")
            print("Try connecting BEFORE pairing the Xbox controller.")
            return
        device_address = device.device
        ident = device.ident
        device_name = device.name

    receiver = TelemetryReceiver(log_file=log_file)

    try:
        async with BleakClient(device_address, services=[NUS_SERVICE_UUID]) as client:
            print(f"Connected to {device_name}")

            info = await subscribe(client, receiver.handle_notification, ident)
            if info is None:
                await client.write_gatt_char(NUS_RX_UUID, b"IRP?", response=True)
                await asyncio.sleep(.8)
            if receiver.probe or (info and info.mode == "P"):
                print("IR-Messmodus aktiv. Dashboard oder ir-modulation.command verwenden.")
                return
            if (not info or info.mode == "S") and not receiver.packet_count:
                await client.write_gatt_char(NUS_RX_UUID, b"TELEON\n", response=True)
            print("Receiving telemetry... (press Ctrl+C to exit)")

            # Keep running
            try:
                while client.is_connected and not receiver.probe:
                    await asyncio.sleep(1)
            except KeyboardInterrupt:
                print("\nDisconnecting...")

            if client.is_connected:
                await client.stop_notify(NUS_TX_UUID)
    finally:
        receiver.close()


def run_gui(address: str | None = None, demo=False, mag_demo=False, fft_demo=False, radar_demo=False, virtual=None, welcome=False, usb=False):
    """Run in GUI mode."""
    try:
        from PyQt6.QtCore import QSettings
        from PyQt6.QtWidgets import QApplication
        import qasync
    except ImportError:
        print("GUI mode requires additional dependencies.")
        print("Please install: pip install -r requirements.txt")
        print("  (PyQt6, pyqtgraph, qasync)")
        exit(1)

    from telemetry_gui import TelemetryDashboard, BLEReceiver

    # Create Qt application
    app = QApplication([])
    app.setApplicationName("Kosmos Proxi Telemetry")

    prefs = QSettings("ProxiMicro", "Telemetry")
    if welcome:
        from telemetry_gui.welcome import Welcome
        app.setQuitOnLastWindowClosed(False)
        prompt=Welcome(prefs)
        if not prompt.exec():
            return
        app.setQuitOnLastWindowClosed(True)
        usb=prompt.choice=="usb"
        if prompt.choice=="virtual":
            import native
            virtual=native.NATIVE/native.filename("virtual-proxi")
            if not native.FROZEN and not virtual.is_file():
                virtual=native.compile_helper("virtual-proxi", native.NATIVE)

    # Create event loop with qasync
    loop = qasync.QEventLoop(app)
    asyncio.set_event_loop(loop)

    # qasync pumps the Windows GUI message loop on the BLE thread.
    import sys
    if sys.platform=="win32":
        from bleak.backends.winrt.util import allow_sta
        allow_sta()
    # Create BLE receiver
    receiver = BLEReceiver(address)

    # Create dashboard
    dashboard = TelemetryDashboard(receiver, settings=prefs)
    dashboard.show()

    if virtual is not None:
        from telemetry_gui.widgets.virtual import VirtualPanel
        dashboard.virtual_panel = VirtualPanel(dashboard,virtual)
        app.aboutToQuit.connect(dashboard.virtual_panel.close_robot)
    elif radar_demo:
        dashboard.radar.setup_demo()
        dashboard.tab_widget.setCurrentWidget(dashboard.radar)
        dashboard.tab_widget.setTabEnabled(0,False)
        for tab in (dashboard.ir_probe,dashboard.magnetometer):
            dashboard.tab_widget.setTabEnabled(dashboard.tab_widget.indexOf(tab),False)
        dashboard.conn_label.setText("Offline · Simulation")
        dashboard.conn_label.setStyleSheet("color:#55e2ad;font-weight:bold;")
        dashboard.statusbar.showMessage("Radar · synthetische Umgebung mit der C-Navigation der Firmware")
        dashboard.rate_label.setText("Offline")
    elif fft_demo:
        dashboard.spectrum.setup_demo()
        dashboard.tab_widget.setCurrentWidget(dashboard.spectrum)
        for w in (dashboard.ir_probe, dashboard.magnetometer):
            dashboard.tab_widget.setTabEnabled(dashboard.tab_widget.indexOf(w),False)
        dashboard.tab_widget.setTabEnabled(0, False)
        dashboard.conn_label.setText("Offline · Simulation")
        dashboard.statusbar.showMessage("FFT · Simulation ohne Funk · Klangvorschau am Mac verfügbar")
    elif mag_demo:
        from mag_sim import MagnetometerDemo
        dashboard.magnetometer.demo = MagnetometerDemo()
        receiver.connection_changed.emit(True, "Simulation")
        dashboard.tab_widget.setCurrentWidget(dashboard.magnetometer)
        dashboard.tab_widget.setTabEnabled(0,False)
        dashboard.tab_widget.setTabEnabled(dashboard.tab_widget.indexOf(dashboard.ir_probe),False)
        dashboard.record_button.setEnabled(False)
        dashboard.statusbar.showMessage("Magnetometer · Offline-Simulation mit Firmware-Code · Zeitraffer 4×")
    elif demo:
        from ir_modulation import Demo
        receiver.probe = Demo()
        receiver.connection_changed.emit(True, "Simulation")
    else:
        dashboard.usb_button.setEnabled(True)
        dashboard.bluetooth.enable(start=not usb)
        if usb:
            dashboard.usb.open_tool()
        elif welcome and not dashboard.bluetooth.job:
            dashboard.bluetooth.start()

    # Run the event loop
    with loop:
        try:
            loop.run_forever()
        except KeyboardInterrupt:
            pass


def main():
    parser = argparse.ArgumentParser(
        description="Kosmos Proxi Telemetry Receiver",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  python telemetry_receiver.py              # Console mode with auto-scan
  python telemetry_receiver.py --gui        # GUI dashboard
  python telemetry_receiver.py -g           # GUI dashboard (short)
  python telemetry_receiver.py --address XX:XX:XX:XX:XX:XX  # Direct connect
        """
    )

    parser.add_argument(
        '-g', '--gui',
        action='store_true',
        help='Launch GUI dashboard instead of console output'
    )

    parser.add_argument(
        '-a', '--address',
        type=str,
        default=None,
        help='BLE device address (skip scanning)'
    )

    parser.add_argument(
        '-l', '--log',
        type=str,
        default=None,
        metavar='FILE',
        help='Log telemetry to CSV file (e.g., --log telemetry.csv)'
    )

    demo_mode = parser.add_mutually_exclusive_group()
    demo_mode.add_argument("--welcome", action="store_true",help="Choose simulator, USB or Bluetooth")
    demo_mode.add_argument("--usb", action="store_true",help="Open first-install tool without BLE")
    demo_mode.add_argument("--demo", action="store_true", help="IR dashboard simulation without BLE")
    demo_mode.add_argument("--radar-demo", action="store_true", help="Replay polar navigation with firmware code, without hardware")
    demo_mode.add_argument("--fft-demo", action="store_true", help="Three FFT recordings without hardware")
    demo_mode.add_argument("--mag-demo", action="store_true", help="Magnetometer simulation without BLE")
    demo_mode.add_argument("--virtual-proxi", action="store_true", help="Run the virtual firmware and motors offline")
    args = parser.parse_args()
    if (args.welcome or args.usb or args.demo or args.mag_demo or args.fft_demo or args.radar_demo or args.virtual_proxi) and (not args.gui or args.address):
        parser.error("Simulations require --gui without --address")

    if args.virtual_proxi:
        import tempfile
        from virtual_proxi import build
        with tempfile.TemporaryDirectory() as folder:
            run_gui(virtual=build(folder))
    elif args.gui:
        run_gui(args.address, args.demo, args.mag_demo, args.fft_demo, args.radar_demo, welcome=args.welcome, usb=args.usb)
    else:
        asyncio.run(run_console(args.address, log_file=args.log))


if __name__ == "__main__":
    main()
