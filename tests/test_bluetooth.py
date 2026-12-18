"""Radio-free tests for BLE discovery, verified selection and reconnect controls."""
import asyncio
from contextlib import redirect_stdout
import io
import os
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import AsyncMock, patch

os.environ["QT_QPA_PLATFORM"] = "offscreen"
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))

from bleak.exc import BleakError
from PyQt6.QtCore import QSettings
from PyQt6.QtWidgets import QApplication
import ota_upload as ota
import proxi_ble as ble
from telemetry_gui import BLEReceiver, TelemetryDashboard
from telemetry_gui import ble_bridge

APP = QApplication.instance() or QApplication([])


def seen(code, address="ephemeral", rssi=-50):
    d = SimpleNamespace(name=None, address=address)
    a = SimpleNamespace(local_name="Ozzy", service_data={
        ble.NUS_SERVICE_UUID: bytes.fromhex(code)[::-1]}, rssi=rssi)
    return d, a


def reply(key="1234ABCD", mode="N"):
    return f"LINK:1,{key},15000,0,200,247,{mode}\r\n".encode()


class Radio:
    """Bleak client with no access to the OS Bluetooth stack."""
    def __init__(self, answer):
        self.services = SimpleNamespace(get_service=lambda _: True)
        self.answer = answer
        self.writes = []
        self.is_connected = False
        self.drop = None

    async def connect(self):
        self.is_connected = True

    async def __aenter__(self):
        await self.connect()
        return self

    async def __aexit__(self, *exc):
        await self.disconnect()

    async def disconnect(self):
        self.is_connected = False

    async def start_notify(self, uuid, callback):
        self.notify = callback

    async def stop_notify(self, uuid):
        self.notify = None

    async def write_gatt_char(self, uuid, data, response):
        self.writes.append(data)
        if data == b"LINK?":
            self.notify(None, b"KBD:REC\r\n")  # premature data must not reach UI
            self.notify(None, self.answer)


class Selection(unittest.IsolatedAsyncioTestCase):
    def test_parser(self):
        self.assertEqual(ble.board_id("1234abcd"), "1234ABCD")
        for value in ("1234567", "12gh1234", "1234abcd\n"):
            self.assertRaises(ValueError, ble.board_id, value)
        link = ble.parse_link(reply())
        self.assertEqual((link.interval_us, link.latency, link.timeout_ms, link.mtu),
                         (15000, 0, 2000, 247))
        for value in (b"LINK:\xff", b"LINK:1,12", reply("ZZZZZZZZ"), reply(mode="X"),
                      reply().replace(b"15000", b"0"), reply().replace(b"247", b"-1"),
                      reply().replace(b"200,", b"9000,")):
            self.assertIsNone(ble.parse_link(value))
        self.assertEqual(ble.peer(*seen("1234ABCD")).key, "1234ABCD")

    async def test_saved_board_missing_has_no_name_fallback(self):
        async def scan(test, timeout):
            self.assertFalse(test(*seen("1234ABCE")))
            self.assertFalse(test(SimpleNamespace(name="IMU-Sensor", address="old"), None))
            self.assertFalse(test(SimpleNamespace(name="Ozzy", address="other"), None))
        with patch.object(ble.BleakScanner, "find_device_by_filter", scan):
            self.assertIsNone(await ble.find_peer(10, "1234ABCD"))

    async def test_targeted_updater_checks_device_before_any_operation(self):
        good = seen("1234ABCD")
        async def scan(test, timeout):
            self.assertFalse(test(*seen("99887766")))
            self.assertTrue(test(*good))
            return good[0]
        self.assertRaises(ValueError, ota.OtaUploader, "manual", proxi_id="1234ABCD")
        for answer, expected in ((reply(), True), (reply("11223344"), False),
                                 (reply(mode="P"), False), (b"LINK:broken", False)):
            radio = Radio(answer)
            client = ota.OtaUploader(proxi_id="1234abcd")
            with (patch.object(ble.BleakScanner, "find_device_by_filter", scan),
                  patch.object(ble.BleakScanner, "discover", side_effect=AssertionError),
                  patch.object(ota, "BleakClient", return_value=radio) as ctor,
                  redirect_stdout(io.StringIO())):
                self.assertEqual(await client.connect(), expected)
                self.assertIs(ctor.call_args.args[0], good[0])
                self.assertEqual(radio.writes, [b"LINK?"])
                self.assertEqual(radio.is_connected, expected)
                await client.disconnect()

    async def test_handshake_modes_and_gate(self):
        for mode in ("N", "S", "P"):
            rx = BLEReceiver()
            rx.peer = ble.peer(*seen("1234ABCD"))
            rx.client = Radio(reply(mode=mode))
            received = []
            rx.text_received.connect(received.append)
            await rx._subscribe()
            self.assertEqual(received, [])
            self.assertEqual(rx.client.writes, [b"LINK?"] + ([b"TELEON\n"] if mode=="S" else []))
            self.assertEqual(rx.probe is not None, mode == "P")
        rx.client = Radio(reply("1234ABCE"))
        with self.assertRaises(BleakError):
            await rx._subscribe()
        self.assertEqual(rx.client.writes, [b"LINK?"])
        self.assertEqual(received, [])

    async def test_manager_selection_persists_until_forgotten(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        prefs = QSettings(str(Path(folder.name)/"test.ini"), QSettings.Format.IniFormat)
        prefs.setValue("ble/auto", False)
        rx = BLEReceiver()
        win = TelemetryDashboard(rx, settings=prefs)
        self.addCleanup(win.close)
        m = win.bluetooth
        self.assertFalse(win.bluetooth_button.isEnabled())
        m.enable()
        self.assertIsNone(m.job)
        win.bluetooth_button.click()
        self.assertTrue(m.isVisible())
        items = {"new": seen("1234ABCD"), "other": seen("01234567", "second", -79)}
        with patch.object(ble.BleakScanner, "discover", AsyncMock(return_value=items)):
            m.scan.click()
            await m.job
            await asyncio.sleep(0)
        self.assertEqual(m.choices.count(), 2)
        self.assertEqual(m.choices.currentData().ident, "1234ABCD")
        radio = Radio(reply())
        with (patch.object(ble_bridge, "BleakClient", return_value=radio),
              patch.object(ble.BleakScanner, "find_device_by_filter", side_effect=AssertionError)):
            m.use.click()
            for _ in range(50):
                if m.online:
                    break
                await asyncio.sleep(.002)
            self.assertTrue(m.online)
            self.assertEqual(prefs.value("ble/id"), "1234ABCD")
            self.assertTrue(m.stop.isEnabled())
            self.assertFalse(m.forget.isEnabled())
            self.assertIn("2000 ms", m.values[3].text())
            win.set_language("en")
            self.assertEqual(m.stop.text(), "Disconnect")
            self.assertEqual(m.scan.text(), "Scan")
            self.assertIn("15 ms", m.values[2].text())
            self.assertFalse(win.record_button.isChecked())
            radio.notify(None, reply().replace(b"15000", b"30000"))
            self.assertIn("30 ms", m.values[2].text())
            m.close()
            self.assertTrue(m.online)
            m.stop.click()
            await asyncio.gather(m.job, return_exceptions=True)
            await asyncio.sleep(0)
        self.assertFalse(m.online)
        self.assertFalse(radio.is_connected)
        prefs.sync()
        reopened = TelemetryDashboard(BLEReceiver(), settings=prefs)
        self.addCleanup(reopened.close)
        d = reopened.bluetooth
        d.enable()
        self.assertEqual(d.saved, "1234ABCD")
        self.assertIsNone(d.job)
        self.assertEqual(d.connect_button.text(), "Reconnect")
        d.forget.click()
        self.assertFalse(prefs.value("ble/id"))
        self.assertEqual(d.saved, "")
