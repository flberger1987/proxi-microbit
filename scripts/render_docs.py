"""Generate English screenshots with the actual dashboard and virtual radio only."""

import asyncio
import os
from pathlib import Path
import sys
import tempfile
from unittest.mock import patch

os.environ["QT_QPA_PLATFORM"] = "offscreen"
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from PyQt6.QtCore import QSettings
from PyQt6.QtWidgets import QApplication, QMainWindow
from telemetry_gui import BLEReceiver, TelemetryDashboard
from telemetry_gui.welcome import Welcome
from telemetry_gui.widgets.virtual import VirtualPanel
from virtual_proxi import build

OUT = ROOT / "docs/images"
app = QApplication.instance() or QApplication([])


def capture(widget, name):
    app.processEvents()
    if not widget.grab().save(str(OUT / f"{name}.png")):
        raise IOError(name)


async def render(folder):
    settings = QSettings(str(folder / "prefs.ini"), QSettings.Format.IniFormat)
    settings.setValue("language", "en")
    settings.setValue("ble/auto", False)
    welcome = Welcome(settings)
    welcome.show()
    capture(welcome, "welcome")
    welcome.close()
    rx = BLEReceiver()
    win = TelemetryDashboard(rx, settings=settings)
    win.resize(1320, 825)
    QMainWindow.show(win)
    # The documentation fixture never enumerates or opens physical drives.
    from usb_install import Board

    fake = Board(Path("/Volumes/MICROBIT"), "9904000000123456")
    win.usb_button.setEnabled(True)
    with patch("usb_install.boards", return_value=[fake]):
        win.usb.open_tool()
        capture(win.usb, "usb")
        win.usb.close()
    win.usb_button.setEnabled(False)
    vp = win.virtual_panel = VirtualPanel(win, build(folder))
    try:
        vp.timer.stop()
        vp.start(False)
        vp.timer.stop()
        win.rail.activate(win.overview)
        for _ in range(42):
            vp.advance(250)
            await asyncio.sleep(0.002)
        for cmd in ("IRCFG?", "IRFIT?", "IRADC"):
            vp.bot.nus(cmd)
        vp.advance(50)
        capture(win, "overview")
        for page, name in [
            (win.radar, "radar"),
            (vp.field, "arena"),
            (win.links, "controllers"),
            (win.dance, "dance"),
            (win.control_page, "heading"),
        ]:
            win.rail.activate(page)
            vp.advance(100)
            if page is win.links:
                await win.links._read_diagnostics()
            await asyncio.sleep(0.07)
            capture(win, name)
        vp.halt()
        win.rail.activate(win.ir_probe)
        for _ in range(22):
            vp.advance(100)
            vp.bot.nus("IRADC")
            app.processEvents()
        capture(win, "infrared")
    finally:
        win.close()
        await asyncio.sleep(0.05)


if __name__ == "__main__":
    OUT.mkdir(exist_ok=True, parents=True)
    with tempfile.TemporaryDirectory() as tmp:
        asyncio.run(render(Path(tmp)))
