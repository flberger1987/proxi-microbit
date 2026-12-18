"""Packaged entry point. Start offline unless a hardware mode is selected."""

import os
from pathlib import Path
import sys
import traceback

import native


def self_test():
    """Exercise the packaged resources, native modules and simulator, with no BLE."""
    os.environ["QT_QPA_PLATFORM"] = "offscreen"
    from PyQt6.QtWidgets import QApplication
    import qasync
    import asyncio
    import usb_install
    import dance_sync
    import mag_sim
    import mag_spectrum
    import proxi_sounds
    import radar_demo
    from telemetry_gui import BLEReceiver, TelemetryDashboard
    from telemetry_gui.widgets.virtual import VirtualPanel
    from virtual_proxi import Robot

    assert usb_install.load_image().build == 57
    assert len(dance_sync.bars(3)) == 36
    assert len(proxi_sounds.notes(7))
    assert radar_demo.scene(1)
    assert mag_sim.MagnetometerDemo()
    assert len(mag_spectrum.demo_records()) == 3
    assert (native.TOOLS / "assets/dance/Freilauf.mp3").is_file()
    binary = native.NATIVE / native.filename("virtual-proxi")
    with Robot(binary) as robot:
        assert robot.nus("VER")[0].startswith(b"VER:1.0.0-ble.57,")
        robot.nus("PAIR:X")
        assert b"PAIR:OK\r\n" in robot.step(100)
        assert robot.state["pwm"] == [0, 0]
    app = QApplication([])
    app.setQuitOnLastWindowClosed(False)
    loop = qasync.QEventLoop(app)
    asyncio.set_event_loop(loop)

    async def run():
        win = TelemetryDashboard(BLEReceiver())
        win.show()
        vp = win.virtual_panel = VirtualPanel(win, binary)
        try:
            win.set_language("en")
            vp.advance(150)
            assert (
                win.packet_count
                and not win.usb_button.isEnabled()
                and not win.bluetooth.enabled
            )
            for page, (button, title, _) in win.rail.items.items():
                button.click()
                await asyncio.sleep(0.02)
                assert win.tab_widget.currentWidget() is page, title
            win.set_language("de")
            assert not win.grab().isNull()
        finally:
            win.close()
            await asyncio.sleep(0.1)

    with loop:
        loop.run_until_complete(run())


if __name__ == "__main__":
    if "--self-test" in sys.argv:
        try:
            self_test()
        except BaseException:
            Path("proxi-smoke.log").write_text(traceback.format_exc(), encoding="utf-8")
            raise SystemExit(1)
        Path("proxi-smoke.log").write_text(
            "PASS desktop, packaged helpers, virtual robot, image and dashboard\n",
            encoding="utf-8",
        )
    else:
        native.DATA.mkdir(parents=True, exist_ok=True)
        os.chdir(native.DATA)
        from telemetry_receiver import main

        if len(sys.argv) == 1:
            sys.argv.extend(("--gui", "--welcome"))
        main()
