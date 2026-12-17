"""One user-initiated test run. Heartbeats cannot create a new run."""

import asyncio
import time

from PyQt6.QtCore import QTimer


class BenchSession:
    def __init__(self, owner, receiver, cancel):
        self.owner = owner
        self.rx = receiver
        self.cancel = cancel
        self.request = None
        self.ident = None
        self.confirmed = False
        self.timer = QTimer(owner)
        self.timer.setInterval(180)
        self.timer.timeout.connect(self.tick)

    def start(self, ident):
        self.finish()
        self.ident = ident
        self.last = time.monotonic()
        self.timer.start()

    def confirm(self):
        if self.ident is not None:
            self.last = time.monotonic()
            self.confirmed = True

    def finish(self):
        self.timer.stop()
        self.ident = None
        self.confirmed = False
        if self.request and not self.request.done():
            self.request.cancel()
        self.request = None

    def stop(self):
        if self.ident is None:
            return
        self.finish()
        asyncio.ensure_future(self.rx.send_command(self.cancel))

    def tick(self):
        if self.ident is None:
            return
        if not self.owner.isVisible() or time.monotonic() - self.last > 0.7:
            self.stop()
            return
        if self.confirmed and (self.request is None or self.request.done()):
            self.request = asyncio.ensure_future(
                self.rx.send_command(f"BENCH:K:{self.ident:04d}")
            )
