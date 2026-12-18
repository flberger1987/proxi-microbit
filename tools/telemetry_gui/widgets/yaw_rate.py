"""Angular velocity in degrees per second."""

from .readings import SignedReadings


class YawRateWidget(SignedReadings):
    def __init__(self, parent=None):
        super().__init__(("Drehrate",), "°/s", 50, parent)
        self.rate = 0

    def update_rate(self, rate):
        self.rate = rate
        self.change(rate)
