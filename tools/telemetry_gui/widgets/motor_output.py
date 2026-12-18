"""Signed motor duty matched to the firmware's command conversion."""

from dance_sync import duty
from .readings import SignedReadings


class MotorOutputWidget(SignedReadings):
    def __init__(self, parent=None):
        super().__init__(("Gehen", "Drehen"), " %", 100, parent)
        self.linear = self.angular = 0

    def update_motors(self, linear, angular):
        self.linear = duty(max(-100, min(100, linear)))
        self.angular = duty(max(-100, min(100, angular)))
        self.change(self.linear, self.angular)
