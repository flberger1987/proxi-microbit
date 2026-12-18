"""Body tilt from the filtered IMU."""

from .readings import SignedReadings


class OrientationWidget(SignedReadings):
    def __init__(self, parent=None):
        super().__init__(("Roll", "Pitch"), "°", 90, parent)
        self.roll = self.pitch = 0

    def update_orientation(self, roll, pitch):
        self.roll, self.pitch = roll, pitch
        self.change(roll, pitch)
