"""Last known robot and transport state, with explicit missing readings."""

from PyQt6.QtWidgets import QHBoxLayout, QVBoxLayout, QWidget
from ..i18n import Label
from ..theme import MINT, INK, MUTED, RED


class StatusPanelWidget(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 6, 0, 0)
        layout.setSpacing(12)
        for key, title in (
            ("nav", "Navigation"),
            ("mode", "Betriebsart"),
            ("motors", "Antrieb"),
            ("conn", "Verbindung"),
            ("rate", "Datenrate"),
        ):
            row = QHBoxLayout()
            row.addWidget(Label(title))
            row.addStretch()
            value = Label("—")
            setattr(self, key + "_value", value)
            row.addWidget(value)
            layout.addLayout(row)
        layout.addStretch()

    def clear_readings(self):
        for label in (
            self.nav_value,
            self.mode_value,
            self.motors_value,
            self.rate_value,
        ):
            self.field(label, "—", MUTED)

    def field(self, label, value, color=INK):
        if label.source_text != value:
            label.setText(value)
        style = f"font-size:14px;font-weight:600;color:{color};"
        if label.styleSheet() != style:
            label.setStyleSheet(style)

    def update_status(self, nav_state, autonav, motors):
        self.field(self.nav_value, nav_state, RED if nav_state == "BLOCKED" else INK)
        self.field(self.mode_value, "AUTO" if autonav else "MANUAL")
        self.field(
            self.motors_value, "ON" if motors else "OFF", MINT if motors else MUTED
        )

    def update_connection(self, connected, device_name=""):
        self.field(
            self.conn_value,
            device_name if connected else "Disconnected",
            MINT if connected else MUTED,
        )

    def update_rate(self, rate_hz):
        self.field(
            self.rate_value,
            f"{rate_hz:.1f} Hz" if rate_hz else "—",
            MINT if rate_hz else MUTED,
        )
