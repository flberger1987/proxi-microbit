"""Palette, line icons and common surfaces for the desktop dashboard."""

from functools import lru_cache

from PyQt6.QtCore import QSize, Qt
from PyQt6.QtGui import QColor, QIcon, QPainter, QPalette, QPixmap
from PyQt6.QtSvg import QSvgRenderer
from PyQt6.QtWidgets import QFrame, QHBoxLayout, QLabel, QVBoxLayout

from .i18n import Label

CANVAS = "#0b1118"
PANEL = "#121e29"
INK = "#edf4fa"
MUTED = "#98acbf"
MINT = "#5ce2bc"
BLUE = "#78c5ff"
AMBER = "#ffbf73"
RED = "#ff898c"


def dark_palette():
    """Dark base for native Qt surfaces even with a light system appearance."""
    pal = QPalette()
    role = QPalette.ColorRole
    for name, value in {
        role.Window: CANVAS,
        role.WindowText: INK,
        role.Base: CANVAS,
        role.AlternateBase: PANEL,
        role.Text: INK,
        role.PlaceholderText: MUTED,
        role.Button: "#1b2b3a",
        role.ButtonText: INK,
        role.ToolTipBase: PANEL,
        role.ToolTipText: INK,
        role.Light: "#3d5060",
        role.Midlight: "#2a3848",
        role.Mid: "#203342",
        role.Dark: "#0d1822",
        role.Shadow: "#090e14",
        role.Highlight: "#1c5146",
        role.HighlightedText: "#e5fff7",
        role.Link: BLUE,
    }.items():
        pal.setColor(name, QColor(value))
    for name in (role.Text, role.ButtonText, role.WindowText):
        pal.setColor(QPalette.ColorGroup.Disabled, name, QColor("#748797"))
    return pal


# Paths share a 24 x 24 view box. No icon fonts or network resources.
PATHS = {
    "usb": "M12 19V3 M9 6l3-3 3 3 M12 13l6-3V8 M16 6h4v3h-4z M12 16l-6-4v-2 M4 8a2 2 0 1 1 4 0a2 2 0 1 1-4 0 M10 20a2 2 0 1 1 4 0a2 2 0 1 1-4 0",
    "live": "M3 11V4h7v7z M14 8V4h7v4z M3 20v-5h7v5z M14 20v-8h7v8z",
    "radar": "M21 12a9 9 0 1 1-9-9 M17 12a5 5 0 1 1-5-5 M12 12l8-8 M11 12a1 1 0 1 0 2 0a1 1 0 1 0-2 0",
    "dance": "M9 17V6l11-3v12 M9 10l11-3 M9 17a3.3 2.8 0 1 1-6.6 0a3.3 2.8 0 1 1 6.6 0 M20 15a3.3 2.8 0 1 1-6.6 0a3.3 2.8 0 1 1 6.6 0",
    "sound": "M3 10v4 M7.5 6v12 M12 3v18 M16.5 7v10 M21 10v4",
    "lab": "M9 3h6 M10 3v6L4 18q-1 3 2 3h12q3 0 2-3l-6-9V3 M8 14h8",
    "log": "M5 3h10l4 4v14H5z M14 3v6h5 M9 13h6 M9 17h4",
    "spectrum": "M3 20V4 M3 20h18 M7 16v-5 M11 16V4 M15 16V8 M19 16v-2",
    "system": "M2 12h5l3-9 4 18 3-9h5",
    "input": "M8 6h8c3 0 4 3 5.5 10 1 4-2 5-5 1l-1-1H8.5l-1 1c-3 4-6 3-5-1C4 9 5 6 8 6z M6 11h4 M8 9v4 M15 12h.2 M18 10h.2",
    "ir": "M12 17v4 M7 21h10 M9 12a3 3 0 1 0 6 0a3 3 0 1 0-6 0 M6 7q-4 5 0 10 M18 7q4 5 0 10 M3 4q-6 8 0 16 M21 4q6 8 0 16",
    "compass": "M21 12a9 9 0 1 1-18 0a9 9 0 1 1 18 0 M16.5 7.5l-3 6-6 3 3-6z",
    "pid": "M3 5h4m4 0h10 M3 12h11m4 0h3 M3 19h4m4 0h10 M7 3h4v4H7z M14 10h4v4h-4z M7 17h4v4H7z",
    "ble": "M5 6l12 11-5 5V2l5 5L5 18",
    "language": "M21 12a9 9 0 1 1-18 0a9 9 0 1 1 18 0 M3 12h18 M12 3q-8 9 0 18q8-9 0-18",
    "drive": "M4 13V9h3l2-3h7v3h3v7h-3l-1 2H9l-3-5z M2 9v6 M22 10v5 M10 3h5",
    "level": "M2 12h20 M12 6V3 M12 21v-3 M6 8l12 8",
    "wave": "M3 18l5-6 4 3 8-10 M14 5h6v6",
    "chip": "M5 5h14v14H5z M9 9h6v6H9z M9 5V2 M15 5V2 M9 22v-3 M15 22v-3 M2 9h3 M2 15h3 M19 9h3 M19 15h3",
    "record": "M19 12a7 7 0 1 1-14 0a7 7 0 1 1 14 0",
    "stop": "M6 6h12v12H6z",
    "arrow": "M5 12h14 M13 6l6 6-6 6",
    "left": "M19 12H5 M11 6l-6 6 6 6",
}


@lru_cache(maxsize=100)
def icon(key, color=MUTED):
    body = f'<path d="{PATHS[key]}" stroke="{color}" stroke-width="1.8" stroke-linecap="round" stroke-linejoin="round" fill="none"/>'
    return svg_icon(body)


def svg_icon(body):
    svg = QSvgRenderer(
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 24 24">{body}</svg>'.encode()
    )
    pix = QPixmap(96, 96)
    pix.fill(Qt.GlobalColor.transparent)
    paint = QPainter(pix)
    svg.render(paint)
    paint.end()
    return QIcon(pix)


def symbol(key, color=MINT, size=17):
    marker = QLabel()
    marker.setFixedSize(size, size)
    marker.setScaledContents(True)
    marker.setPixmap(icon(key, color).pixmap(QSize(size * 3, size * 3)))
    return marker


class Card(QFrame):
    def __init__(self, title, glyph, parent=None):
        super().__init__(parent)
        self.setObjectName("card")
        self.body = QVBoxLayout(self)
        self.body.setContentsMargins(17, 14, 17, 14)
        self.body.setSpacing(9)
        self.head = QHBoxLayout()
        self.head.setSpacing(8)
        self.head.addWidget(symbol(glyph))
        self.title = Label(title)
        self.title.setObjectName("cardTitle")
        self.head.addWidget(self.title)
        self.head.addStretch()
        self.body.addLayout(self.head)

    def note(self, text):
        label = Label(text)
        label.setObjectName("subtle")
        label.setWordWrap(True)
        self.body.addWidget(label)
        return label


STYLE = """
QMainWindow, QWidget#pageViewport, QWidget#pages, QWidget#shell, QWidget#workspace, QScrollArea {background:#0b1118;}
QWidget {font-size:13px;color:#c5d3e2;}
QLabel {background:transparent;}
QFrame#rail {background:#101a24;border:0;border-right:1px solid #20303e;}
QFrame#card, QFrame#surface {background:#121e29;border:1px solid #223343;border-radius:13px;}
QFrame#card QLabel#cardTitle {font-size:14px;font-weight:600;color:#edf4fa;}
QLabel#subtle {color:#98acbf;font-size:12px;}
QLabel#pageTitle {font-size:24px;color:#f1f6fc;font-weight:700;}
QLabel#wordmark {font-size:23px;font-weight:700;color:#edf4fa;letter-spacing:-0.7px;}
QLabel#section {color:#8399ad;font-size:10px;font-weight:700;letter-spacing:1.2px;padding:0 10px;}
QPushButton, QComboBox, QSpinBox, QDoubleSpinBox, QLineEdit {
 background:#1b2b3a;color:#dbe8f3;border:1px solid #304658;border-radius:7px;
 font-size:13px;padding:7px 11px;}
QPushButton {font-weight:500;}
QPushButton:hover, QComboBox:hover {background:#253d50;border-color:#446378;}
QPushButton:pressed {background:#0d1924;}
QPushButton:checked {background:#163b36;color:#74eaca;border-color:#367861;}
QPushButton[primary="true"] {background:#5ce2bc;color:#0c2721;font-weight:600;border-color:#5ce2bc;}
QPushButton[primary="true"]:hover {background:#89f1d5;}
QPushButton:disabled,QPushButton[primary="true"]:disabled,QComboBox:disabled,QSpinBox:disabled,QDoubleSpinBox:disabled {
 color:#748797;background:#15222e;border-color:#243340;}
QPushButton:focus,QComboBox:focus,QDoubleSpinBox:focus,QSpinBox:focus,QLineEdit:focus {border:1px solid #6ccdf5;}
QComboBox {padding-right:17px;combobox-popup:0;}
QMenu, QListView, QAbstractItemView, QAbstractScrollArea::corner {
 background:#152432; color:#e4edf4; selection-background-color:#1d4b46;selection-color:#e8fffa;}
QMenu::item:selected, QListView::item:selected {background:#1d4b46;color:#e8fffa;}
QMenu::item, QListView::item {padding:5px 9px;}
QAbstractSpinBox QLineEdit {background:transparent;color:#e6f4fb;padding:0;border:0;}
QComboBox QAbstractItemView {background:#182635;color:#e3edf6;selection-background-color:#1d4b46;selection-color:#e8fffa;}
QPushButton#nav {text-align:left;padding:0 9px;border:1px solid transparent;
 border-radius:7px;background:transparent;color:#aabed0;font-size:13px;}
QPushButton#nav:hover {color:#eff9ff;background:#1a2936;}
QPushButton#nav:checked {background:#153831;color:#72ebca;font-weight:600;}
QPushButton#nav:disabled {background:transparent;color:#66798b;}
QPushButton#nav:focus {border-color:#4c6578;}
QPushButton#capture {padding:6px 13px;font-size:13px;font-weight:600;}
QPushButton#capture:checked {background:#502634;color:#ffabb2;border-color:#974759;}
QPushButton#quiet {padding:3px 9px;font-size:12px;border-radius:6px;}
QGroupBox {background:#121e29;border:1px solid #203143;border-radius:10px; margin-top:16px;padding-top:10px;}
QGroupBox::title {subcontrol-origin:margin;left:8px;color:#c5dae9;font-size:13px;font-weight:600;}
QTabWidget::pane {border:0;background:transparent;}
QTabBar::tab {padding:8px 14px;background:#141f2b;color:#a6bdce;border-radius:6px;margin-right:4px;}
QTabBar::tab:selected {background:#163b36;color:#77e9c8;}
QTabBar::tab:disabled {color:#6e8295;}
QScrollArea {border:0;}
QScrollBar:vertical {width:9px;background:transparent;} QScrollBar:horizontal {height:9px;background:transparent;}
QScrollBar::handle {background:#425569;border-radius:4px;min-width:28px;min-height:28px;}
QScrollBar::add-line,QScrollBar::sub-line {height:0;width:0;}
QScrollBar::add-page,QScrollBar::sub-page {background:transparent;}
QCheckBox {spacing:7px;font-size:13px;color:#b1c8da;}
QCheckBox::indicator {width:14px;height:14px;border:1px solid #577287;border-radius:4px;background:#0e1924;}
QCheckBox::indicator:checked {background:#62dbb6;border:2px solid #397362;}
QStatusBar {background:#0b1118;color:#8aa2b8;border-top:1px solid #1b2a37;font-size:12px;padding:2px 8px;}
QStatusBar::item {border:0;} QToolTip {color:#eff5fb;background:#203648;border:1px solid #416079;padding:6px;}
"""
