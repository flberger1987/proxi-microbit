"""Navigation by task, with one persistent page instance per tool."""

from PyQt6.QtCore import Qt, QSize
from PyQt6.QtGui import QKeySequence
from PyQt6.QtWidgets import (
    QFrame,
    QHBoxLayout,
    QLabel,
    QScrollArea,
    QSizePolicy,
    QVBoxLayout,
    QWidget,
)

from display_text import LANGUAGES
from .i18n import Button, Combo, Label, Tabs, tooltip, tr
from .theme import MINT, MUTED, dark_palette, icon, svg_icon, symbol


class Pages(Tabs):
    """Keep the original page API, including keyboard actions and hide events."""

    rail = None

    def minimumSizeHint(self):
        item = self.currentWidget()
        return (
            item.minimumSizeHint().expandedTo(item.minimumSize())
            if item
            else QSize(0, 0)
        )

    def sizeHint(self):
        return self.minimumSizeHint()

    def setTabEnabled(self, index, enabled):
        super().setTabEnabled(index, enabled)
        if self.rail:
            self.rail.sync()


class Rail(QFrame):
    def __init__(self, win):
        super().__init__()
        self.win = win
        self.setObjectName("rail")
        root = QVBoxLayout(self)
        root.setContentsMargins(11, 12, 11, 12)
        root.setSpacing(3)
        brand = QHBoxLayout()
        brand.setContentsMargins(8, 3, 0, 7)
        brand.setSpacing(9)
        logo = QLabel()
        logo.setFixedSize(32, 32)
        logo.setScaledContents(True)
        logo.setPixmap(
            svg_icon("""
            <rect x="0" y="0" width="24" height="24" rx="8" fill="#5ce2bc"/>
            <g stroke="#0a2b28" stroke-width="1.6" fill="none" stroke-linecap="round">
              <path d="M7 8L5.5 5M17 8l1.5-3 M6 13H3.5M18 13h2.5 M7 17l-2 2M17 17l2 2"/>
              <rect x="5.5" y="7.5" width="13" height="10" rx="4" fill="#0a2b28"/>
              <path stroke="#7cf9d2" stroke-width="2" d="M9.5 11.6v1.7 M14.5 11.6v1.7"/>
            </g>""").pixmap(96, 96)
        )
        brand.addWidget(logo)
        self.wordmark = Label("Proxi")
        self.wordmark.setObjectName("wordmark")
        brand.addWidget(self.wordmark)
        brand.addStretch()
        root.addLayout(brand)
        self.items = {}
        self.sections = []
        self.compact = None
        self.stack = win.tab_widget
        self.stack.rail = self
        self.section(root, "BEDIENUNG")
        self.add(root, win.overview, "Übersicht", "live", 1)
        self.add(root, win.radar, "Radar", "radar", 2)
        self.add(root, win.sounds, "Klang", "sound", 3)
        self.add(root, win.dance, "Tanz", "dance", 4)
        self.virtual_slot = QVBoxLayout()
        root.addLayout(self.virtual_slot)
        self.section(root, "ANALYSE")
        self.add(root, win.log_analysis, "Aufnahmen", "log")
        self.add(root, win.spectrum, "Magnet-FFT", "spectrum")
        self.add(root, win.system_page, "System", "system")
        self.section(root, "EINSTELLUNGEN")
        self.add(root, win.links, "Eingabegeräte", "input")
        self.add(root, win.ir_probe, "Infrarot", "ir")
        self.add(root, win.magnetometer, "Magnetometer", "compass")
        self.add(root, win.control_page, "Kursregler", "pid")
        win.bluetooth_button = Button("Bluetooth")
        self.style_button(win.bluetooth_button, "ble")
        win.bluetooth_button.setEnabled(False)
        root.addWidget(win.bluetooth_button)
        win.usb_button = Button("USB-Installation")
        self.style_button(win.usb_button,"usb")
        win.usb_button.setEnabled(False)
        root.addWidget(win.usb_button)
        root.addStretch(1)
        locale_row = self.locale_row = QHBoxLayout()
        locale_row.setContentsMargins(8, 4, 6, 0)
        self.globe = symbol("language", MUTED, 18)
        locale_row.addWidget(self.globe)
        win.language_combo = Combo()
        win.language_combo.setObjectName("languageSelector")
        win.language_combo.view().setMinimumWidth(112)
        for code, name in LANGUAGES.items():
            win.language_combo.addItem(name, code)
        win.language_combo.setCurrentIndex(win.language_combo.findData(win.language))
        win.language_combo.currentIndexChanged.connect(
            lambda: win.set_language(win.language_combo.currentData())
        )
        locale_row.addWidget(win.language_combo, 1)
        root.addLayout(locale_row)
        self.stack.currentChanged.connect(self.changed)
        self.adapt(win.width() < 1160, win.height() < 780)
        self.changed()

    def section(self, layout, title):
        label = Label(title)
        label.setObjectName("section")
        label.setAlignment(Qt.AlignmentFlag.AlignBottom)
        label.setFixedHeight(29)
        self.sections.append(label)
        layout.addWidget(label)

    def style_button(self, button, glyph):
        button.setObjectName("nav")
        button.setFixedHeight(36)
        button.setIconSize(QSize(18, 18))
        button.setIcon(icon(glyph))
        button.setCursor(Qt.CursorShape.PointingHandCursor)
        button.setFocusPolicy(Qt.FocusPolicy.StrongFocus)
        button.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Fixed)

    def add(self, layout, page, title, glyph, shortcut=None):
        b = Button()
        self.style_button(b, glyph)
        b.setCheckable(True)
        self.items[page] = b, title, glyph
        b.clicked.connect(lambda: self.activate(page))
        if shortcut:
            b.setShortcut(QKeySequence(f"Ctrl+{shortcut}"))
        layout.addWidget(b)
        return b

    def add_virtual(self, page):
        b = self.add(self.virtual_slot, page, "Testfeld", "lab")
        b.setFixedHeight(next(iter(self.items.values()))[0].height())
        self.sync()

    def activate(self, page):
        self.stack.setCurrentWidget(page)
        self.sync()

    def changed(self, *_):
        self.stack.updateGeometry()
        self.win.page_scroll.verticalScrollBar().setValue(0)
        self.win.page_scroll.horizontalScrollBar().setValue(0)
        self.sync()

    def adapt(self, compact, short):
        if self.compact == (compact, short):
            return
        self.compact = (compact, short)
        self.setFixedWidth(76 if compact else 192)
        self.wordmark.setVisible(not compact)
        self.globe.setVisible(not compact)
        self.locale_row.setContentsMargins(*((0, 4, 0, 0) if compact else (8, 4, 6, 0)))
        box = self.win.language_combo
        box.setStyleSheet(
            "padding:4px 0;border:0;background:transparent;" if compact else ""
        )
        box.setMinimumContentsLength(2)
        box.setSizeAdjustPolicy(
            Combo.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon
        )
        for i in range(box.count()):
            value = box.itemData(i)
            box.setItemData(
                i, value.upper() if compact else LANGUAGES[value], box.SOURCE
            )
        box.retranslate()
        for label in self.sections:
            label.setFixedHeight(10 if compact else 21 if short else 29)
        for b in [self.win.bluetooth_button,self.win.usb_button] + [
            entry[0] for entry in self.items.values()
        ]:
            b.setFixedHeight(30 if short else 35)
        self.sync()

    def sync(self):
        if self.compact is None:
            return
        compact = self.compact[0]
        for label, name in zip(
            self.sections, ("BEDIENUNG", "ANALYSE", "EINSTELLUNGEN")
        ):
            label.setText("" if compact else name)
        for page, (b, title, glyph) in self.items.items():
            active = page is self.stack.currentWidget()
            b.setChecked(active)
            b.setEnabled(self.stack.isTabEnabled(self.stack.indexOf(page)))
            b.setIcon(icon(glyph, MINT if active else MUTED))
            self.caption(b, title)
            if active:
                self.win.page_title.setText(title)
        self.caption(self.win.bluetooth_button, "Bluetooth")
        self.caption(self.win.usb_button,"USB-Installation")

    def caption(self, b, title):
        # Preserve keyboard shortcuts when Qt changes the displayed button text.
        shortcut = b.shortcut()
        b.setText("" if self.compact[0] else "  " + tr(self.win, title))
        if not shortcut.isEmpty():
            b.setShortcut(shortcut)
        b.setAccessibleName(tr(self.win, title))
        tooltip(b, title)


def build_shell(win):
    shell = QWidget()
    shell.setObjectName("shell")
    win.setCentralWidget(shell)
    root = QHBoxLayout(shell)
    root.setContentsMargins(0, 0, 0, 0)
    root.setSpacing(0)
    space = QWidget()
    space.setObjectName("workspace")
    win.workspace = QVBoxLayout(space)
    win.workspace.setContentsMargins(20, 12, 20, 12)
    win.workspace.setSpacing(12)
    head = QHBoxLayout()
    head.setSpacing(12)
    head.setContentsMargins(0, 0, 0, 0)
    win.page_title = Label()
    win.page_title.setObjectName("pageTitle")
    win.page_title.setMinimumHeight(40)
    head.addWidget(win.page_title)
    head.addStretch()
    win.record_label = Label()
    win.record_label.setSizePolicy(
        QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred
    )
    win.record_label.setMaximumWidth(195)
    win.record_label.setAlignment(
        Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter
    )
    head.addWidget(win.record_label, 1)
    win.conn_label = Label("Disconnected")
    win.conn_label.setObjectName("connection")
    win.conn_label.setStyleSheet("color:#a2b3c5;")
    head.addWidget(win.conn_label)
    win.rate_label = Label("— Hz")
    win.rate_label.setAlignment(Qt.AlignmentFlag.AlignCenter)
    head.addWidget(win.rate_label)
    win.record_button = Button("Aufnehmen")
    win.record_button.setIcon(icon("record", "#ff898c"))
    win.record_button.setIconSize(QSize(15, 15))
    win.record_button.setObjectName("capture")
    win.record_button.setCheckable(True)
    win.record_button.clicked.connect(win._on_record_toggle)
    tooltip(win.record_button, "Live-Telemetrie als CSV auf dem Mac speichern")
    head.addWidget(win.record_button)
    win.workspace.addLayout(head)
    win.page_scroll = QScrollArea()
    win.page_scroll.setWidgetResizable(True)
    win.page_scroll.viewport().setObjectName("pageViewport")
    win.page_scroll.viewport().setPalette(dark_palette())
    win.tab_widget.setObjectName("pages")
    win.page_scroll.setWidget(win.tab_widget)
    # setWidget enables an opaque background even on a transparent tab pane.
    win.tab_widget.setAutoFillBackground(False)
    win.page_scroll.setFrameShape(QFrame.Shape.NoFrame)
    win.workspace.addWidget(win.page_scroll, 1)
    win.tab_widget.tabBar().hide()
    win.tab_widget.setDocumentMode(True)
    win.rail = Rail(win)
    root.addWidget(win.rail)
    root.addWidget(space, 1)
