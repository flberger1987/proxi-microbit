"""Desktop entry point. Merely launching the app does not touch hardware."""

from PyQt6.QtCore import QLocale
from PyQt6.QtWidgets import QDialog, QVBoxLayout, QHBoxLayout
from display_text import LANGUAGES
from .theme import STYLE, dark_palette, icon
from .i18n import Button, Combo, Label, refresh


class Welcome(QDialog):
    def __init__(self, settings):
        super().__init__()
        self.settings = settings
        self.language = settings.value(
            "language",
            "de" if QLocale.system().language() == QLocale.Language.German else "en",
        )
        self.choice = None
        self.setPalette(dark_palette())
        self.setStyleSheet(
            STYLE
            + "QDialog {background:#0b1118;} QPushButton {text-align:left;padding:14px;font-weight:600;}"
        )
        self.setWindowTitle("Proxi")
        self.setMinimumWidth(425)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(25, 24, 25, 24)
        layout.setSpacing(12)
        top = QHBoxLayout()
        title = Label("Proxi")
        title.setObjectName("wordmark")
        top.addWidget(title)
        top.addStretch()
        language = Combo()
        for code, name in LANGUAGES.items():
            language.addItem(name, code)
        language.setCurrentIndex(max(0, language.findData(self.language)))
        language.currentIndexChanged.connect(
            lambda: self.switch(language.currentData())
        )
        top.addWidget(language)
        layout.addLayout(top)
        layout.addWidget(Label("Wie möchtest du starten?"))
        for key, glyph, caption in (
            ("virtual", "lab", "Virtuellen Proxi ausprobieren"),
            ("usb", "usb", "micro:bit über USB einrichten"),
            ("ble", "ble", "Über Bluetooth verbinden"),
        ):
            button = Button(caption)
            button.setIcon(icon(glyph, "#143b34" if key == "virtual" else "#5ce2bc"))
            button.setProperty("primary", key == "virtual")
            button.clicked.connect(lambda _, v=key: self.select(v))
            layout.addWidget(button)
        refresh(self)

    def switch(self, code):
        self.language = code
        refresh(self)

    def select(self, choice):
        self.settings.setValue("language", self.language)
        self.choice = choice
        self.accept()
