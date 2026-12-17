"""Text bindings for Qt. Language changes never recreate tabs or touch BLE."""

from time import monotonic

import pyqtgraph as pg
from display_text import render
from PyQt6.QtCore import QSignalBlocker, Qt
from PyQt6.QtWidgets import (
    QCheckBox,
    QComboBox,
    QGroupBox,
    QLabel,
    QPushButton,
    QStatusBar,
    QTabWidget,
    QWidget,
)


def tr(widget, source):
    return render(source, getattr(widget.window(), "language", "de"))


def refresh(root):
    """Redraw text in place, keeping selections, input focus and running jobs."""
    for child in root.findChildren(QWidget):
        if isinstance(child, Localized):
            child.retranslate()
        if hasattr(child, "_source_tip"):
            child.setToolTip(tr(child, child._source_tip))
        child.update()


def tooltip(widget, source):
    """Update a tooltip without losing its template or a subsequently changed path."""
    widget._source_tip = source
    widget.setToolTip(tr(widget, source))


class Localized:
    def retranslate(self):
        raise NotImplementedError


class TextControl(Localized):
    def __init__(self, text="", *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.setText(text)

    def setText(self, text):
        self.source_text = text
        super().setText(tr(self, text))

    def retranslate(self):
        self.setText(self.source_text)


class Label(TextControl, QLabel):
    def retranslate(self):
        picture = self.pixmap()
        if picture is None or picture.isNull():
            super().retranslate()

    def clear(self):
        self.source_text = ""
        super().clear()


class Button(TextControl, QPushButton):
    pass


class CheckBox(TextControl, QCheckBox):
    pass


class Group(Localized, QGroupBox):
    def __init__(self, title, *args):
        self.source_title = title
        super().__init__(title, *args)

    def retranslate(self):
        self.setTitle(tr(self, self.source_title))


class Combo(Localized, QComboBox):
    """Retain item data and block signals that normally trigger device actions."""

    SOURCE = Qt.ItemDataRole.UserRole + 1

    def addItem(self, text, userData=None):
        super().addItem(tr(self, text), userData)
        self.setItemData(self.count() - 1, text, self.SOURCE)

    def addItems(self, items):
        for text in items:
            self.addItem(text)

    def source(self):
        return self.currentData(self.SOURCE)

    def retranslate(self):
        with QSignalBlocker(self):
            for i in range(self.count()):
                self.setItemText(i, tr(self, self.itemData(i, self.SOURCE)))


class Tabs(Localized, QTabWidget):
    def insertTab(self, index, page, title):
        page._source_tab = title
        return super().insertTab(index, page, tr(self, title))

    def addTab(self, page, title):
        return self.insertTab(self.count(), page, title)

    def setTabText(self, index, title):
        self.widget(index)._source_tab = title
        super().setTabText(index, tr(self, title))

    def retranslate(self):
        with QSignalBlocker(self):
            for i in range(self.count()):
                self.setTabText(i, self.widget(i)._source_tab)


class StatusBar(Localized, QStatusBar):
    def showMessage(self, message, timeout=0):
        self.source_message = message
        self.expires = monotonic() + timeout / 1000 if timeout else None
        super().showMessage(tr(self, message), timeout)

    def retranslate(self):
        if self.currentMessage() and hasattr(self, "source_message"):
            remaining = (
                max(1, round(1000 * (self.expires - monotonic())))
                if self.expires
                else 0
            )
            super().showMessage(tr(self, self.source_message), remaining)


class Plot(Localized, pg.PlotWidget):
    """Translate axes, titles and legends without discarding plot data or zoom."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self._axes = {}
        self._title = None
        self._curves = []

    def setLabel(self, axis, text, **kwargs):
        self._axes[axis] = text, kwargs
        self.plotItem.setLabel(axis, tr(self, text), **kwargs)

    def setTitle(self, text, **kwargs):
        self._title = text, kwargs
        self.plotItem.setTitle(tr(self, text), **kwargs)

    def plot(self, *args, name=None, **kwargs):
        curve = self.plotItem.plot(
            *args, name=tr(self, name) if name else None, **kwargs
        )
        if name:
            self._curves.append((curve, name))
        return curve

    def retranslate(self):
        for axis, (text, style) in self._axes.items():
            self.setLabel(axis, text, **style)
        if self._title:
            self.setTitle(self._title[0], **self._title[1])
        for curve, name in self._curves:
            label = (
                self.plotItem.legend.getLabel(curve) if self.plotItem.legend else None
            )
            if label is not None:
                label.setText(tr(self, name))
