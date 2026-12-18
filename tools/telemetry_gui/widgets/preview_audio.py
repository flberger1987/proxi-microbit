"""Local WAV preview with the same Qt audio backend as the dance recordings."""

from PyQt6.QtCore import QUrl, pyqtSignal
from PyQt6.QtMultimedia import QAudioOutput, QMediaPlayer


class PreviewAudio(QMediaPlayer):
    started = pyqtSignal()
    finished = pyqtSignal()

    def __init__(self, parent):
        super().__init__(parent)
        self.output = QAudioOutput(self)
        self.setAudioOutput(self.output)
        self.playbackStateChanged.connect(self._state)

    def start(self, path):
        self.setSource(QUrl.fromLocalFile(str(path.resolve())))
        self.play()

    def active(self):
        return self.playbackState() != self.PlaybackState.StoppedState

    def _state(self, state):
        if state == self.PlaybackState.PlayingState:
            self.started.emit()
        elif state == self.PlaybackState.StoppedState:
            self.finished.emit()

    def release(self):
        self.stop()
        self.setSource(QUrl())
