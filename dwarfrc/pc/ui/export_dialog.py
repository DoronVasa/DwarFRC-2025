"""
"Export to PlotJuggler": pick how far back, write a CSV, open its folder.

Not modal, and the export runs on a worker thread: the 50 Hz control tick
must keep running while a long session is written, or the robot's link
watchdog would trip and disable it mid-drive. The kill keys (Space,
Enter) stay application-wide, so they disable from this window too - and
for the same reason none of its buttons take keyboard focus.

The file format and its columns: recording/plotjuggler.py.
"""

import os
import threading
import time

from PySide6.QtCore import QObject, QUrl, Qt, Signal
from PySide6.QtGui import QDesktopServices
from PySide6.QtWidgets import (
    QButtonGroup, QDialog, QHBoxLayout, QLabel, QPushButton, QRadioButton,
    QVBoxLayout
)

import protocol
from recording import plotjuggler as pj

EXPORT_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                          "exports")


def file_name(window_s, wall=None):
    """dwarfrc_2026-10-09_14-32-05_last60s.csv - the wall clock is only in the
    name, to match the file to a video or a note; the data is on the DS clock."""
    stamp = time.strftime("%Y-%m-%d_%H-%M-%S", time.localtime(wall))
    what = "session" if window_s is None else "last%ds" % window_s
    return "dwarfrc_%s_%s.csv" % (stamp, what)


class _Done(QObject):
    finished = Signal(object)         # stats dict, or an Exception


class ExportDialog(QDialog):
    def __init__(self, recorder, log=None, parent=None):
        super().__init__(parent)
        self.recorder = recorder
        self._log = log
        self._busy = False
        self._last_dir = None
        self._done = _Done(self)
        self._done.finished.connect(self._finished)

        self.setWindowTitle("Export to PlotJuggler")
        self.setWindowFlag(Qt.WindowType.WindowStaysOnTopHint, True)

        question = QLabel("What do you want to export?")
        question.setStyleSheet("font-weight:bold;")
        self.choices = QButtonGroup(self)
        layout = QVBoxLayout(self)
        layout.addWidget(question)
        for n, (label, _) in enumerate(pj.WINDOWS):
            radio = QRadioButton(label)
            radio.setFocusPolicy(Qt.FocusPolicy.NoFocus)
            self.choices.addButton(radio, n)
            layout.addWidget(radio)
            if n == 1:
                radio.setChecked(True)         # 60 s: the live plots' span
        self.session_radio = self.choices.button(len(pj.WINDOWS) - 1)

        self.status = QLabel("")
        self.status.setWordWrap(True)
        self.status.setStyleSheet("color:#999; font-size:11px;")
        self.status.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        layout.addWidget(self.status)

        self.export_button = QPushButton("Export")
        self.folder_button = QPushButton("Open folder")
        close = QPushButton("Close")
        for button in (self.export_button, self.folder_button, close):
            button.setFocusPolicy(Qt.FocusPolicy.NoFocus)
            button.setAutoDefault(False)
        self.export_button.clicked.connect(self.export)
        self.folder_button.clicked.connect(self._open_folder)
        close.clicked.connect(self.close)
        row = QHBoxLayout()
        row.addWidget(self.export_button)
        row.addWidget(self.folder_button)
        row.addStretch(1)
        row.addWidget(close)
        layout.addLayout(row)

    def showEvent(self, event):
        self._describe_session()
        super().showEvent(event)

    def _describe_session(self):
        span = self.recorder.span_ms(protocol.pc_now_ms()) / 1000.0
        label = "whole session (%s%s)" % (
            "%d:%02d" % (span // 60, span % 60),
            ", oldest dropped" if self.recorder.trimmed else "")
        self.session_radio.setText(label)
        self.status.setText("Saves to %s" % EXPORT_DIR)

    # ------------------------------------------------------------- export
    def export(self):
        if self._busy:
            return
        label, window_s = pj.WINDOWS[self.choices.checkedId()]
        records, codes = self.recorder.snapshot()
        now = protocol.pc_now_ms()
        os.makedirs(EXPORT_DIR, exist_ok=True)
        path = os.path.join(EXPORT_DIR, file_name(window_s))
        self._busy = True
        self.export_button.setEnabled(False)
        self.status.setText("Exporting %s..." % label)

        def work():
            try:
                result = pj.export(records, codes, now, window_s, path)
            except Exception as e:              # reported, never raised into Qt
                result = e
            self._done.finished.emit(result)

        threading.Thread(target=work, name="plotjuggler-export", daemon=True).start()

    def _finished(self, result):
        self._busy = False
        self.export_button.setEnabled(True)
        if isinstance(result, Exception):
            text = "export failed: %r" % result
            self.status.setText(text)
            self._report("ERROR", text)
            return
        self._last_dir = os.path.dirname(result["path"])
        text = "%s - %d rows, %d columns, %.1f s, %.1f MB" % (
            os.path.basename(result["path"]), result["rows"], result["columns"],
            result["seconds"], result["bytes"] / 1e6)
        self.status.setText("Saved " + text + "\n" + result["path"])
        self._report("INFO", "exported " + text)

    def _open_folder(self):
        folder = self._last_dir or EXPORT_DIR
        os.makedirs(folder, exist_ok=True)
        QDesktopServices.openUrl(QUrl.fromLocalFile(folder))

    def _report(self, level, text):
        if self._log:
            self._log(level, text)
