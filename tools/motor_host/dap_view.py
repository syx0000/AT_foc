"""CMSIS-DAP firmware page for MotorHost."""
from __future__ import annotations

from pathlib import Path
from PySide6.QtCore import QThread, Signal, QSettings
from PySide6.QtWidgets import (
    QComboBox, QFileDialog, QFormLayout, QHBoxLayout, QLabel, QLineEdit,
    QMessageBox, QPlainTextEdit, QProgressBar, QPushButton, QVBoxLayout, QWidget,
)

import dap_flash


class DapJob(QThread):
    message = Signal(str)
    progress = Signal(int)
    detected = Signal(list)

    def __init__(self, args=None):
        super().__init__()
        self.args = args
        self.succeeded = False

    def run(self):
        try:
            if self.args is None:
                found = [(p.description, p.unique_id) for p in dap_flash.probes()]
                self.detected.emit(found)
                self.message.emit(f"找到 {len(found)} 个 CMSIS-DAP 探针" if found else
                                  "未发现 CMSIS-DAP，请检查 USB 连接和驱动")
            else:
                dap_flash.flash(*self.args, self.message.emit, self.progress.emit)
                self.succeeded = True
                self.message.emit("烧录成功，读回校验通过，已复位。")
        except Exception as exc:
            self.message.emit(f"操作失败：{exc or type(exc).__name__}")


class DapView(QWidget):
    def __init__(self, host):
        super().__init__(host)
        self.host = host
        self.job = None
        self.settings = QSettings("AT_foc_hall", "MotorHost")
        layout = QVBoxLayout(self)
        layout.addWidget(QLabel("AT32F456CEU7   ·   512 KB Flash   ·   CMSIS-DAP / SWD"))
        layout.addWidget(QLabel("请先停止电机并关闭功率输出，接好 SWDIO、SWCLK、GND 和目标板参考电压。"))
        self.controls = QWidget()
        form = QFormLayout(self.controls)
        layout.addWidget(self.controls)
        self.probe = QComboBox()
        self.probe.setPlaceholderText("请刷新探针")
        refresh = QPushButton("刷新探针")
        refresh.clicked.connect(self.scan)
        row = QHBoxLayout()
        row.addWidget(self.probe, 1)
        row.addWidget(refresh)
        form.addRow("探针", row)
        self.speed = QComboBox()
        for hz in dap_flash.SWD_CLOCKS_HZ:
            self.speed.addItem(dap_flash.clock_label(hz), hz)
        self.speed.setCurrentIndex(self.speed.findData(10_000_000))
        form.addRow("SWD 时钟", self.speed)
        self.path = QLineEdit(self.settings.value("dap/hex", ""))
        self.path.setPlaceholderText("选择 Intel HEX 固件")
        browse = QPushButton("选择 HEX…")
        browse.clicked.connect(self.browse)
        row = QHBoxLayout()
        row.addWidget(self.path, 1)
        row.addWidget(browse)
        form.addRow("固件", row)
        start = QPushButton("烧录并校验")
        start.setToolTip("可保持串口连接。烧录期间暂停发送串口命令，校验通过后复位运行。")
        start.clicked.connect(self.start)
        form.addRow("", start)
        self.progress = QProgressBar()
        self.progress.setValue(0)
        layout.addWidget(self.progress)
        self.log = QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(500)
        layout.addWidget(self.log, 1)

    @property
    def busy(self):
        return self.job is not None

    def showEvent(self, event):
        super().showEvent(event)
        if not self.busy and not self.probe.count():
            self.scan()

    def browse(self):
        path, _ = QFileDialog.getOpenFileName(self, "选择固件", self.path.text(), "Intel HEX (*.hex)")
        if path:
            self.path.setText(path)
            self.settings.setValue("dap/hex", path)

    def scan(self):
        if self.busy:
            return
        self.probe.clear()
        self.launch(DapJob())

    def populate(self, found):
        for name, uid in found:
            self.probe.addItem(f"{name}  ·  {uid}", uid)
        self.probe.setCurrentIndex(0 if len(found) == 1 else -1)
        if len(found) != 1:
            self.probe.setPlaceholderText("请选择探针" if found else "请刷新探针")

    def _can_program(self):
        if self.busy:
            return False
        if not self.probe.currentData():
            QMessageBox.warning(self, "DAP 烧录", "请先刷新并选择探针。")
            return False
        if self.host.commissioning_command or self.host.sync_dialog.busy:
            QMessageBox.warning(self, "DAP 烧录", "请先结束辨识或参数同步。")
            return False
        if self.host.pending_mode_request or any(self.host.mode_started.values()):
            QMessageBox.warning(self, "DAP 烧录", "请先停止电机并等待停机确认。")
            return False
        return True

    def start(self):
        if not self._can_program():
            return
        try:
            path = Path(self.path.text().strip()).resolve()
            segments = dap_flash.read_hex(path)
        except Exception as exc:
            QMessageBox.warning(self, "HEX 检查失败", str(exc))
            return
        size = sum(len(data) for _, data in segments)
        end = segments[-1][0] + len(segments[-1][1]) - 1
        info = (f"{path}\n{self.probe.currentText()} · SWD {self.speed.currentText()}\nAT32F456CEU7 · {size:,} 字节\n"
                f"0x{segments[0][0]:08X} – 0x{end:08X}")
        choice = QMessageBox.question(self, "确认烧录并校验", info +
            "\n\n请确认芯片型号正确、电机已停止且功率输出已关闭。\n"
            "写入可能覆盖引导程序或参数。校验通过后将复位运行。继续吗？",
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
        # Serial replies can update the motor state while the dialog is open.
        if choice == QMessageBox.Yes and self._can_program():
            self.log.appendPlainText(f"烧录并校验\n{info}")
            self.launch(DapJob((self.probe.currentData(), self.speed.currentData(), segments)))

    def launch(self, job):
        self.job = job
        self.controls.setEnabled(False)
        if job.args is not None:
            self.host.begin_dap_programming()
        self.progress.setValue(0)
        job.message.connect(self.log.appendPlainText)
        job.detected.connect(self.populate)
        job.progress.connect(self.progress.setValue)
        job.finished.connect(self.finish)
        job.start()

    def finish(self):
        job = self.job
        self.job = None
        self.controls.setEnabled(True)
        if job.args is not None:
            self.host.end_dap_programming(job.succeeded)
        job.deleteLater()
