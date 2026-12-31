"""Non-blocking serial parameter import for the RS485 controller."""
from __future__ import annotations

from PySide6.QtCore import Qt, QTimer
from PySide6.QtWidgets import (
    QAbstractItemView, QDialog, QHeaderView, QHBoxLayout, QLabel,
    QPlainTextEdit, QPushButton, QTableWidget, QTableWidgetItem, QVBoxLayout,
)

import parameter_sync as sync


class ParameterSyncDialog(QDialog):
    def __init__(self, host):
        super().__init__(host)
        self.host = host
        self.plan = None
        self.operation = None
        self.writing = False
        self.timeout = QTimer(self)
        self.timeout.setSingleShot(True)
        self.timeout.timeout.connect(lambda: self.cancel("等待板端应答超时"))
        self.finished.connect(self._closed)
        self.resize(750, 590)
        layout = QVBoxLayout(self)
        layout.addWidget(QLabel("粘贴 motor params active 回显。预览只读取目标板，确认后才写入。"))
        self.source = QPlainTextEdit()
        self.source.setPlaceholderText("OK params active\npole_pairs=5 direction_inverted=1 rs_mohm=75 …")
        layout.addWidget(self.source, 2)
        note = QLabel("保留本板的 CAN ID、编码器电角度零位、Hall 表和偏置、方向。"
                      "极对数、Hall 延迟和堵转兼容参数按文本同步。")
        note.setWordWrap(True)
        layout.addWidget(note)
        self.table = QTableWidget(0, 3)
        self.table.setHorizontalHeaderLabels(["参数名", "目标板当前值", "将写入的值"])
        self.table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.table.horizontalHeader().setSectionResizeMode(0, QHeaderView.ResizeToContents)
        layout.addWidget(self.table, 3)
        self.message = QLabel()
        self.message.setTextFormat(Qt.PlainText)
        self.message.setWordWrap(True)
        self.message.setTextInteractionFlags(Qt.TextSelectableByMouse)
        layout.addWidget(self.message)
        row = QHBoxLayout()
        self.stop_button = QPushButton("停止电机")
        self.preview_button = QPushButton("预览差异")
        self.apply_button = QPushButton("一键配置并保存到 Flash")
        self.close_button = QPushButton("关闭")
        for button in (self.stop_button, self.preview_button, self.apply_button, self.close_button):
            button.setAutoDefault(False)
            row.addWidget(button)
            if button is self.stop_button:
                row.addStretch()
        layout.addLayout(row)
        self.stop_button.clicked.connect(host.stop_motor)
        self.preview_button.clicked.connect(lambda: self._start(False))
        self.apply_button.clicked.connect(lambda: self._start(True))
        self.close_button.clicked.connect(self.reject)
        self.source.textChanged.connect(self._invalidate)
        self._invalidate()

    @property
    def busy(self):
        return self.operation is not None

    def open_for_board(self):
        if self.host.firmware_type != "rs485" or not self.host.serial_port:
            return
        self._invalidate()
        self.setWindowTitle(f"串口一键配置 · {self.host.serial_port.port} · RS485")
        self.open()  # Window-modal, keeping the host's receive timer running.
        self.source.setFocus()

    def _invalidate(self):
        self.plan = None
        self.table.setRowCount(0)
        self.apply_button.setEnabled(False)
        self.preview_button.setEnabled(bool(self.source.toPlainText().strip()))
        self.message.setText("请先停机、关闭功率输出并结束调试和辨识。")

    def _start(self, writing):
        if self.busy or (writing and not self.plan):
            return
        h = self.host
        if h.firmware_type != "rs485" or not h.serial_port or not h.serial_port.is_open:
            self.connection_lost()
            return
        if (h.commissioning_command or h.debug_enabled or h.trace_view.command_pending
                or h.silent_active or h.pending_mode_request or h.dap_view.busy):
            self.message.setText("请先结束调试或辨识，并等待其他操作完成后重试。")
            return
        self.writing = writing
        self.operation = sync.apply(self.plan) if writing else sync.preview(self.source.toPlainText())
        self.plan = None
        if not writing:
            self.table.setRowCount(0)
        self.source.setReadOnly(True)
        self.apply_button.setEnabled(False)
        self.preview_button.setEnabled(False)
        self.close_button.setText("中止并关闭")
        self.on_line(None)

    def on_line(self, line):
        if not self.busy:
            return
        try:
            command = self.operation.send(line)
        except ValueError as exc:
            self.cancel(str(exc))
            return
        except StopIteration as done:
            self._finish()
            if self.writing:
                self._report(str(done.value))
            else:
                self._show_preview(done.value)
            return
        if command is None:
            return
        self.message.setText(f"等待板端应答  ·  {command}")
        if not self.host.send_command(command, syncing=True):
            self.cancel("发送失败")
            return
        self.timeout.start(3000)

    def _show_preview(self, plan):
        self.table.setRowCount(len(plan.changes))
        for row, (name, (old, new)) in enumerate(plan.changes.items()):
            for col, value in enumerate((name, old, new)):
                self.table.setItem(row, col, QTableWidgetItem(str(value)))
        info = f"目标板 CAN ID {plan.current['can_node_id']} · {plan.current['pole_pairs']} 对极"
        if plan.changes:
            self.plan = plan
            self.apply_button.setEnabled(True)
            info += f" · 共 {len(plan.changes)} 项变更。请核对后再写入。"
            if "pole_pairs" in plan.changes:
                old, new = plan.changes["pole_pairs"]
                info += f"\n极对数 {old} → {new}，电角度零位仍为原值。变更后请在运行前重新标定并保存零位。"
            if "stall_speed_rpm" in plan.changes or "stall_time_ms" in plan.changes:
                info += "\n当前固件仅保存堵转兼容字段，不会启用堵转停机保护。"
        else:
            info += " · 无需更新，未写入 Flash。"
        if plan.skipped:
            info += "\n已跳过 " + "、".join(plan.skipped)
        self.message.setText(info)

    def _finish(self):
        self.timeout.stop()
        self.operation = None
        self.source.setReadOnly(False)
        self.preview_button.setEnabled(True)
        self.close_button.setText("关闭")

    def _report(self, text):
        self.message.setText(text)
        self.host.append_console(f"[串口一键配置] {text}\n")

    def cancel(self, reason):
        if self.busy:
            self.operation.close()
            if self.writing:
                reason += "。同步可能未完成，请检查候选差异、活动参数和存储状态。"
        self._finish()
        self._invalidate()
        self._report(reason)

    def connection_lost(self):
        self.cancel("串口已断开或固件类型改变，请关闭窗口并重新连接")
        self.preview_button.setEnabled(False)
        self.stop_button.setEnabled(False)

    def _closed(self):
        if self.busy:
            self.cancel("已中止后续操作")
        self.stop_button.setEnabled(True)
        self._invalidate()
