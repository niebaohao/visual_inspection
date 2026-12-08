#!/usr/bin/env python3
"""Run the saved serial-log decoder from a separate Qt window with rich offline analysis."""
import argparse
import codecs
from importlib.util import find_spec
import json
from pathlib import Path
import sys
import tempfile


def _recent_bins(limit=25):
    roots = [Path.cwd() / 'records' / 'serial', Path(__file__).resolve().parents[1] / 'records' / 'serial']
    seen = set()
    items = []
    for root in roots:
        if not root.is_dir():
            continue
        for p in root.rglob('*.bin'):
            rp = p.resolve()
            if rp in seen:
                continue
            seen.add(rp)
            try:
                st = rp.stat()
                items.append((st.st_mtime_ns, rp, st.st_size))
            except OSError:
                pass
    items.sort(key=lambda x: x[0], reverse=True)
    return items[:limit]


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('log', nargs='?', type=Path, help='Optional .bin file to select on startup')
    args = parser.parse_args(argv)
    try:
        from pyqtgraph.Qt import QtCore, QtGui, QtWidgets as Qt
    except ImportError as error:
        parser.exit(1, f'{error}\nOrin: sudo apt install python3-pyqt5 python3-pyqtgraph\n')

    class PlotPreview(Qt.QLabel):
        def __init__(self, placeholder='解码完成后显示图表'):
            super().__init__(placeholder)
            self.placeholder = placeholder
            self.setAlignment(QtCore.Qt.AlignCenter)
            self.setMinimumSize(270, 190)
            self.setSizePolicy(Qt.QSizePolicy.Ignored, Qt.QSizePolicy.Ignored)
            self.source = QtGui.QPixmap()

        def load(self, path=None):
            self.source = QtGui.QPixmap(str(path)) if path else QtGui.QPixmap()
            self.refresh()

        def refresh(self):
            if self.source.isNull():
                self.setText(self.placeholder)
            else:
                self.setPixmap(self.source.scaled(self.size(), QtCore.Qt.KeepAspectRatio,
                                                  QtCore.Qt.SmoothTransformation))

        def resizeEvent(self, event):
            super().resizeEvent(event)
            self.refresh()

    class DecodeDialog(Qt.QDialog):
        def __init__(self, log):
            super().__init__()
            self.setWindowTitle('Serval · 离线记录保存与深度解算台')
            self.resize(1120, 680)
            self.output_dir = None
            self.process = QtCore.QProcess(self)
            self.process.setProcessChannelMode(QtCore.QProcess.MergedChannels)
            self.process.readyReadStandardOutput.connect(self.read_output)
            self.process.finished.connect(self.finished)
            self.process.errorOccurred.connect(self.process_error)
            self.text_decoder = None

            layout = Qt.QVBoxLayout(self)
            layout.setContentsMargins(16, 14, 16, 14)

            recent_row = Qt.QHBoxLayout()
            recent_row.addWidget(Qt.QLabel('最近记录:'))
            self.recent_combo = Qt.QComboBox()
            self.recent_combo.addItem('— 从最近 records/serial/*.bin 快速选择 —', '')
            for _, rp, sz in _recent_bins():
                self.recent_combo.addItem(f'{rp.name}  ({sz / 1024:.1f} KB)', str(rp))
            self.recent_combo.currentIndexChanged.connect(self.pick_recent)
            recent_row.addWidget(self.recent_combo, 1)
            layout.addLayout(recent_row)

            layout.addWidget(Qt.QLabel('串口记录 .bin 路径'))
            inputs = Qt.QHBoxLayout()
            self.log_path = Qt.QLineEdit(str(log.resolve()) if log else '')
            self.log_path.setPlaceholderText('选择一份已保存的串口记录 (.bin)')
            self.log_path.setReadOnly(True)
            self.browse = Qt.QPushButton('选择文件')
            self.browse.clicked.connect(self.choose_log)
            inputs.addWidget(self.log_path, 1)
            inputs.addWidget(self.browse)
            layout.addLayout(inputs)

            actions = Qt.QHBoxLayout()
            self.plot = Qt.QCheckBox('生成波形与诊断图 (waveform + dynamics)')
            self.plot_available = find_spec('matplotlib') is not None
            self.plot.setChecked(self.plot_available)
            self.plot.setEnabled(self.plot_available)
            self.plot.setToolTip('绘图需要 Matplotlib')
            actions.addWidget(self.plot)

            actions.addWidget(Qt.QLabel('单位'))
            self.unit_box = Qt.QComboBox()
            self.unit_box.addItem('度 (°)', 'deg')
            self.unit_box.addItem('毫弧度 (mrad)', 'mrad')
            self.unit_box.addItem('弧度 (rad)', 'rad')
            actions.addWidget(self.unit_box)

            actions.addWidget(Qt.QLabel('切片区间(s)'))
            self.start_edit = Qt.QLineEdit()
            self.start_edit.setPlaceholderText('起(可选)')
            self.start_edit.setMaximumWidth(80)
            self.end_edit = Qt.QLineEdit()
            self.end_edit.setPlaceholderText('止(可选)')
            self.end_edit.setMaximumWidth(80)
            actions.addWidget(self.start_edit)
            actions.addWidget(Qt.QLabel('~'))
            actions.addWidget(self.end_edit)

            actions.addStretch()
            self.open_folder = Qt.QPushButton('打开输出目录')
            self.open_folder.setEnabled(False)
            self.open_folder.clicked.connect(self.show_output_dir)
            actions.addWidget(self.open_folder)
            self.start_button = Qt.QPushButton('启动解码')
            self.start_button.setObjectName('primary')
            self.start_button.setEnabled(bool(log and log.is_file()))
            self.start_button.clicked.connect(self.start_decode)
            actions.addWidget(self.start_button)
            layout.addLayout(actions)

            self.status = Qt.QLabel('输出 tx.csv / rx.csv / aligned_errors.csv / report.json / summary.txt 与 PNG 图。')
            self.status.setWordWrap(True)
            self.status.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
            layout.addWidget(self.status)

            content = Qt.QSplitter(QtCore.Qt.Horizontal)
            self.details = Qt.QPlainTextEdit()
            self.details.setReadOnly(True)
            self.details.setMaximumBlockCount(400)
            self.details.setPlaceholderText('解码摘要、量化指标与日志将显示在这里')
            content.addWidget(self.details)

            self.tabs = Qt.QTabWidget()
            self.preview_wave = PlotPreview('解码完成后显示位置与误差波形 (waveform.png)')
            self.preview_dyn = PlotPreview('解码完成后显示角速度/四元数/误差分布 (dynamics.png)')
            self.report_view = Qt.QPlainTextEdit()
            self.report_view.setReadOnly(True)
            self.report_view.setPlaceholderText('解码完成后显示 report.json 量化数据')
            self.tabs.addTab(self.preview_wave, '位置对比与误差')
            self.tabs.addTab(self.preview_dyn, '动力学与误差分布')
            self.tabs.addTab(self.report_view, '量化报告 JSON')
            content.addWidget(self.tabs)
            content.setSizes([420, 680])
            layout.addWidget(content, 1)

        def pick_recent(self, index):
            path = self.recent_combo.itemData(index)
            if path:
                self.log_path.setText(path)
                self.start_button.setEnabled(True)

        def choose_log(self):
            path, _ = Qt.QFileDialog.getOpenFileName(
                self, '选择串口记录', self.log_path.text(), '串口记录 (*.bin)'
            )
            if path:
                self.log_path.setText(path)
                self.start_button.setEnabled(True)

        def start_decode(self):
            path = Path(self.log_path.text())
            if not path.is_file():
                self.status.setText('找不到记录文件，请重新选择。')
                return
            try:
                self.output_dir = Path(tempfile.mkdtemp(prefix=f'{path.stem[:64]}_decode_', dir=path.parent))
            except OSError as error:
                self.status.setText(f'无法在记录旁创建输出目录。{error}')
                return
            self.plot_requested = self.plot.isChecked()
            self.set_busy(True)
            self.details.clear()
            self.report_view.clear()
            self.preview_wave.load()
            self.preview_dyn.load()
            self.text_decoder = codecs.getincrementaldecoder('utf-8')(errors='replace')
            self.status.setText('正在解码与量化分析…')
            script = Path(__file__).with_name('decode_serial_log.py').resolve()
            arguments = ['-B', '-u', str(script), str(path.resolve()), '--out-dir', str(self.output_dir),
                         '--unit', self.unit_box.currentData() or 'deg']
            start_txt = self.start_edit.text().strip()
            end_txt = self.end_edit.text().strip()
            if start_txt:
                arguments.extend(['--start', start_txt])
            if end_txt:
                arguments.extend(['--end', end_txt])
            if self.plot_requested:
                arguments.append('--plot')
            self.process.start(sys.executable, arguments)

        def set_busy(self, busy):
            self.start_button.setEnabled(not busy)
            self.browse.setEnabled(not busy)
            self.recent_combo.setEnabled(not busy)
            self.plot.setEnabled(not busy and self.plot_available)
            self.open_folder.setEnabled(not busy and self.output_dir is not None)

        def read_output(self, final=False):
            data = bytes(self.process.readAllStandardOutput())
            text = self.text_decoder.decode(data, final=final)
            if text:
                self.details.moveCursor(QtGui.QTextCursor.End)
                self.details.insertPlainText(text)

        def finished(self, exit_code, exit_status):
            self.read_output(final=True)
            self.set_busy(False)
            if exit_status != QtCore.QProcess.NormalExit or exit_code:
                self.status.setText(f'解码失败，退出代码 {exit_code}。详情见下方。')
                return
            result = '已生成 tx.csv / rx.csv / aligned_errors.csv / report.json / summary.txt'
            report_file = self.output_dir / 'report.json'
            if report_file.is_file():
                try:
                    self.report_view.setPlainText(
                        json.dumps(json.loads(report_file.read_text(encoding='utf-8')), ensure_ascii=False, indent=2)
                    )
                except Exception:
                    pass
            if self.plot_requested:
                waveform = self.output_dir / 'waveform.png'
                dynamics = self.output_dir / 'dynamics.png'
                if waveform.is_file():
                    self.preview_wave.load(waveform)
                    result += ' 和 waveform.png'
                if dynamics.is_file():
                    self.preview_dyn.load(dynamics)
                    result += ' / dynamics.png'
            self.status.setText(f'{result}\n{self.output_dir}')

        def process_error(self, error):
            if error == QtCore.QProcess.FailedToStart:
                self.set_busy(False)
                self.status.setText(f'无法启动解码脚本。{self.process.errorString()}')

        def show_output_dir(self):
            if not QtGui.QDesktopServices.openUrl(QtCore.QUrl.fromLocalFile(str(self.output_dir))):
                self.status.setText(f'请在文件管理器中打开\n{self.output_dir}')

        def reject(self):
            if self.process.state() != QtCore.QProcess.NotRunning:
                self.status.setText('正在解码，完成后可关闭此窗口。')
                return
            super().reject()

        def closeEvent(self, event):
            if self.process.state() != QtCore.QProcess.NotRunning:
                self.reject()
                event.ignore()
                return
            super().closeEvent(event)

    app = Qt.QApplication.instance() or Qt.QApplication(sys.argv[:1])
    dialog = DecodeDialog(args.log)
    dialog.setStyleSheet('''
        QDialog { background: #0d1521; color: #dbe7f4; }
        QLabel, QCheckBox { color: #dbe7f4; }
        QLineEdit, QPlainTextEdit, QComboBox { background: #111e2e; color: #dbe7f4; border: 1px solid #304763; padding: 5px; }
        QPushButton { background: #192a3f; color: #dbe7f4; border: 1px solid #354f6d; border-radius: 5px; padding: 6px 10px; }
        QPushButton#primary { background: #193f52; border-color: #4586a0; }
        QPushButton:disabled { color: #70859b; }
        QTabWidget::pane { border: 1px solid #273a51; background: #0d1521; }
        QTabBar::tab { background: #132031; color: #9ab0c7; padding: 6px 12px; border: 1px solid #273a51; }
        QTabBar::tab:selected { background: #1a334b; color: #dbe7f4; }
    ''')
    dialog.exec() if hasattr(dialog, 'exec') else dialog.exec_()
    return 0


if __name__ == '__main__':
    sys.exit(main())
