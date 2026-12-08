#!/usr/bin/env python3
"""Zero-JSON direct UDP -> PyQtGraph 2-chart precision scope (Windows & Linux).

Reads binary SVL1/SVF1 datagrams directly into ``LiveStore`` without any HTTP,
SSE, or JSON serialization overhead, rendering only the two TX-vs-RX position
comparison waveforms (Yaw & Pitch) with PlotJuggler-style crosshair cursor,
precise units (° / mrad / rad), and integrated .bin recording/offline decode.
"""
import argparse
import bisect
import math
from pathlib import Path
import subprocess
import sys
import time

SERVAL_ROOT = Path(__file__).resolve().parents[1]
if str(SERVAL_ROOT) not in sys.path:
    sys.path.insert(0, str(SERVAL_ROOT))

from lib.live_udp import LiveStore, Receiver

UNITS = {
    'deg': ('°', 180.0 / math.pi, 3),
    'mrad': ('mrad', 1000.0, 2),
    'rad': ('rad', 1.0, 5),
}


def _nearest_before(times, values, target_t, max_age=0.1):
    if not times:
        return None
    idx = bisect.bisect_right(times, target_t) - 1
    if idx < 0:
        return None
    if target_t - times[idx] > max_age:
        return None
    return values[idx], times[idx]


def _nearest_any(times, values, target_t, max_dist=0.05):
    if not times:
        return None
    idx = bisect.bisect_left(times, target_t)
    candidates = []
    if idx < len(times):
        candidates.append((abs(times[idx] - target_t), values[idx], times[idx]))
    if idx > 0:
        candidates.append((abs(times[idx - 1] - target_t), values[idx - 1], times[idx - 1]))
    if not candidates:
        return None
    best = min(candidates, key=lambda item: item[0])
    return (best[1], best[2]) if best[0] <= max_dist else None


def main(argv=None):
    for stream in (sys.stdout, sys.stderr):
        if hasattr(stream, 'reconfigure'):
            stream.reconfigure(encoding='utf-8')
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='0.0.0.0')
    parser.add_argument('--port', type=int, default=9871)
    parser.add_argument('--source-ip', help='Only accept this Orin IPv4 address')
    parser.add_argument('--refresh', type=int, default=60, choices=range(10, 121), metavar='10..120')
    args = parser.parse_args(argv)
    try:
        import numpy as np
        import pyqtgraph as pg
        from pyqtgraph.Qt import QtCore, QtWidgets
    except ImportError:
        parser.exit(1, 'Install: python -m pip install numpy pyqtgraph PyQt5\n'
                       'Orin: sudo apt install python3-pyqt5 python3-pyqtgraph\n')

    pg.setConfigOptions(antialias=False, useOpenGL=False, background='#0b1120', foreground='#c5d6ea')
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication(sys.argv[:1])
    app.setStyleSheet(
        'QWidget {background:#0f1928;color:#dbe6f4;font-size:12px;} '
        'QPushButton,QComboBox {background:#192a3f;border:1px solid #354f6d;'
        'padding:5px 10px;border-radius:5px;} '
        'QPushButton:hover,QComboBox:hover {border-color:#61b7ff;} '
        'QPushButton:checked {background:#14394a;border-color:#38d9b6;color:#9cf8df;} '
        'QCheckBox {padding:4px 6px;} '
        'QMessageBox QLabel {min-width:300px;}'
    )

    store = LiveStore()
    try:
        receiver = Receiver(store, args.host, args.port, args.source_ip)
    except OSError as exc:
        parser.exit(1, f'Cannot bind UDP {args.port}: {exc}\n')

    window = QtWidgets.QMainWindow()
    window.setWindowTitle('Serval Native Scope · 零JSON直连双图示波器')
    window.resize(1320, 860)
    central = QtWidgets.QWidget()
    layout = QtWidgets.QVBoxLayout(central)
    layout.setContentsMargins(12, 10, 12, 10)
    layout.setSpacing(8)

    status = QtWidgets.QLabel('等待 UDP 数据（直连二进制，无 JSON 开销）；本窗口不发送云台命令')
    status.setWordWrap(True)
    status.setStyleSheet('font-size:13px; padding:8px 10px; color:#38d9b6; background:#121d2e; '
                         'border:1px solid #27354b; border-radius:6px;')
    layout.addWidget(status)

    bar = QtWidgets.QHBoxLayout()
    pause = QtWidgets.QPushButton('暂停')
    pause.setCheckable(True)
    reset_view = QtWidgets.QPushButton('重置视图')
    length = QtWidgets.QComboBox()
    length.addItems(['0.5', '1', '2', '5', '10', '20', '60'])
    length.setCurrentText('1')
    unit_box = QtWidgets.QComboBox()
    unit_box.addItem('度 (°)', 'deg')
    unit_box.addItem('毫弧度 (mrad)', 'mrad')
    unit_box.addItem('弧度 (rad)', 'rad')
    error_only = QtWidgets.QCheckBox('只看偏差 (TX−RX)')
    lock_y = QtWidgets.QCheckBox('锁定 Y 轴')

    record_btn = QtWidgets.QPushButton('开始录制')
    record_btn.setCheckable(True)
    save_btn = QtWidgets.QPushButton('保存缓存 .bin')
    decode_btn = QtWidgets.QPushButton('离线解码')
    open_dir_btn = QtWidgets.QPushButton('打开目录')

    for widget in (
        pause, reset_view,
        QtWidgets.QLabel('窗口(s)'), length,
        QtWidgets.QLabel('单位'), unit_box,
        error_only, lock_y,
    ):
        bar.addWidget(widget)
    bar.addStretch()
    for widget in (record_btn, save_btn, decode_btn, open_dir_btn):
        bar.addWidget(widget)
    layout.addLayout(bar)

    cursor_label = QtWidgets.QLabel(
        '十字光标: 移动鼠标到波形上查看精确时刻 TX / RX / 误差 · 拖拽左键框选缩放 · 右键拖动/滚轮缩放 · 双击重置'
    )
    cursor_label.setStyleSheet(
        'font: 12px Consolas, "Microsoft YaHei", monospace; padding: 6px 10px; '
        'background: #121d2e; border: 1px solid #27354b; border-radius: 6px; color: #dce7f6;'
    )
    layout.addWidget(cursor_label)

    graph = pg.GraphicsLayoutWidget()
    layout.addWidget(graph, 1)

    note = QtWidgets.QLabel(
        '数据通路：Jetson C++ SerialRecorder -> 二进制 UDP (SVL1) -> 本机内存直绘（零 JSON/HTTP/SSE） · '
        '蓝色阶梯：TX 下发目标 · 绿色实线：RX 云台实际回传'
    )
    note.setStyleSheet('color:#8c9eb8; font-size:11px;')
    note.setWordWrap(True)
    layout.addWidget(note)
    window.setCentralWidget(central)

    plots = []
    curves = {}
    vlines = {}
    hlines = {}
    series_cache = {'yaw': {'tx': ([], []), 'rx': ([], [])},
                    'pitch': {'tx': ([], []), 'rx': ([], [])}}

    for row, (axis, title) in enumerate([('yaw', 'YAW 偏航角对比 (TX vs RX)'),
                                         ('pitch', 'PITCH 俯仰角对比 (TX vs RX)')]):
        plot = graph.addPlot(row=row, col=0, title=title)
        plot.showGrid(x=True, y=True, alpha=0.35)
        plot.addLegend(offset=(10, 8))
        plot.setLabel('bottom', '发送端时间', units='s')
        plot.setClipToView(True)
        plot.getAxis('left').enableAutoSIPrefix(False)
        plot.getAxis('bottom').enableAutoSIPrefix(False)
        zero_line = pg.InfiniteLine(angle=0, movable=False, pen=pg.mkPen('#354a66', width=1))
        plot.addItem(zero_line, ignoreBounds=True)
        if plots:
            plot.setXLink(plots[0])
        plots.append(plot)
        curves[0, axis] = plot.plot(
            pen=pg.mkPen('#f59e0b', width=1.6), name='TX 实际下发 (阶梯)',
            connect='finite', autoDownsample=True, downsampleMethod='peak')
        curves[1, axis] = plot.plot(
            pen=pg.mkPen('#ef4444', width=1.6), name='RX 云台回传',
            connect='finite', autoDownsample=True, downsampleMethod='peak')
        vline = pg.InfiniteLine(angle=90, movable=False,
                                pen=pg.mkPen('#94a8bc', width=1, style=QtCore.Qt.DashLine))
        hline = pg.InfiniteLine(angle=0, movable=False,
                                pen=pg.mkPen('#94a8bc', width=1, style=QtCore.Qt.DashLine))
        vline.hide()
        hline.hide()
        plot.addItem(vline, ignoreBounds=True)
        plot.addItem(hline, ignoreBounds=True)
        vlines[axis] = vline
        hlines[axis] = hline

    paused = False
    manual_x = False
    last_unit = None
    last_hover_pos = None

    def current_unit():
        key = unit_box.currentData() or 'deg'
        return UNITS[key]

    def toggle_pause(checked):
        nonlocal paused
        paused = bool(checked)
        pause.setText('继续' if paused else '暂停')

    def do_reset_view():
        nonlocal manual_x
        manual_x = False
        lock_y.setChecked(False)
        for plot in plots:
            plot.enableAutoRange(axis=pg.ViewBox.YAxis, enable=True)

    def freeze_x():
        nonlocal manual_x
        manual_x = True

    for plot in plots:
        plot.getViewBox().sigRangeChangedManually.connect(freeze_x)

    def default_records_dir():
        path = SERVAL_ROOT / 'records' / 'serial'
        path.mkdir(parents=True, exist_ok=True)
        return path

    def toggle_record(checked):
        if checked:
            default_path = default_records_dir() / f"serial_record_{time.strftime('%Y%m%d_%H%M%S')}.bin"
            path, _ = QtWidgets.QFileDialog.getSaveFileName(
                window, '开始录制原始 .bin', str(default_path), 'Serial log (*.bin)')
            if not path:
                record_btn.setChecked(False)
                return
            try:
                store.start_recording(path)
                record_btn.setText('停止录制')
            except (OSError, ValueError) as exc:
                record_btn.setChecked(False)
                QtWidgets.QMessageBox.warning(window, '录制失败', str(exc))
        else:
            store.stop_recording()
            record_btn.setText('开始录制')

    def save_cache():
        default_path = default_records_dir() / f"serial_{time.strftime('%Y%m%d_%H%M%S')}.bin"
        path, _ = QtWidgets.QFileDialog.getSaveFileName(
            window, '保存当前内存缓存（含原始坏帧）', str(default_path), 'Serial log (*.bin)')
        if path:
            try:
                count = store.save(path)
                QtWidgets.QMessageBox.information(window, '已保存', f'已保存 {count} 个原始记录\n{path}')
            except (OSError, ValueError) as exc:
                QtWidgets.QMessageBox.warning(window, '保存失败', str(exc))

    def launch_offline_decode():
        script = SERVAL_ROOT / 'save' / 'offline_decode.py'
        subprocess.Popen([sys.executable, '-B', str(script)], cwd=str(SERVAL_ROOT))

    def open_records_dir():
        from PyQt5.QtCore import QUrl
        from PyQt5.QtGui import QDesktopServices
        QDesktopServices.openUrl(QUrl.fromLocalFile(str(default_records_dir())))

    def toggle_y(checked):
        for plot in plots:
            plot.enableAutoRange(axis=pg.ViewBox.YAxis, enable=not checked)

    def refresh_crosshair(scene_pos=None):
        nonlocal last_hover_pos
        if scene_pos is not None:
            last_hover_pos = scene_pos
        if last_hover_pos is None:
            return
        unit_sym, _, digits = current_unit()
        active_axis = None
        mouse_point = None
        for axis, plot in zip(('yaw', 'pitch'), plots):
            vb = plot.getViewBox()
            if vb.sceneBoundingRect().contains(last_hover_pos):
                active_axis = axis
                mouse_point = vb.mapSceneToView(last_hover_pos)
                break
        if active_axis is None or mouse_point is None:
            for axis in ('yaw', 'pitch'):
                vlines[axis].hide()
                hlines[axis].hide()
            return
        t_cur = float(mouse_point.x())
        y_cur = float(mouse_point.y())
        for axis in ('yaw', 'pitch'):
            vlines[axis].setPos(t_cur)
            vlines[axis].show()
            if axis == active_axis:
                hlines[axis].setPos(y_cur)
                hlines[axis].show()
            else:
                hlines[axis].hide()
        parts = [f't = {t_cur:.4f} s ({active_axis.upper()} 光标={y_cur:.{digits}f} {unit_sym})']
        for axis in ('yaw', 'pitch'):
            tx_t, tx_v = series_cache[axis]['tx']
            rx_t, rx_v = series_cache[axis]['rx']
            tx_hit = _nearest_before(tx_t, tx_v, t_cur)
            rx_hit = _nearest_any(rx_t, rx_v, t_cur)
            tx_str = f'{tx_hit[0]:.{digits}f}' if tx_hit else '—'
            rx_str = f'{rx_hit[0]:.{digits}f}' if rx_hit else '—'
            if tx_hit and rx_hit:
                err_val = tx_hit[0] - rx_hit[0]
                if axis == 'yaw':
                    full = 360.0 if unit_sym == '°' else (2000.0 * math.pi if unit_sym == 'mrad' else 2.0 * math.pi)
                    err_val = math.remainder(err_val, full)
                err_str = f'{err_val:+.{digits}f}'
            else:
                err_str = '—'
            parts.append(f'{axis.upper()} TX:{tx_str} RX:{rx_str} Δ:{err_str} {unit_sym}')
        cursor_label.setText('  |  '.join(parts))

    def on_mouse_moved(evt):
        refresh_crosshair(evt[0])

    mouse_proxy = pg.SignalProxy(graph.scene().sigMouseMoved, rateLimit=60, slot=on_mouse_moved)

    def update():
        nonlocal last_unit
        win_sec = float(length.currentText())
        snapshot = store.snapshot(win_sec if not manual_x else max(win_sec, 30.0))
        age = snapshot['age']
        fps = '—' if snapshot['fps'] is None else f'{snapshot["fps"]:.1f}'
        state = '等待数据' if age is None else ('UDP 超时' if age > 1.5 else '实时直连中')
        latest_tx = snapshot['latest'].get(0, {}).get('values', {})
        latest_rx = snapshot['latest'].get(1, {}).get('values', {})
        unit_sym, scale, digits = current_unit()

        rec_state = ''
        with store.lock:
            if store.recorder is not None:
                rs = store.recorder.snapshot()
                if not rs['active']:
                    record_btn.setChecked(False)
                    record_btn.setText('开始录制')
                else:
                    rec_state = f'  |  录制中 {rs["written"]} 帧'

        err_yaw_s = err_pitch_s = '—'
        if 'yaw' in latest_tx and 'yaw' in latest_rx:
            dy = math.remainder(latest_tx['yaw'] - latest_rx['yaw'], 2 * math.pi) * scale
            err_yaw_s = f'{dy:+.{digits}f}{unit_sym}'
        if 'pitch' in latest_tx and 'pitch' in latest_rx:
            dp = (latest_tx['pitch'] - latest_rx['pitch']) * scale
            err_pitch_s = f'{dp:+.{digits}f}{unit_sym}'

        status.setText(
            f'{state}  |  视觉 {fps} FPS  |  TX {snapshot["rates"][0]} Hz / RX {snapshot["rates"][1]} Hz'
            f'  |  Yaw误差 {err_yaw_s} / Pitch误差 {err_pitch_s}'
            f'  |  缺 {snapshot["missing"]} · 迟 {snapshot["late"]} · 坏 {snapshot["bad"]}'
            f'  |  mode={latest_tx.get("mode", "—")} target={latest_tx.get("target_id", "—")}'
            f'  |  UDP {receiver.peer or "*"}:{receiver.port}'
            + rec_state
            + (f'  |  {receiver.error}' if receiver.error else '')
        )

        if unit_sym != last_unit:
            for plot in plots:
                plot.setLabel('left', f'角度 ({unit_sym})')
            last_unit = unit_sym

        if paused:
            return

        if error_only.isChecked():
            tx_frames = snapshot['series'].get(0, [])
            rx_frames = snapshot['series'].get(1, [])
            for axis in ('yaw', 'pitch'):
                tx_t = [f['t'] for f in tx_frames if f['values'].get(axis) is not None]
                tx_v = [f['values'][axis] for f in tx_frames if f['values'].get(axis) is not None]
                tx_m = [f['values']['mode'] for f in tx_frames if f['values'].get(axis) is not None]
                rx_t, rx_v = [], []
                ex, ey = [], []
                ti = 0
                for f in rx_frames:
                    val = f['values'].get(axis)
                    t = f['t']
                    if val is None:
                        continue
                    while ti + 1 < len(tx_t) and tx_t[ti + 1] <= t:
                        ti += 1
                    if ti >= len(tx_t) or tx_t[ti] > t or t - tx_t[ti] > 0.05 or tx_m[ti] not in (1, 2):
                        continue
                    diff = math.remainder(tx_v[ti] - val, 2 * math.pi) if axis == 'yaw' else (tx_v[ti] - val)
                    scaled = diff * scale
                    rx_t.append(t)
                    rx_v.append(scaled)
                    ex.append(t)
                    ey.append(scaled)
                series_cache[axis]['tx'] = ([], [])
                series_cache[axis]['rx'] = (rx_t, rx_v)
                curves[0, axis].setData(np.empty(0), np.empty(0))
                curves[1, axis].setData(np.asarray(ex), np.asarray(ey), connect='finite')
        else:
            for direction, frames in snapshot['series'].items():
                for axis in ('yaw', 'pitch'):
                    x_vals, y_vals, raw_t, raw_v = [], [], [], []
                    previous = None
                    for frame in frames:
                        value = frame['values'].get(axis)
                        t = frame['t']
                        if value is None:
                            continue
                        scaled = value * scale
                        raw_t.append(t)
                        raw_v.append(scaled)
                        mode = frame['values']['mode']
                        gap = frame['gap'] or (
                            previous is not None and (
                                t - previous[0] > 0.1
                                or (direction == 0 and mode != previous[1])
                                or abs(value - previous[2]) > math.pi
                            )
                        )
                        if gap:
                            x_vals.append(t)
                            y_vals.append(float('nan'))
                        if direction == 0 and previous is not None and not gap:
                            x_vals.append(t)
                            y_vals.append(previous[3])
                        x_vals.append(t)
                        y_vals.append(scaled)
                        previous = (t, mode, value, scaled)
                    key = 'tx' if direction == 0 else 'rx'
                    series_cache[axis][key] = (raw_t, raw_v)
                    curves[direction, axis].setData(np.asarray(x_vals), np.asarray(y_vals), connect='finite')

        if snapshot['session'] is not None and not manual_x:
            plots[0].setXRange(max(0.0, snapshot['end'] - win_sec), max(0.1, snapshot['end']), padding=0)
        if last_hover_pos is not None:
            refresh_crosshair()

    pause.toggled.connect(toggle_pause)
    reset_view.clicked.connect(do_reset_view)
    record_btn.toggled.connect(toggle_record)
    save_btn.clicked.connect(save_cache)
    decode_btn.clicked.connect(launch_offline_decode)
    open_dir_btn.clicked.connect(open_records_dir)
    lock_y.toggled.connect(toggle_y)
    error_only.toggled.connect(lambda _: update())
    unit_box.currentIndexChanged.connect(lambda _: update())

    timer = QtCore.QTimer()
    timer.timeout.connect(update)
    timer.start(max(8, round(1000 / args.refresh)))
    app.aboutToQuit.connect(receiver.close)
    app.aboutToQuit.connect(store.stop_recording)
    window.show()
    _ = mouse_proxy
    return app.exec() if hasattr(app, 'exec') else app.exec_()


if __name__ == '__main__':
    sys.exit(main())
