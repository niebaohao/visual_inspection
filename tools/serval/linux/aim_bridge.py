#!/usr/bin/env python3
"""Jetson/Linux low-latency launcher: run auto-aim and stream raw binary UDP to Windows."""
import argparse
import ipaddress
import mmap
import os
from pathlib import Path
import re
import signal
import socket
import subprocess
import sys
import threading
import time

SERVAL_ROOT = Path(__file__).resolve().parents[1]
if str(SERVAL_ROOT) not in sys.path:
    sys.path.insert(0, str(SERVAL_ROOT))

LOCAL_BINARIES = ('standard_mpc', 'standard_debug_mpc')


def read_project_config(path):
    """Read top-level com_port / auto_fire / enemy_color scalars without rewriting YAML."""
    result = {'path': str(Path(path).resolve()), 'enemy_color': None, 'com_port': None,
              'enemy_color_source': None, 'auto_fire': None}
    pattern = re.compile(
        r"""^(enemy_color|com_port|enemy_color_source|auto_fire):\s*(?:"([^"]*)"|'([^']*)'|([^#\s]+))\s*(?:#.*)?$"""
    )
    seen = set()
    for line in Path(path).read_text(encoding='utf-8-sig').splitlines():
        if not re.match(r'^(enemy_color|com_port|enemy_color_source|auto_fire):', line):
            continue
        match = pattern.fullmatch(line)
        if not match or match[1] in seen:
            raise ValueError('com_port / auto_fire / enemy_color 需为唯一的顶层单行标量')
        seen.add(match[1])
        result[match[1]] = next(v for v in match.groups()[1:] if v is not None)
    if result['auto_fire'] is not None:
        if result['auto_fire'].lower() not in ('true', 'false'):
            raise ValueError('auto_fire 仅支持 true 或 false')
        result['auto_fire'] = result['auto_fire'].lower() == 'true'
    return result


def log_tail(path, lines=40):
    try:
        text = Path(path).read_text(encoding='utf-8', errors='replace')
    except OSError:
        return ''
    return '\n'.join(text.splitlines()[-lines:])


def stop_child(process):
    if process is None or process.poll() is not None:
        return
    process.send_signal(signal.SIGINT)
    try:
        process.wait(timeout=5)
    except subprocess.TimeoutExpired:
        process.terminate()
        try:
            process.wait(timeout=2)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()


def _tail_fps_loop(log_path, target, port, stop_event):
    """Forward occasional SVF1 vision FPS datagrams without touching serial or decoding."""
    from lib.live_udp import FPS
    offset = 0
    pending = ''
    last_sent = 0.0
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setblocking(False)
    try:
        while not stop_event.is_set():
            try:
                with open(log_path, 'rb') as f:
                    f.seek(0, os.SEEK_END)
                    size = f.tell()
                    if size < offset:
                        offset = 0
                    if size > offset:
                        f.seek(offset)
                        chunk = f.read(65536)
                        offset = f.tell()
                        pending += chunk.decode('utf-8', errors='replace')
                        lines = pending.splitlines(keepends=True)
                        if lines and not lines[-1].endswith(('\n', '\r')):
                            pending = lines.pop()
                        else:
                            pending = ''
                        latest_fps = None
                        for line in lines:
                            if 'fps:' not in line:
                                continue
                            tail = line[line.rfind('fps:') + 4:].strip().split()
                            if tail:
                                try:
                                    val = float(tail[0])
                                    if 0 <= val < 10000:
                                        latest_fps = val
                                except ValueError:
                                    pass
                        if latest_fps is not None and time.monotonic() - last_sent >= 0.4:
                            try:
                                sock.sendto(FPS.pack(b'SVF1', latest_fps), (target, port))
                                last_sent = time.monotonic()
                            except OSError:
                                pass
            except OSError:
                pass
            stop_event.wait(0.4)
    finally:
        sock.close()


def main(argv=None):
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    parser.add_argument('--config', default='configs/balance1.yaml', help='视觉 YAML（只读）')
    parser.add_argument('--binary', default='standard_mpc', help='standard_mpc / standard_debug_mpc 或路径')
    parser.add_argument('--project', type=Path, default=Path(__file__).resolve().parents[3], help='工程根目录')
    parser.add_argument('--target', required=True, help='Windows 接收端 IPv4')
    parser.add_argument('--port', type=int, default=9871, help='UDP 目标端口')
    parser.add_argument('--record', action='store_true', help='同时在 Jetson 录制原始 .bin')
    parser.add_argument('--no-fps', action='store_true', help='关闭视觉 FPS 轻量转发')
    args = parser.parse_args(argv)

    if os.name != 'posix':
        parser.error('请在 Jetson/Linux 上运行 aim_bridge.py；Windows 请运行 windows/windows_gui.py')
    try:
        target = str(ipaddress.IPv4Address(args.target))
    except ipaddress.AddressValueError:
        parser.error('--target 必须是有效的 Windows IPv4 地址')
    if not 1 <= args.port <= 65535:
        parser.error('--port 必须在 1..65535 之间')

    root = args.project.resolve()
    binary_arg = Path('build') / args.binary if args.binary in LOCAL_BINARIES else Path(args.binary)
    config = (root / args.config).resolve()
    binary = (root / binary_arg).resolve()
    settings = read_project_config(config)
    port = settings['com_port'] or ''
    if not port.startswith('/dev/'):
        parser.error('YAML 中 com_port 必须是实际物理串口（如 /dev/ttyACM0）')
    if not binary.is_file() or not os.access(binary, os.X_OK):
        parser.error('请先编译视觉程序: ' + str(binary))
    with binary.open('rb') as source:
        with mmap.mmap(source.fileno(), 0, access=mmap.ACCESS_READ) as content:
            if content.find(b'SP_SERIAL_UDP') < 0:
                parser.error(f'视觉程序缺少 SP_SERIAL_UDP 支持，请重编: cmake --build build --target {binary_arg.name} -j2')

    log_dir = root / 'records' / 'serial' / ('aim_' + time.strftime('%Y%m%d_%H%M%S') + '_' + str(os.getpid()))
    log_dir.mkdir(parents=True, exist_ok=False)
    log = log_dir / 'vision.log'
    vision = None
    fps_stop = threading.Event()
    fps_thread = None
    try:
        env = os.environ.copy()
        for name in ('SP_CAMERA_PREVIEW_JPEG', 'SP_CAMERA_PREVIEW_FPS'):
            env.pop(name, None)
        env.update(SP_SERIAL_UDP=f'{target}:{args.port}',
                   SP_SERIAL_LOG='1' if args.record else '0',
                   SP_SERIAL_LOG_DIR=str(log_dir),
                   SP_LOG_LEVEL='info',
                   SP_CONTROL_DEBUG='0')
        with log.open('xb') as output:
            vision = subprocess.Popen([str(binary), str(config)], cwd=str(root), env=env,
                                      stdout=output, stderr=subprocess.STDOUT, start_new_session=True)
        if not args.no_fps:
            fps_thread = threading.Thread(
                target=_tail_fps_loop, args=(log, target, args.port, fps_stop),
                name='serval-fps-tail', daemon=True)
            fps_thread.start()
        print(f'Vision PID={vision.pid}; binary UDP -> {target}:{args.port}; auto_fire={settings["auto_fire"]}', flush=True)
        print(f'Log: {log}', flush=True)
        while vision.poll() is None:
            time.sleep(.2)
        code = vision.returncode
        if code:
            print(f'Vision exited ({code}). Last lines of {log}:', flush=True)
            print(log_tail(log) or '(vision.log is empty)', flush=True)
        return code
    except KeyboardInterrupt:
        return 0
    finally:
        fps_stop.set()
        if fps_thread is not None:
            fps_thread.join(timeout=1)
        stop_child(vision)


if __name__ == '__main__':
    def _terminate(_signum, _frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, _terminate)
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(0)
    except (OSError, ValueError) as exc:
        print(f'ERROR: {exc}', file=sys.stderr)
        sys.exit(1)
