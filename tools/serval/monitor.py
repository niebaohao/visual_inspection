#!/usr/bin/env python3
"""Serval backend: live binary UDP decoding/SSE + offline .bin recording/replay/decode."""
import argparse
import csv
import io
import json
import math
import os
import re
import subprocess
import sys
import tempfile
import threading
import time
import webbrowser
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, unquote, urlparse

from lib.analysis import response_summary, step_response
from lib.latency import estimate_follow_delay
from lib.protocol import FIELDS, RX, TX, ProtocolError, crc16, decode_frame
from lib.recording import Recorder, Replay
from lib.udp_source import UdpSource

ROOT = Path(__file__).resolve().parent
WEB = ROOT / 'web'


class Store:
    def __init__(self, source, capacity=60000):
        self.source = source
        self.frames = deque(maxlen=capacity)
        self.lock = threading.RLock()
        self.updated = threading.Condition(self.lock)
        self.start = time.monotonic()
        self.seq = self.epoch = 0
        self.epoch_start_seq = 0
        self.rejected = 0
        self.errors = {}
        self.last_error = ''
        self.latest = {}
        self.rates = {'rx': deque(), 'tx': deque()}
        self.max_gap_ms = {'rx': 0.0, 'tx': 0.0}
        self.packets = deque(maxlen=1000)
        self.packet_seq = 0
        self.latest_packets = {}
        self.packet_observed = {}

    def add_packet(self, direction, packet, timestamp=None, crc_ok=None, *, status=None, log_seq=None, log_ns=None):
        stamp = time.monotonic() if timestamp is None else timestamp
        calculated = crc16(packet[:-2]) if len(packet) >= 2 else None
        received = int.from_bytes(packet[-2:], 'little') if len(packet) >= 2 else None
        valid_crc = calculated == received and calculated is not None
        values, error = None, ''
        try:
            decoded_direction, values = decode_frame(packet)
            if decoded_direction != direction:
                values, error = None, '日志方向与协议长度不符'
        except ProtocolError as exc:
            error = str(exc)
        with self.lock:
            self.packet_seq += 1
            item = dict(seq=self.packet_seq, t=max(0, stamp - self.start), direction=direction,
                        length=len(packet), hex=packet.hex(' ').upper(), crc_ok=valid_crc,
                        crc_received=received, crc_calculated=calculated, values=values,
                        error=error, log_status=status, log_seq=log_seq,
                        log_time_ns=str(log_ns) if log_ns is not None else None)
            self.packets.append(item)
            self.latest_packets[direction] = item
            self.packet_observed[direction] = time.monotonic()
            self.updated.notify_all()

    def packet_snapshot(self, direction='both', limit=30):
        with self.lock:
            items = [p for p in reversed(self.packets)
                     if direction == 'both' or p['direction'] == direction][:limit]
            return dict(packets=items, latest=dict(self.latest_packets),
                        retained=len(self.packets), capacity=self.packets.maxlen,
                        cursor=self.packet_seq, epoch=self.epoch)

    def add(self, direction, values, timestamp=None, *, exact_t=None, log_seq=None, log_ns=None):
        with self.lock:
            if exact_t is not None:
                # Keep sender-relative time bit-exact without float start+x-start drift.
                t = max(0.0, float(exact_t))
            else:
                stamp = time.monotonic() if timestamp is None else timestamp
                t = max(0, stamp - self.start)
            self.seq += 1
            previous = self.latest.get(direction)
            if previous:
                self.max_gap_ms[direction] = max(self.max_gap_ms[direction], (t - previous['t']) * 1000)
            frame = dict(seq=self.seq, t=t, direction=direction, values=values)
            if log_seq is not None or log_ns is not None:
                frame.update(log_seq=log_seq, log_time_ns=str(log_ns) if log_ns is not None else None)
            else:
                packet = self.latest_packets.get(direction)
                if packet and abs(packet['t'] - t) < 1e-9:
                    frame.update(log_seq=packet['log_seq'], log_time_ns=packet['log_time_ns'])
            self.frames.append(frame)
            self.latest[direction] = frame
            self.rates[direction].append(t)
            self._trim_rates(t)
            self.updated.notify_all()

    def add_record(self, direction, payload, *, timestamp=None, exact_t=None, crc_ok=True,
                   values=None, error='', status=None, log_seq=None, log_ns=None, notify=True):
        """Fast path: record raw packet metadata and decoded frame under one lock."""
        with self.lock:
            stamp = time.monotonic() if timestamp is None else timestamp
            packet_t = max(0, stamp - self.start)
            received = int.from_bytes(payload[-2:], 'little') if len(payload) >= 2 else None
            log_time_ns = None if log_ns is None else str(log_ns)
            self.packet_seq += 1
            item = {'seq': self.packet_seq, 't': packet_t, 'direction': direction,
                    'length': len(payload), 'hex': payload.hex(' ').upper(),
                    'crc_ok': crc_ok, 'crc_received': received,
                    'crc_calculated': received if crc_ok else None,
                    'values': values, 'error': error, 'log_status': status,
                    'log_seq': log_seq, 'log_time_ns': log_time_ns}
            self.packets.append(item)
            self.latest_packets[direction] = item
            self.packet_observed[direction] = time.monotonic()
            if values is not None:
                t = max(0.0, float(exact_t)) if exact_t is not None else packet_t
                self.seq += 1
                previous = self.latest.get(direction)
                if previous:
                    self.max_gap_ms[direction] = max(self.max_gap_ms[direction], (t - previous['t']) * 1000)
                frame = {'seq': self.seq, 't': t, 'direction': direction, 'values': values}
                if log_seq is not None or log_ns is not None:
                    frame['log_seq'] = log_seq
                    frame['log_time_ns'] = log_time_ns
                self.frames.append(frame)
                self.latest[direction] = frame
                self.rates[direction].append(t)
                self._trim_rates(t)
            if notify:
                self.updated.notify_all()

    def _trim_rates(self, now):
        for stamps in self.rates.values():
            while stamps and stamps[0] < now - 2:
                stamps.popleft()

    def reject(self, reason):
        with self.lock:
            self.rejected += 1
            code = getattr(reason, 'code', 'other')
            self.errors[code] = self.errors.get(code, 0) + 1
            self.last_error = str(reason)

    def snapshot(self, since, now=None, *, lite=False):
        with self.lock:
            now = time.monotonic() - self.start if now is None else now
            self._trim_rates(now)
            selected = []
            for frame in reversed(self.frames):
                if frame['seq'] <= since:
                    break
                selected.append(frame)
                if len(selected) == 5000:
                    break
            selected.reverse()
            selected.sort(key=lambda frame: (frame['t'], frame['seq']))
            dropped = max(0, min(f['seq'] for f in selected) - max(since, self.epoch_start_seq) - 1) if selected else 0
            tracking = None
            rx, tx = self.latest.get('rx'), self.latest.get('tx')
            if rx and tx and tx['values'].get('mode', 0) and (
                    0 <= now - rx['t'] <= .25 and 0 <= now - tx['t'] <= .25 and abs(rx['t'] - tx['t']) <= .05):
                tracking = dict(yaw=math.remainder(tx['values']['yaw'] - rx['values']['yaw'], 2 * math.pi),
                                pitch=tx['values']['pitch'] - rx['values']['pitch'],
                                sample_offset_ms=abs(rx['t'] - tx['t']) * 1000)
            if lite:
                frames_out = [
                    [f['seq'], f['t'], 0 if f['direction'] == 'tx' else 1,
                     f['values'].get('mode', 0), f['values'].get('yaw'), f['values'].get('pitch')]
                    for f in selected
                ]
                latest_out = {}
                for direction, frame in self.latest.items():
                    vals = frame['values']
                    compact = {'yaw': vals.get('yaw'), 'pitch': vals.get('pitch'), 'mode': vals.get('mode')}
                    if direction == 'tx':
                        compact['target_id'] = vals.get('target_id')
                    else:
                        for k in ('bullet_speed', 'bullet_count', 'enemy_color', 'q_yaw', 'q_pitch', 'q_roll'):
                            if k in vals:
                                compact[k] = vals[k]
                    latest_out[direction] = {'seq': frame['seq'], 't': frame['t'], 'values': compact}
                return dict(lite=True, frames=frames_out, cursor=self.seq, now=now, source=self.source,
                            epoch=self.epoch, rejected=self.rejected, latest=latest_out, tracking=tracking,
                            rate={k: len(v) / min(2, max(now, .1)) for k, v in self.rates.items()},
                            retained=len(self.frames), capacity=self.frames.maxlen, dropped=dropped)
            return dict(frames=selected, cursor=self.seq, now=now, source=self.source, epoch=self.epoch,
                        rejected=self.rejected, errors=dict(self.errors), last_error=self.last_error,
                        latest=dict(self.latest), max_gap_ms=dict(self.max_gap_ms), tracking=tracking,
                        rate={k: len(v) / min(2, max(now, .1)) for k, v in self.rates.items()},
                        retained=len(self.frames), capacity=self.frames.maxlen, dropped=dropped)

    def measurement_frames(self, now, window=10):
        with self.lock:
            return sorted((f for f in self.frames if now - window - .1 <= f['t'] <= now + .001),
                          key=lambda frame: (frame['t'], frame['seq']))

    def export(self):
        with self.lock:
            frames = list(self.frames)
        output = io.StringIO(newline='')
        writer = csv.writer(output)
        writer.writerow(('time_s', 'direction') + FIELDS + ('log_sequence', 'original_log_time_ns'))
        for frame in frames:
            writer.writerow((f"{frame['t']:.9f}", frame['direction']) +
                            tuple(frame['values'].get(k, '') for k in FIELDS) +
                            (frame.get('log_seq', ''), frame.get('log_time_ns', '')))
        return output.getvalue().encode('utf-8-sig')

    def reset(self, source, start=None):
        with self.lock:
            self.start = time.monotonic() if start is None else start
            self.epoch += 1
            self.epoch_start_seq = self.seq
            self.frames.clear()
            self.latest.clear()
            self.packets.clear()
            self.latest_packets.clear()
            self.packet_observed.clear()
            self.source = source
            self.rejected = 0
            self.errors.clear()
            self.last_error = ''
            self.max_gap_ms = {'rx': 0.0, 'tx': 0.0}
            for stamps in self.rates.values():
                stamps.clear()
            self.updated.notify_all()


def demo_loop(store, stop):
    started = time.monotonic()
    while not stop.is_set():
        t = time.monotonic() - started
        yaw, pitch = .48 * math.sin(t * .8), .18 * math.sin(t * .55)
        actual_yaw, actual_pitch = .47 * math.sin((t - .1) * .8), .175 * math.sin((t - .08) * .55)
        cy, sy = math.cos(actual_yaw / 2), math.sin(actual_yaw / 2)
        cp, sp = math.cos(actual_pitch / 2), math.sin(actual_pitch / 2)
        tx = TX.pack(b'SP', 1, yaw, .384 * math.cos(t * .8), -.3072 * math.sin(t * .8),
                     pitch, .099 * math.cos(t * .55), -.05445 * math.sin(t * .55), 3, 0)
        rx = RX.pack(b'SP', 1, cy * cp, -sy * sp, cy * sp, sy * cp, actual_yaw,
                     .376 * math.cos((t - .1) * .8), actual_pitch,
                     .09625 * math.cos((t - .08) * .55), 26, 0, 1, 0)
        for packet in (tx, rx):
            packet = packet[:-2] + crc16(packet[:-2]).to_bytes(2, 'little')
            direction, values = decode_frame(packet)
            store.add_packet(direction, packet)
            store.add(direction, values)
        stop.wait(.01)


class Application:
    def __init__(self, demo=False, udp=None, native=None, push_hz=60, capacity=60000):
        try:
            push_hz = float(push_hz)
            if not math.isfinite(push_hz):
                raise ValueError
        except (TypeError, ValueError):
            push_hz = 60.
        self.push_hz = min(240., max(20., push_hz))
        try:
            capacity = int(capacity)
        except (TypeError, ValueError):
            capacity = 60000
        self.store = Store('演示数据' if demo else '等待 UDP 遥测', capacity=max(2, capacity))
        self.lock = threading.RLock()
        self.mode = 'demo' if demo else 'idle'
        self.recorder = self.replay = None
        self.udp = None
        self._last_udp = dict(udp) if isinstance(udp, dict) else None
        self.native = native
        self.last_decode = None
        self.upload_dir = None
        self.demo = demo
        self.demo_stop = threading.Event()
        self.latency_lock = threading.Lock()
        self.latency_cache = None
        self.latency_at = 0.
        self.latency_epoch = -1
        if demo:
            threading.Thread(target=demo_loop, args=(self.store, self.demo_stop), daemon=True).start()
        if udp:
            self.start_udp(**udp)

    def record_raw(self, direction, packet, timestamp, crc_ok, **metadata):
        self.store.add_packet(direction, packet, timestamp, crc_ok, **metadata)
        recorder = self.recorder
        if recorder:
            recorder.add(direction, packet, timestamp, crc_ok)

    def start_replay(self, path, upload_dir=None, name=None):
        with self.lock:
            if self.demo or self.mode == 'live_udp':
                raise ValueError('请先停止 UDP 实时接收；演示模式请重新启动后加载文件')
            candidate = Replay(path, self.store.add, self.store.reject, 0, self.record_raw)
            self.stop()
            self.store.reset('离线回放 · ' + (name or Path(path).name))
            candidate.base_time = self.store.start
            self.replay, self.upload_dir = candidate, upload_dir
            self.mode = 'replay'
            candidate.control('play')
            return candidate.snapshot()

    def start_udp(self, host='0.0.0.0', port=9871, source_ip=None):
        """Low-latency live source: decode SVL1 datagrams straight into the store."""
        with self.lock:
            if self.demo or self.mode == 'replay':
                raise ValueError('请先退出演示或停止回放，再启动 UDP 实时接收')
            port = int(port)
            self._last_udp = dict(host=host, port=port, source_ip=source_ip)
            self.stop()
            self.recorder = None
            self.store.reset(f'UDP 实时 · {host}:{port}')
            self.mode = 'live_udp'
            try:
                self.udp = UdpSource(self.store, host=host, port=port, source_ip=source_ip)
            except Exception:
                self.mode = 'idle'
                raise
            return self.udp.snapshot()

    def resume_udp(self):
        with self.lock:
            if not self._last_udp:
                raise ValueError('没有可恢复的 UDP 监听配置')
            return self.start_udp(**self._last_udp)

    def replay_control(self, action, speed=None):
        with self.lock:
            if not self.replay:
                raise ValueError('尚未加载日志')
            if action == 'restart':
                with self.replay.condition:
                    self.replay.control('pause')
                    self.store.reset(self.store.source)
                    self.replay.base_time = self.store.start
                    self.replay.control('restart')
            else:
                self.replay.control(action, speed)
            return self.replay.snapshot()

    def stop(self):
        with self.lock:
            recorder = self.recorder
            if self.udp:
                self.udp.set_recorder(None)
                self.udp.close()
                self.udp = None
            self.recorder = None
            if recorder:
                recorder.close()
            if self.replay:
                self.replay.close()
                self.replay = None
            if self.upload_dir:
                self.upload_dir.cleanup()
                self.upload_dir = None
            if not self.demo:
                self.mode = 'idle'

    def _timeline_now(self):
        if self.replay:
            return self.replay.snapshot()['position']
        if self.udp is not None:
            return self.udp.now()
        return time.monotonic() - self.store.start

    def snapshot(self, since, *, lite=False):
        with self.lock:
            replay = self.replay.snapshot() if self.replay else None
            data = self.store.snapshot(since, replay['position'] if replay else self._timeline_now(), lite=lite)
            if lite:
                data.update(demo=self.demo, mode=self.mode, replay=replay,
                            recording=self.recorder.snapshot() if self.recorder else None,
                            udp=self.udp.snapshot(include_detail=False) if self.udp else None,
                            can_resume_udp=bool(self._last_udp and self.mode != 'live_udp'),
                            push_hz=self.push_hz)
            else:
                data.update(demo=self.demo, mode=self.mode,
                            replay=replay, recording=self.recorder.snapshot() if self.recorder else None,
                            protocol=dict(tx_bytes=TX.size, rx_bytes=RX.size),
                            udp=self.udp.snapshot() if self.udp else None,
                            can_resume_udp=bool(self._last_udp and self.mode != 'live_udp'),
                            push_hz=self.push_hz)
            return data

    def stream_event(self, since, timeout=0.05, *, lite=False):
        timeout = max(0.0, min(1.0, float(timeout)))
        with self.store.updated:
            self.store.updated.wait(timeout)
        return self.snapshot(since, lite=lite)

    def _auto_path(self, prefix):
        stamp = time.strftime('%Y%m%d_%H%M%S')
        unique = time.time_ns() % 1000000
        return ROOT / 'records' / 'serial' / f'{prefix}_{stamp}_{unique:06d}.bin'

    def save_cache(self, path=None):
        if not self.udp:
            raise ValueError('当前模式没有 UDP 原始缓存可保存')
        target = (Path(path).expanduser() if path else self._auto_path('serial')).resolve()
        count = self.udp.save(target)
        return {'path': str(target), 'count': count}

    def start_recording(self, path=None):
        with self.lock:
            if self.recorder is not None and self.recorder.snapshot()['active']:
                raise ValueError('已经在录制')
            target = (Path(path).expanduser() if path else self._auto_path('serial_record')).resolve()
            recorder = Recorder(target)
            previous = self.recorder
            self.recorder = recorder
            if self.udp:
                self.udp.set_recorder(recorder)
            if previous is not None:
                previous.close()
            return recorder.snapshot()

    def stop_recording(self):
        with self.lock:
            recorder = self.recorder
            if recorder is None:
                return None
            if self.udp:
                self.udp.set_recorder(None)
            recorder.stop()
            recorder.close()
            return recorder.snapshot()

    def recording_snapshot(self):
        return self.recorder.snapshot() if self.recorder else None

    def run_offline_decode(self, path, plot=True, out_dir=None):
        if not isinstance(path, str) or not path.strip():
            raise ValueError('请提供 .bin 原始日志路径')
        source = Path(path).expanduser()
        if not source.is_file():
            raise ValueError(f'日志文件不存在：{source}')
        if source.suffix.lower() != '.bin':
            raise ValueError('离线解码只接受 .bin 原始记录文件')
        source = source.resolve()
        output = Path(out_dir).expanduser().resolve() if out_dir else source.with_suffix('')
        command = [sys.executable, '-B', '-u', str(ROOT / 'save' / 'decode_serial_log.py'),
                   str(source), '--out-dir', str(output)]
        if plot:
            command.append('--plot')
        try:
            completed = subprocess.run(command, capture_output=True, text=True,
                                       encoding='utf-8', errors='replace', timeout=300, cwd=str(ROOT))
        except (OSError, subprocess.SubprocessError) as exc:
            result = dict(path=str(source), output_dir=str(output), plot=bool(plot),
                          returncode=-1, output='', error=str(exc))
            self.last_decode = result
            return result
        lines = [line for line in ((completed.stdout or '') + (completed.stderr or '')).splitlines() if line.strip()]
        result = dict(path=str(source), output_dir=str(output), plot=bool(plot),
                      returncode=completed.returncode,
                      output='\n'.join(lines[-20:]),
                      error='' if completed.returncode == 0 else ('\n'.join(lines[-12:]) or '离线解码失败'))
        self.last_decode = result
        return result

    def open_directory(self, path):
        if not isinstance(path, (str, os.PathLike)) or not str(path).strip():
            raise ValueError('请提供要打开的目录路径')
        target = Path(path).expanduser()
        if not target.exists():
            raise ValueError(f'路径不存在：{target}')
        target = target.resolve()
        try:
            if os.name == 'nt':
                os.startfile(str(target))
            elif sys.platform == 'darwin':
                subprocess.Popen(['open', str(target)])
            else:
                subprocess.Popen(['xdg-open', str(target)])
        except OSError as exc:
            raise ValueError(f'无法打开目录：{exc}')
        return {'ok': True}

    def start_offline_replay(self, path, speed=None):
        if not isinstance(path, str) or not path.strip():
            raise ValueError('请提供 .bin 原始日志路径')
        source = Path(path).expanduser()
        if not source.is_file():
            raise ValueError(f'日志文件不存在：{source}')
        with self.lock:
            candidate = Replay(source, self.store.add, self.store.reject, 0, self.record_raw)
            self.stop()
            self.store.reset('离线回放 · ' + source.name)
            candidate.base_time = self.store.start
            self.replay = candidate
            self.mode = 'replay'
            if speed is not None:
                candidate.control('speed', float(speed))
            candidate.control('play')
            return candidate.snapshot()

    def native_status(self):
        return dict(available=self.native is not None,
                    recording=self.recording_snapshot(),
                    last_decode=self.last_decode,
                    mode=self.mode,
                    can_resume_udp=bool(self._last_udp and self.mode != 'live_udp'),
                    capabilities=['save', 'record', 'decode', 'open'] if self.native is not None else [])

    def handle_native(self, action, payload):
        payload = payload if isinstance(payload, dict) else {}
        if self.native is not None:
            return self.native.handle(action, payload)
        if action == 'save':
            return self.save_cache(payload.get('path'))
        if action == 'record-start':
            return self.start_recording(payload.get('path'))
        if action == 'record-stop':
            return self.stop_recording()
        if action == 'decode':
            return self.run_offline_decode(payload.get('path'), bool(payload.get('plot', True)),
                                           payload.get('out_dir'))
        if action == 'open':
            return self.open_directory(payload.get('path'))
        if action == 'replay':
            return self.start_offline_replay(payload.get('path'), payload.get('speed'))
        if action == 'udp-resume':
            return self.resume_udp()
        if action == 'status':
            return self.native_status()
        raise ValueError(f'未知的本地快捷操作：{action}')

    def latency_snapshot(self):
        clock = time.monotonic()
        with self.lock:
            mode = self.mode
            now = self._timeline_now()
        with self.latency_lock:
            with self.store.lock:
                epoch = self.store.epoch
                ages = {d: max(0., (clock - self.store.packet_observed[d]) * 1000)
                        if d in self.store.packet_observed else None for d in ('tx', 'rx')}
                if self.latency_cache is None or epoch != self.latency_epoch or clock - self.latency_at >= 1:
                    frames = [f for f in self.store.frames if now - 6.5 <= f['t'] <= now + .1]
                else:
                    frames = None
            if frames is not None:
                frames.sort(key=lambda f: f['t'])
                self.latency_cache = estimate_follow_delay(frames, now)
                self.latency_at, self.latency_epoch = clock, epoch
            baud = 921600
            return dict(mode=mode, following=self.latency_cache, observed_age_ms=ages,
                        wire_time_ms=dict(tx=TX.size * 10 * 1000 / baud, rx=RX.size * 10 * 1000 / baud),
                        baud=baud, note='跟随滞后为估计；当前协议无法测量准确串口 RTT')

    def analysis_snapshot(self, start=None, end=None):
        with self.lock:
            now = self._timeline_now()
        end = now if end is None else end
        start = max(0., end - 10) if start is None else start
        if not all(math.isfinite(t) for t in (start, end)) or start < 0 or end <= start or end - start > 120:
            raise ValueError('分析窗口必须是有效的 0–120 秒区间')
        frames = self.store.measurement_frames(end, end - start)
        result = response_summary(frames, start, end)
        result['step'] = {axis: step_response(frames, start, end, axis) for axis in ('yaw', 'pitch')}
        result.update(epoch=self.store.epoch, source=self.store.source,
                      oldest_available=min((f['t'] for f in frames), default=None))
        return result

    def close(self):
        self.demo_stop.set()
        self.stop()


class ServalHTTPServer(ThreadingHTTPServer):
    daemon_threads = True
    protocol_version = 'HTTP/1.1'

    def handle_error(self, request, client_address):
        if isinstance(sys.exc_info()[1], (BrokenPipeError, ConnectionResetError, ConnectionAbortedError)):
            return
        super().handle_error(request, client_address)


NATIVE_ACTIONS = {
    '/api/native/save': 'save',
    '/api/native/record/start': 'record-start',
    '/api/native/record/stop': 'record-stop',
    '/api/native/decode': 'decode',
    '/api/native/open': 'open',
    '/api/native/replay': 'replay',
    '/api/native/udp/resume': 'udp-resume',
}


def create_server(app, host='127.0.0.1', port=8765):
    return ServalHTTPServer((host, port), make_handler(app))


def make_handler(app):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_args):
            pass

        def respond(self, body, mime='application/json; charset=utf-8', status=200, extra=None):
            if not isinstance(body, bytes):
                body = json.dumps(body, allow_nan=False).encode()
            self.send_response(status)
            self.send_header('Content-Type', mime)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.send_header('X-Content-Type-Options', 'nosniff')
            for key, value in (extra or {}).items():
                self.send_header(key, value)
            self.end_headers()
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def write_chunk(self, data):
            self.wfile.write(f'{len(data):X}\r\n'.encode() + data + b'\r\n')

        def stream_events(self, query):
            qs = parse_qs(query)
            try:
                since = max(0, int(qs.get('since', ['0'])[0]))
            except ValueError:
                return self.respond({'error': '无效游标'}, status=400)
            lite = qs.get('lite', ['0'])[0] == '1'
            self.send_response(200)
            self.send_header('Content-Type', 'text/event-stream; charset=utf-8')
            self.send_header('Cache-Control', 'no-cache')
            self.send_header('X-Accel-Buffering', 'no')
            self.send_header('Transfer-Encoding', 'chunked')
            self.end_headers()
            self.close_connection = True
            interval = 1. / max(20., min(240., float(getattr(app, 'push_hz', 60.))))
            with app.store.lock:
                epoch = app.store.epoch
                backlog = app.store.seq != since
            sent_at = 0.
            try:
                self.write_chunk(b'retry: 500\n\n')
                state = app.snapshot(since, lite=lite) if backlog else None
                while True:
                    if state is None:
                        now = time.monotonic()
                        wait = interval if not sent_at else max(.001, min(interval, sent_at + interval - now))
                        state = app.stream_event(since, wait, lite=lite)
                    changed = state['cursor'] != since or state.get('epoch') != epoch
                    if changed:
                        delay = sent_at + interval - time.monotonic() if sent_at else 0.
                        if delay > 0:
                            time.sleep(delay)
                            state = app.snapshot(since, lite=lite)
                            changed = state['cursor'] != since or state.get('epoch') != epoch
                        if changed:
                            since, epoch = state['cursor'], state.get('epoch')
                            payload = json.dumps(state, allow_nan=False, separators=(',', ':')).encode()
                            self.write_chunk(b'id: ' + str(since).encode() +
                                             b'\nevent: data\ndata: ' + payload + b'\n\n')
                            sent_at = time.monotonic()
                        state = None
                        continue
                    if time.monotonic() - sent_at >= 1.:
                        self.write_chunk(b': keepalive\n\n')
                        sent_at = time.monotonic()
                    state = None
            except (BrokenPipeError, ConnectionResetError, OSError):
                return

        def native_action(self, path):
            action = NATIVE_ACTIONS.get(path)
            if action is None:
                return self.send_error(404)
            try:
                length = int(self.headers.get('Content-Length', '0'))
                if not 0 <= length <= 1024 * 1024:
                    raise ValueError('请求过长')
                payload = {}
                if length:
                    if not self.headers.get('Content-Type', '').startswith('application/json'):
                        self.close_connection = True
                        return self.respond({'error': '需要 application/json'}, status=415)
                    payload = json.loads(self.rfile.read(length))
                    if not isinstance(payload, dict):
                        raise ValueError('请求必须是对象')
                result = app.handle_native(action, payload)
            except FileExistsError as exc:
                return self.respond({'error': str(exc)}, status=409)
            except (ValueError, OSError, ImportError, RuntimeError, TypeError) as exc:
                return self.respond({'error': str(exc)}, status=400)
            if isinstance(result, dict) and result.get('cancelled'):
                return self.respond(result)
            if action in ('record-start', 'record-stop'):
                if isinstance(result, dict) and 'recording' in result:
                    return self.respond(result)
                return self.respond({'recording': result})
            return self.respond({} if result is None else result)

        def do_GET(self):
            parsed = urlparse(self.path)
            if parsed.path == '/api/stream':
                return self.stream_events(parsed.query)
            if parsed.path == '/api/native/status':
                return self.respond(app.native_status())
            if parsed.path == '/api/data':
                qs = parse_qs(parsed.query)
                try:
                    since = max(0, int(qs.get('since', ['0'])[0]))
                except ValueError:
                    return self.respond({'error': '无效游标'}, status=400)
                return self.respond(app.snapshot(since, lite=qs.get('lite', ['0'])[0] == '1'))
            if parsed.path == '/api/latency':
                return self.respond(app.latency_snapshot())
            if parsed.path == '/api/analysis':
                query = parse_qs(parsed.query)
                try:
                    start = float(query['start'][0]) if 'start' in query else None
                    end = float(query['end'][0]) if 'end' in query else None
                    return self.respond(app.analysis_snapshot(start, end))
                except ValueError as exc:
                    return self.respond({'error': str(exc)}, status=400)
            if parsed.path == '/api/export.csv':
                return self.respond(app.store.export(), 'text/csv; charset=utf-8',
                                    extra={'Content-Disposition': 'attachment; filename="serval-telemetry.csv"'})
            if parsed.path in ('/', '/index.html', '/app.js', '/native.js', '/style.css'):
                name = 'index.html' if parsed.path == '/' else parsed.path[1:]
                mime = {'html': 'text/html', 'js': 'text/javascript', 'css': 'text/css'}[name.rsplit('.', 1)[1]]
                return self.respond((WEB / name).read_bytes(), mime + '; charset=utf-8')
            name = parsed.path[1:]
            if re.fullmatch(r'[A-Za-z0-9_-]+\.(?:js|css|html|png|svg|ico|jpg|jpeg|woff2?|map)', name) and (WEB / name).is_file():
                mime = {'html': 'text/html', 'js': 'text/javascript', 'css': 'text/css',
                        'png': 'image/png', 'svg': 'image/svg+xml', 'ico': 'image/x-icon',
                        'jpg': 'image/jpeg', 'jpeg': 'image/jpeg', 'woff': 'font/woff',
                        'woff2': 'font/woff2', 'map': 'application/json'}[name.rsplit('.', 1)[1]]
                return self.respond((WEB / name).read_bytes(), mime + '; charset=utf-8')
            self.send_error(404)

        def do_POST(self):
            origin = self.headers.get('Origin')
            if origin and origin != 'http://' + self.headers.get('Host', ''):
                self.close_connection = True
                return self.respond({'error': '拒绝跨站串口操作'}, status=403)
            path = urlparse(self.path).path
            if path in NATIVE_ACTIONS:
                return self.native_action(path)
            if app.demo:
                self.close_connection = True
                return self.respond({'error': '演示模式不载入其他数据'}, status=409)
            upload = None
            try:
                length = int(self.headers.get('Content-Length', '0'))
                if self.path == '/api/replay/file':
                    if not 1 <= length <= 128 * 1024 * 1024:
                        self.close_connection = True
                        raise ValueError('请选择 128 MB 以内的原版 RMSE .bin 日志；大文件可用 --replay')
                    upload = tempfile.TemporaryDirectory(prefix='serval-replay-')
                    tmp = Path(upload.name) / 'capture.bin'
                    remaining = length
                    with tmp.open('wb') as output:
                        while remaining:
                            chunk = self.rfile.read(min(65536, remaining))
                            if not chunk:
                                raise ValueError('日志上传不完整')
                            output.write(chunk)
                            remaining -= len(chunk)
                    result = app.start_replay(tmp, upload, unquote(self.headers.get('X-File-Name', 'capture.bin')))
                    upload = None
                    return self.respond(result)
                if not self.headers.get('Content-Type', '').startswith('application/json'):
                    self.close_connection = True
                    return self.respond({'error': '需要 application/json'}, status=415)
                if not 0 <= length <= 4096:
                    self.close_connection = True
                    raise ValueError('请求过长')
                args = json.loads(self.rfile.read(length))
                if not isinstance(args, dict):
                    raise ValueError('请求必须是对象')
                if self.path == '/api/stop':
                    app.stop()
                    return self.respond({'mode': app.mode})
                if self.path == '/api/replay/control':
                    return self.respond(app.replay_control(args.get('action'), args.get('speed')))
                self.send_error(404)
            except FileExistsError as exc:
                self.respond({'error': str(exc)}, status=409)
            except (ValueError, OSError, ImportError, RuntimeError, TypeError) as exc:
                self.respond({'error': str(exc)}, status=400)
            finally:
                if upload:
                    upload.cleanup()
    return Handler


def main():
    for stream in (sys.stdout, sys.stderr):
        if hasattr(stream, 'reconfigure'):
            stream.reconfigure(encoding='utf-8')
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument('--demo', action='store_true', help='仅显示模拟数据')
    modes.add_argument('--replay', metavar='FILE', help='离线回放 RMSE .bin 日志')
    modes.add_argument('--udp', metavar='PORT', type=int, help='接收 SVL1/SVF1 二进制 UDP 遥测')
    parser.add_argument('--source-ip', metavar='IP', default=None, help='只接受指定 IPv4 来源的 UDP')
    parser.add_argument('--push-hz', type=float, default=60., metavar='HZ', help='SSE 推送率 (20–240 Hz)')
    parser.add_argument('--capacity', type=int, default=60000, metavar='N', help='波形缓存帧数')
    parser.add_argument('--http-port', type=int, default=8765)
    parser.add_argument('--host', default='127.0.0.1', help='HTTP 监听地址')
    parser.add_argument('--open', action='store_true', help='自动打开浏览器')
    args = parser.parse_args()
    if args.source_ip and not args.udp:
        parser.error('--source-ip 需要同时指定 --udp')
    try:
        app = Application(args.demo, push_hz=args.push_hz, capacity=args.capacity)
    except (ValueError, OSError) as exc:
        parser.exit(1, f'初始化失败：{exc}\n')
    httpd = None
    try:
        httpd = create_server(app, args.host, args.http_port)
        if args.replay:
            app.start_replay(args.replay)
        elif args.udp:
            state = app.start_udp('0.0.0.0', args.udp, args.source_ip)
            print(f"UDP telemetry: listening on 0.0.0.0:{state['port']}", flush=True)
        url = f'http://127.0.0.1:{args.http_port}'
        print(f'Serval | {app.store.source}\nOpen {url}\nCtrl+C to exit.', flush=True)
        if args.open:
            webbrowser.open(url)
        httpd.serve_forever(poll_interval=.2)
    except (OSError, ValueError, ImportError, RuntimeError) as exc:
        parser.exit(1, f'无法启动：{exc}\n')
    except KeyboardInterrupt:
        pass
    finally:
        app.close()
        if httpd:
            httpd.server_close()


if __name__ == '__main__':
    main()
