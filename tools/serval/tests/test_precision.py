import json
import csv
import io
import math
from pathlib import Path
import struct
import tempfile
import unittest
from monitor import Application
from lib.protocol import decode_frame, crc16
from lib.recording import HEADER, MAGIC, Recorder, Replay
from .test_serval import packet, wait_until


def log_record(direction, payload, ns=0, seq=17, status=3):
    return HEADER.pack(MAGIC, 0 if direction == 'tx' else 1, status,
                       len(payload), ns, seq, 0) + payload


class PrecisionTests(unittest.TestCase):
    def test_field_offsets_tiny_values_sign_and_float32_roundtrip(self):
        # Populate independent offsets rather than using the decoder's packet struct.
        raw=bytearray(30);raw[:3]=b'SP\x01';raw[27]=9
        cases={'yaw':(3,-3.1415925),'yaw_vel':(7,1.234567e-8),'yaw_acc':(11,-12345.25),
               'pitch':(15,-0.00000012),'pitch_vel':(19,0.125),'pitch_acc':(23,65536.5)}
        for offset,value in cases.values():struct.pack_into('<f',raw,offset,value)
        struct.pack_into('<H',raw,28,crc16(raw[:28]))
        _,values=decode_frame(raw)
        values=json.loads(json.dumps(values))
        for name,(offset,_) in cases.items():
            self.assertEqual(struct.pack('<f',values[name]),bytes(raw[offset:offset+4]))
            # Nine significant decimal digits must preserve every float32 bit.
            self.assertEqual(struct.pack('<f',float(format(values[name],'.9g'))),bytes(raw[offset:offset+4]))

    def test_rx_all_fields_and_unsigned_counter(self):
        raw=bytearray(44);raw[:3]=b'SP\x01'
        names=['qw','qx','qy','qz','yaw','yaw_vel','pitch','pitch_vel','bullet_speed']
        values=[.5,-.5,.5,-.5,-math.pi,1e-7,-.12345,-.004,25.5]
        for i,value in enumerate(values):struct.pack_into('<f',raw,3+4*i,value)
        struct.pack_into('<H',raw,39,65535);raw[41]=0
        struct.pack_into('<H',raw,42,crc16(raw[:42]))
        _,decoded=decode_frame(raw)
        for i,name in enumerate(names):
            self.assertEqual(struct.pack('<f',decoded[name]),bytes(raw[3+4*i:7+4*i]))
        self.assertEqual(decoded['bullet_count'],65535)
        self.assertEqual(decoded['enemy_color'],0)

    def test_original_nanoseconds_preserved_and_io_failed_tx_excluded_from_measurement(self):
        with tempfile.TemporaryDirectory() as folder:
            p=Path(folder)/'capture.bin'
            raw=bytearray(30);raw[:3]=b'SP\x01'
            struct.pack_into('<H',raw,28,crc16(raw[:28]))
            ns=12345678901234567
            p.write_bytes(log_record('tx',raw,ns=ns,status=5))
            app=Application()
            try:
                app.start_replay(p)
                wait_until(lambda:len(app.store.packets)==1)
                item=app.store.packet_snapshot('tx',1)['packets'][0]
                self.assertEqual(item['log_time_ns'],str(ns))
                self.assertTrue(item['crc_ok'])
                self.assertEqual(len(app.store.frames),0)
                self.assertEqual(app.store.errors['record_status'],1)
            finally:app.close()

    def test_csv_retains_original_log_time_and_full_float_value(self):
        with tempfile.TemporaryDirectory() as folder:
            p=Path(folder)/'capture.bin'
            raw=bytearray(30);raw[:3]=b'SP\x01'
            struct.pack_into('<f',raw,3,1.23456789e-8)
            struct.pack_into('<H',raw,28,crc16(raw[:28]))
            ns=12345678901234567
            p.write_bytes(log_record('tx',raw,ns=ns,seq=78))
            app=Application()
            try:
                app.start_replay(p)
                wait_until(lambda:len(app.store.frames)==1)
                row=next(csv.DictReader(io.StringIO(app.store.export().decode('utf-8-sig'))))
                self.assertEqual(row['original_log_time_ns'],str(ns))
                self.assertEqual(row['log_sequence'],'78')
                self.assertEqual(struct.pack('<f',float(row['yaw'])),bytes(raw[3:7]))
            finally:app.close()

    def test_recording_replay_pause_speed_restart_and_truncated_tail(self):
        with tempfile.TemporaryDirectory() as folder:
            p = Path(folder) / 'rec.bin'
            rec = Recorder(p)
            stamp = rec.start
            rec.add('tx', packet('tx'), stamp, True)
            rec.add('rx', packet('rx'), stamp + .01, True)
            bad = packet('rx')[:-2] + b'\x00\x00'
            rec.add('rx', bad, stamp + .02, False)
            rec.close()
            from save import decode_serial_log as dec
            tx, rx, info = dec.decode(str(p))
            self.assertEqual((len(tx), len(rx)), (1, 2))
            self.assertEqual(info['crc_bad'], 1)

            rep_path = Path(folder) / 'rep.bin'
            with rep_path.open('wb') as f:
                for i in range(3):
                    pkt = packet('rx')
                    f.write(HEADER.pack(MAGIC, 1, 3, len(pkt), i * 40_000_000, i, 0) + pkt)
                f.write(b'RM')
            frames = []
            replay = Replay(rep_path, lambda *x: frames.append(x), lambda _: None, 100)
            try:
                self.assertEqual(replay.truncated_bytes, 2)
                replay.control('speed', 4)
                replay.control('play')
                wait_until(lambda: len(frames) == 3)
                self.assertAlmostEqual(frames[-1][2], 100.08)
                replay.control('pause')
                self.assertFalse(replay.snapshot()['playing'])
                replay.control('restart')
                wait_until(lambda: len(frames) == 6)
            finally:
                replay.close()

    def test_lite_snapshot_preserves_float32_and_compact_tuple_shape(self):
        app = Application()
        try:
            _, tx_vals = decode_frame(bytes.fromhex(
                '535001' + struct.pack('<6fB', 0.12345679, 0.0, 0.0, -0.25, 0.0, 0.0, 5).hex()
            )[:-2] + b'\x00\x00') if False else (None, None)
            raw = bytearray(30)
            raw[:3] = b'SP\x01'
            raw[27] = 5
            struct.pack_into('<f', raw, 3, 0.12345679)
            struct.pack_into('<f', raw, 15, -0.25)
            struct.pack_into('<H', raw, 28, crc16(raw[:28]))
            _, values = decode_frame(raw)
            app.store.add_record('tx', bytes(raw), exact_t=1.25, crc_ok=True, values=values,
                                 status=3, log_seq=1, log_ns=1_250_000_000, notify=False)
            snap = app.snapshot(0, lite=True)
            self.assertTrue(snap['lite'])
            self.assertEqual(len(snap['frames']), 1)
            seq, t, dir_int, mode, yaw, pitch = snap['frames'][0]
            self.assertEqual((seq, t, dir_int, mode), (1, 1.25, 0, 1))
            self.assertEqual(struct.pack('<f', yaw), bytes(raw[3:7]))
            self.assertEqual(struct.pack('<f', pitch), bytes(raw[15:19]))
            self.assertNotIn('bridge', snap)
            self.assertNotIn('config', snap)
        finally:
            app.close()

    def test_offline_decode_selftest_and_time_slicing(self):
        from save import decode_serial_log as dec
        with tempfile.TemporaryDirectory() as folder:
            dec.selftest(folder)
            out = Path(folder)
            self.assertTrue((out / 'tx.csv').is_file())
            self.assertTrue((out / 'rx.csv').is_file())
            self.assertTrue((out / 'aligned_errors.csv').is_file())
            self.assertTrue((out / 'report.json').is_file())
            report = json.loads((out / 'report.json').read_text(encoding='utf-8'))
            self.assertEqual(report['link']['rx_crc_bad'], 1)
            self.assertGreater(report['tracking']['yaw']['samples'], 200)
            self.assertGreaterEqual(len(report['steps_detected']), 1)
            tx_rows, rx_rows, _ = dec.decode(str(out / 'selftest.bin'))
            sub_tx, sub_rx = dec.filter_time_window(tx_rows, rx_rows, 0.5, 1.5)
            self.assertTrue(all(0.5 <= r['t_s'] <= 1.5 for r in sub_tx))
            self.assertTrue(all(0.5 <= r['t_s'] <= 1.5 for r in sub_rx))

    def test_udp_source_ingest_batch_and_include_detail_toggle(self):
        from lib.live_udp import PREFIX
        from lib.recording import HEADER, MAGIC
        from lib.udp_source import UdpSource
        from monitor import Store

        store = Store('udp-test')
        src = UdpSource(store, '127.0.0.1', 0, '127.0.0.1')
        try:
            tx_pkt = bytearray(30)
            tx_pkt[:3] = b'SP\x01'
            struct.pack_into('<f', tx_pkt, 3, 0.25)
            struct.pack_into('<H', tx_pkt, 28, crc16(tx_pkt[:28]))
            rx_pkt = bytearray(44)
            rx_pkt[:3] = b'SP\x01'
            struct.pack_into('<f', rx_pkt, 3, 1.0)
            struct.pack_into('<f', rx_pkt, 19, 0.2)
            struct.pack_into('<H', rx_pkt, 42, crc16(rx_pkt[:42]))
            dgram = (
                PREFIX.pack(b'SVL1', 99)
                + HEADER.pack(MAGIC, 0, 3, 30, 10_000_000, 0, 0) + bytes(tx_pkt)
                + HEADER.pack(MAGIC, 1, 3, 44, 12_000_000, 0, 0) + bytes(rx_pkt)
            )
            count = src.ingest(dgram, peer='127.0.0.1', now=1.0)
            self.assertEqual(count, 2)
            lite_snap = src.snapshot(include_detail=False)
            self.assertNotIn('detail', lite_snap)
            self.assertEqual(lite_snap['records'], 2)
            full_snap = src.snapshot(include_detail=True)
            self.assertIn('detail', full_snap)
        finally:
            src.close()


if __name__=='__main__':unittest.main()
