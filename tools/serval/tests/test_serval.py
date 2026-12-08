"""Run: python -m unittest discover -s tools/serval -v"""
import csv
import io
import math
import threading
import time
import unittest

from monitor import Store
from lib.protocol import RX, TX, StreamDecoder, crc16, decode_frame


def packet(direction='rx'):
    if direction == 'rx':
        raw = RX.pack(b'SP', 1, 1, 0, 0, 0, .25, .5, -.1, -.2, 26, 42, 1, 0)
    else:
        raw = TX.pack(b'SP', 1, .3, .6, .7, -.2, -.3, -.4, 3, 0)
    return raw[:-2] + crc16(raw[:-2]).to_bytes(2, 'little')


def wait_until(predicate, timeout=3):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(.005)
    raise AssertionError('Timed out waiting for condition')


class ProtocolTests(unittest.TestCase):
    def test_wire_layout_crc_and_values(self):
        self.assertEqual((RX.size, TX.size), (44, 30))
        self.assertEqual(crc16(b'123456789'), 0x6f91)
        direction, rx = decode_frame(packet())
        self.assertEqual(direction, 'rx')
        self.assertAlmostEqual(rx['yaw'], .25)
        self.assertAlmostEqual(rx['pitch'], -.1)
        self.assertEqual(rx['bullet_count'], 42)
        self.assertEqual(rx['enemy_color'], 1)
        self.assertEqual(rx['q_norm'], 1)
        self.assertEqual(rx['q_yaw'], 0)
        direction, tx = decode_frame(packet('tx'))
        self.assertEqual(direction, 'tx')
        self.assertAlmostEqual(tx['pitch_acc'], -.4)
        self.assertEqual(tx['target_id'], 3)

    def test_fragmentation_noise_and_crc_recovery(self):
        frames, errors = [], []
        parser = StreamDecoder('rx', lambda *args: frames.append(args), errors.append)
        good = packet()
        corrupt = good[:-1] + bytes([good[-1] ^ 0xff])
        stream = b'noiseS' + corrupt + b'noise' + good + good
        for byte in stream:
            parser.feed(bytes([byte]))
        self.assertEqual(len(frames), 2)
        self.assertTrue(errors)

    def test_nonfinite_values_rejected(self):
        raw = TX.pack(b'SP', 1, math.nan, 0, 0, 0, 0, 0, 1, 0)
        raw = raw[:-2] + crc16(raw[:-2]).to_bytes(2, 'little')
        with self.assertRaisesRegex(ValueError, 'NaN'):
            decode_frame(raw)

    def test_store_retention_cursor_and_csv(self):
        store = Store('test', capacity=2)
        for value in range(3):
            store.add('rx', {'yaw': value})
        snap = store.snapshot(0)
        self.assertEqual(snap['dropped'], 1)
        self.assertEqual([f['seq'] for f in snap['frames']], [2, 3])
        self.assertEqual(store.snapshot(3)['frames'], [])
        rows = list(csv.DictReader(io.StringIO(store.export().decode('utf-8-sig'))))
        self.assertEqual([r['yaw'] for r in rows], ['1', '2'])
        store.reset('new')
        self.assertEqual(store.snapshot(3)['epoch'], 1)
        self.assertFalse(store.snapshot(3)['latest'])
        store.add('rx', {'yaw': 4})
        self.assertEqual(store.snapshot(0)['dropped'], 0)


if __name__ == '__main__':
    unittest.main()
