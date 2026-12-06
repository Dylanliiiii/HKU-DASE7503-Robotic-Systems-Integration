"""Paired QR decoding on identical full-resolution frames for the preview UI."""
from collections import deque
import statistics
import math
import threading
import time

import cv2
from camera_scan.decoder import QrDecoder


class ClassicQrDecoder:
    """Original baseline retained only for explicit comparison sessions."""
    def __init__(self):
        self.detector = cv2.QRCodeDetector()

    def decode(self, image):
        found, texts, _, _ = self.detector.detectAndDecodeMulti(image)
        values = [text for text in texts if text] if found else []
        if not values:
            text, _, _ = self.detector.detectAndDecode(image)
            if text:
                values = [text]
        return list(dict.fromkeys(values))


class QrComparison:
    def __init__(self, model_dir=None):
        self.opencv = ClassicQrDecoder()
        self.wechat = QrDecoder(model_dir)
        self.condition = threading.Condition()
        self.pending = None
        self.busy = False
        self.stopping = False
        self.last_submit = 0.0
        self.generation = 0
        self.sequence = 0
        self.history = deque(maxlen=30)
        self.latest = None
        self.worker = threading.Thread(target=self.run, daemon=True)
        self.worker.start()

    def submit(self, frame, stamp):
        now = time.monotonic()
        with self.condition:
            if self.busy or self.pending is not None or now - self.last_submit < 0.5:
                return
            self.last_submit = now
            self.pending = (frame.copy(), stamp, now, self.generation)
            self.condition.notify()

    def decode_pair(self, frame, order):
        result = {}
        for name in order:
            start = time.perf_counter()
            error = ''
            try:
                if name == 'opencv':
                    texts = self.opencv.decode(frame)
                else:
                    texts = self.wechat.decode(frame)
                texts = list(dict.fromkeys(text for text in texts if text))
            except Exception as exc:
                texts, error = [], str(exc)
            result[name] = dict(texts=texts, ms=round((time.perf_counter()-start)*1000, 1),
                                error=error)
        return result

    def run(self):
        # Warm both implementations once; warm-up is excluded from UI statistics.
        import numpy as np
        self.decode_pair(np.full((720, 1280, 3), 255, np.uint8), ('opencv', 'wechat'))
        while True:
            with self.condition:
                self.condition.wait_for(lambda: self.pending is not None or self.stopping)
                if self.stopping:
                    return
                frame, stamp, captured, generation = self.pending
                self.pending = None
                self.busy = True
                order = ('opencv', 'wechat') if self.sequence % 2 == 0 else ('wechat', 'opencv')
            pair = self.decode_pair(frame, order)
            with self.condition:
                if generation == self.generation:
                    self.sequence += 1
                    self.latest = dict(sequence=self.sequence, stamp=stamp,
                                       captured=captured, results=pair)
                    self.history.append(pair)
                self.busy = False

    def reset(self):
        with self.condition:
            self.generation += 1
            self.sequence = 0
            self.history.clear()
            self.latest = None
            self.pending = None

    def snapshot(self):
        with self.condition:
            output = dict(enabled=True, samples=len(self.history), total=self.sequence,
                          age=None, results=None, stats={})
            if self.latest:
                output.update(age=round(time.monotonic()-self.latest['captured'], 2),
                              stamp=self.latest['stamp'], results=self.latest['results'])
            for name in ('opencv', 'wechat'):
                rows = [pair[name] for pair in self.history]
                latencies = sorted(row['ms'] for row in rows)
                output['stats'][name] = dict(
                    hits=sum(bool(row['texts']) for row in rows),
                    errors=sum(bool(row['error']) for row in rows),
                    median_ms=round(statistics.median(latencies), 1) if rows else None,
                    p95_ms=latencies[max(0, math.ceil(len(rows)*0.95)-1)] if rows else None)
            return output

    def close(self):
        with self.condition:
            self.stopping = True
            self.condition.notify_all()
        self.worker.join(timeout=5)
