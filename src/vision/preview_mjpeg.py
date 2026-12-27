#!/usr/bin/env python3
"""Low-rate annotated MJPEG preview server for the RDK X5 ball monitor.

Recognition submits the latest Result to a background thread. Resize/annotation
and JPEG encoding happen only for preview, so the 30 fps recognition loop is
not blocked. Endpoints:
  /stream.mjpg   multipart MJPEG stream
  /snapshot.jpg  latest JPEG
"""

# Source layout: support direct scripts and unittest from src/.
import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
_SRC = _ROOT / 'src'
for _p in (str(_SRC / 'control'), str(_SRC / 'hardware'), str(_SRC / 'apps'), str(_SRC / 'tools'), str(_SRC / 'analysis')):
    if str(_p) not in _sys.path:
        _sys.path.insert(0, str(_p))
_v = str(_SRC / 'vision')
if _v not in _sys.path:
    _sys.path.append(_v)
if str(_SRC) not in _sys.path:
    _sys.path.insert(0, str(_SRC))
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2


def annotate_preview(item, width, height, quality=65):
    """Draw the recognition overlay (3 marks, ball circle, labels) on a small copy."""
    frame = item.frame
    if frame is None:
        return None
    h, w = frame.shape[:2]
    img = cv2.resize(frame, (width, height), interpolation=cv2.INTER_AREA)
    sx = width / float(w)
    sy = height / float(h)
    track = item.track
    if track is not None:
        for i, x in enumerate(track.marks):
            color = (0, 205, 255) if i == 1 else (255, 230, 120)
            y = track.edge(x)
            x2 = x + track.width * track.slope
            y2 = y - track.width
            cv2.line(img, (round(x * sx), round(y * sy)),
                     (round(x2 * sx), round(y2 * sy)), color, 2)
            cv2.putText(img, ('-50', '0 mm', '+50')[i],
                        (round(x * sx) - 18, round(y * sy + 26 * sy)), 0, .55, color, 1, cv2.LINE_AA)
    ball = item.ball
    if track is None:
        msg = 'STOP - rail missing'
    elif ball is None:
        msg = 'STOP - no valid ball'
    else:
        pos, bx, by, score = ball
        cv2.circle(img, (round(bx * sx), round(by * sy)), max(10, round(44 * sx)),
                   (255, 180, 45), 2)
        msg = f'x = {pos:+.1f} mm'
    bar_h = max(24, round(54 * sy))
    cv2.rectangle(img, (0, 0), (width, bar_h), (27, 32, 38), -1)
    cv2.putText(img, 'PREVIEW   ' + msg, (10, round(bar_h * 0.68)),
                0, .6, (255, 255, 255), 1, cv2.LINE_AA)
    if ball is not None and item.estimate is not None and item.velocity is not None:
        right = f'{item.source.upper()}   KF {item.estimate:+.1f} mm   {item.velocity:+.1f} mm/s'
        (tw, th), _ = cv2.getTextSize(right, 0, .58, 1)
        cv2.putText(img, right, (max(10, width - tw - 10), round(bar_h * 0.68)),
                    0, .58, (174, 244, 215), 1, cv2.LINE_AA)
    age = (item.done - item.stamp) * 1000.0
    foot = f'Frame {item.seq}   {item.status}   {age:.0f} ms'
    fy = height - 8
    cv2.putText(img, foot, (10, fy), 0, .55, (25, 25, 25), 3, cv2.LINE_AA)
    cv2.putText(img, foot, (10, fy), 0, .55, (245, 255, 255), 1, cv2.LINE_AA)
    ok, buf = cv2.imencode('.jpg', img, [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])
    return buf.tobytes() if ok else None


class _Handler(BaseHTTPRequestHandler):
    protocol_version = 'HTTP/1.1'

    def log_message(self, *args):
        pass

    def do_GET(self):
        pv = self.server.preview
        if self.path.startswith('/snapshot.jpg'):
            with pv.cond:
                while pv.jpeg is None and pv.running:
                    pv.cond.wait(.5)
                data = pv.jpeg
            if data is None:
                self.send_error(503, 'preview not ready')
                return
            self.send_response(200)
            self.send_header('Content-Type', 'image/jpeg')
            self.send_header('Content-Length', str(len(data)))
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Connection', 'close')
            self.end_headers()
            self.close_connection = True
            try:
                self.wfile.write(data)
            except OSError:
                pass
            return
        if self.path.startswith('/stream.mjpg') or self.path == '/':
            self.send_response(200)
            self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Connection', 'close')
            self.end_headers()
            self.close_connection = True
            last = -1
            while True:
                with pv.cond:
                    while pv.running and (pv.seq == last or pv.jpeg is None):
                        pv.cond.wait(.5)
                    if not pv.running:
                        return
                    last = pv.seq
                    data = pv.jpeg
                try:
                    self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: ' +
                                     str(len(data)).encode('ascii') + b'\r\n\r\n')
                    self.wfile.write(data)
                    self.wfile.write(b'\r\n')
                    self.wfile.flush()
                except OSError:
                    return
        self.send_error(404)


class PreviewServer:
    def __init__(self, port=8765, fps=8, width=800, height=450, quality=65):
        self.port = port
        self.fps = max(1, min(30, int(fps)))
        self.width = int(width)
        self.height = int(height)
        self.quality = int(quality)
        self.cond = threading.Condition()
        self.latest = None
        self.jpeg = None
        self.seq = 0
        self.running = False
        self.server = None
        self.encode_thread = None
        self.http_thread = None

    def start(self):
        self.running = True
        self.encode_thread = threading.Thread(target=self._encode_loop, daemon=True,
                                              name='preview-encode')
        self.encode_thread.start()
        server = ThreadingHTTPServer(('0.0.0.0', self.port), _Handler)
        server.daemon_threads = True
        server.preview = self
        self.server = server
        self.http_thread = threading.Thread(target=server.serve_forever, daemon=True,
                                            name='preview-http')
        self.http_thread.start()

    def submit(self, item):
        if not self.running or item is None:
            return
        with self.cond:
            self.latest = item
            self.cond.notify_all()

    def _encode_loop(self):
        min_dt = 1.0 / self.fps
        while True:
            with self.cond:
                while self.running and self.latest is None:
                    self.cond.wait(.2)
                if not self.running:
                    return
                item = self.latest
                self.latest = None
            t0 = time.monotonic()
            try:
                data = annotate_preview(item, self.width, self.height, self.quality)
                if data:
                    with self.cond:
                        self.jpeg = data
                        self.seq += 1
                        self.cond.notify_all()
            except Exception as exc:
                print(f'preview encode failed: {exc}', file=sys.stderr, flush=True)
            delay = min_dt - (time.monotonic() - t0)
            if delay > 0:
                time.sleep(delay)

    def stop(self):
        self.running = False
        with self.cond:
            self.cond.notify_all()
        if self.server is not None:
            try:
                self.server.shutdown()
                self.server.server_close()
            except Exception:
                pass
            self.server = None
        for t in (self.encode_thread, self.http_thread):
            if t is not None:
                t.join(timeout=1.0)
        self.encode_thread = None
        self.http_thread = None
