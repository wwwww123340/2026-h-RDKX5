#!/usr/bin/env python3
"""Read-only visual monitor bridge: send hybrid ball results as JSON lines on a serial port.

Intended for the RDK X5 debug UART (/dev/ttyS0, 115200 8N1). This program only
reads camera/BPU results and writes text lines; it never touches the motor.
Lines start with ``BALL `` so the PC can ignore kernel/getty console messages.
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
import argparse
import json
import os
import sys
import time

from vision.vision_stream import stream
from vision.preview_mjpeg import PreviewServer


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--device', default='/dev/ttyS0', help='serial character device')
    ap.add_argument('--rate', type=float, default=20., help='maximum lines per second (1..30)')
    ap.add_argument('--seconds', type=float, default=0., help='run time, 0 runs until interrupted')
    ap.add_argument('--profile', choices=('auto', 'medium', 'short'), default='medium')
    ap.add_argument('--out', default='/tmp/serial_report', help='vision_stream log prefix')
    ap.add_argument('--preview-port', type=int, default=8765,
                    help='HTTP MJPEG preview port, 0 disables preview')
    ap.add_argument('--preview-fps', type=int, default=8, help='preview encode rate (1..30)')
    ap.add_argument('--preview-width', type=int, default=800)
    ap.add_argument('--preview-height', type=int, default=450)
    ap.add_argument('--preview-quality', type=int, default=65)
    args = ap.parse_args()
    if not 1 <= args.rate <= 30:
        ap.error('--rate must be within 1..30')
    if args.seconds < 0:
        ap.error('--seconds must be >= 0')
    interval = 1. / args.rate
    preview = None
    if args.preview_port:
        try:
            preview = PreviewServer(args.preview_port, args.preview_fps, args.preview_width,
                                    args.preview_height, args.preview_quality)
            preview.start()
            print(f'preview http port {args.preview_port} rate {args.preview_fps} fps', flush=True)
        except Exception as exc:
            preview = None
            print(f'preview disabled: {exc}', file=sys.stderr, flush=True)
    fd = os.open(args.device, os.O_WRONLY | os.O_NOCTTY)
    start = time.monotonic()
    last = -1e9
    sent = 0
    try:
        with stream(args.out, hybrid=True, profile=args.profile) as read:
            while not args.seconds or time.monotonic() - start < args.seconds:
                item = read()
                if preview is not None:
                    preview.submit(item)
                now = time.monotonic()
                if now - last < interval * .85:
                    continue
                last = now
                x = item.x if item.status == 'ok' else None
                rec = {
                    'seq': item.seq,
                    't': round(now - start, 3),
                    'x': None if x is None else round(float(x), 2),
                    'v': None if item.velocity is None else round(float(item.velocity), 1),
                    'status': item.status,
                }
                line = 'BALL ' + json.dumps(rec, separators=(',', ':')) + '\n'
                try:
                    os.write(fd, line.encode('utf-8'))
                except OSError as exc:
                    print(f'serial write failed: {exc}', file=sys.stderr, flush=True)
                    return 1
                sent += 1
    except KeyboardInterrupt:
        pass
    finally:
        if preview is not None:
            preview.stop()
        os.close(fd)
    print(f'sent {sent} lines in {time.monotonic() - start:.1f}s', flush=True)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
