#!/usr/bin/env python3
"""Stream an Intel RealSense D400 depth cloud to the Bobcat Fix WebSocket.

Camera frame is the RealSense convention: x right, y down, z forward, meters.
The web app attaches the cloud to the cart. No hardware is required for --fake.

Windows setup is in the project README. This file imports pyrealsense2 only
for --live and --bag, so --fake runs with the standard library.
"""

from __future__ import annotations

import argparse
import base64
import hashlib
import json
import os
import socket
import struct
import sys
import time
from typing import Iterable


def frame_message(points, imu, source, stamp, cols, rows):
    return {
        "t": "realsense",
        "source": source,
        "stamp": stamp,
        "cols": cols,
        "rows": rows,
        "points": [[round(p[0], 4), round(p[1], 4), round(p[2], 4)] for p in points],
        "imu": imu,
    }


def fake_frame(stamp=0.0):
    """A wall three meters ahead, plus a small yaw rate. Used by the unit test."""
    points = []
    cols, rows = 8, 6
    for v in range(rows):
        for u in range(cols):
            points.append(((u - 3.5) * 0.12, (v - 2.5) * 0.08, 3.0))
    return frame_message(points, {"gx": 0.0, "gy": 0.0, "gz": 0.02}, "fake", stamp, cols, rows)


def downsample_depth(depth, scale, intrinsics, stride):
    """depth is a rows x cols array of uint16. Returns camera-frame points."""
    import numpy as np

    points = []
    height, width = depth.shape
    fx, fy, cx, cy = intrinsics
    for v in range(0, height, stride):
        row = depth[v]
        for u in range(0, width, stride):
            z = float(row[u]) * scale
            if z < 0.3 or z > 10.0 or not np.isfinite(z):
                continue
            x = (u - cx) * z / fx
            y = (v - cy) * z / fy
            points.append((x, y, z))
    return points


class SocketWebSocket:
    """Minimal client for one text stream. Avoids a third-party package."""

    def __init__(self, url: str):
        if not url.startswith("ws://"):
            raise SystemExit("This bridge dials ws://. Use http://127.0.0.1:8091 on the laptop.")
        rest = url[len("ws://") :]
        host_port, _, path = rest.partition("/")
        host, _, port_text = host_port.partition(":")
        self.path = "/" + path if path else "/"
        self.sock = socket.create_connection((host or "127.0.0.1", int(port_text or "80")), timeout=10)
        key = base64.b64encode(os.urandom(16)).decode()
        request = (
            f"GET {self.path} HTTP/1.1\r\n"
            f"Host: {host_port}\r\n"
            "Upgrade: websocket\r\n"
            "Connection: Upgrade\r\n"
            f"Sec-WebSocket-Key: {key}\r\n"
            "Sec-WebSocket-Version: 13\r\n\r\n"
        )
        self.sock.sendall(request.encode())
        response = b""
        while b"\r\n\r\n" not in response:
            chunk = self.sock.recv(4096)
            if not chunk:
                raise SystemExit("WebSocket handshake closed")
            response += chunk
        if b" 101 " not in response.split(b"\r\n", 1)[0]:
            raise SystemExit("WebSocket handshake refused:\n" + response.decode("utf-8", "replace"))
        accept = base64.b64encode(hashlib.sha1((key + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11").encode()).digest())
        if accept not in response:
            raise SystemExit("WebSocket accept key did not match")

    def send_text(self, text: str) -> None:
        payload = text.encode()
        header = bytearray([0x81])
        length = len(payload)
        if length < 126:
            header.append(0x80 | length)
        elif length < 65536:
            header.append(0x80 | 126)
            header.extend(struct.pack("!H", length))
        else:
            header.append(0x80 | 127)
            header.extend(struct.pack("!Q", length))
        mask = os.urandom(4)
        header.extend(mask)
        masked = bytes(b ^ mask[i % 4] for i, b in enumerate(payload))
        self.sock.sendall(header + masked)

    def close(self) -> None:
        try:
            self.sock.close()
        except OSError:
            pass


def stream_camera(bag: str | None, stride: int) -> Iterable[dict]:
    try:
        import pyrealsense2 as rs
    except ImportError as exc:
        raise SystemExit(
            "pyrealsense2 is not installed. On Windows: py -3 -m pip install pyrealsense2\n"
            "Then plug in the camera, or pass --bag a recording from the Intel RealSense Viewer."
        ) from exc
    pipeline = rs.pipeline()
    config = rs.config()
    if bag:
        config.enable_device_from_file(bag, repeat_playback=False)
    else:
        config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
        config.enable_stream(rs.stream.gyro)
        config.enable_stream(rs.stream.accel)
    import numpy as np

    profile = pipeline.start(config)
    source = "bag" if bag else "live"
    depth_sensor = profile.get_device().first_depth_sensor()
    scale = depth_sensor.get_depth_scale()
    gyro = {"gx": 0.0, "gy": 0.0, "gz": 0.0}
    stamp0 = time.time()
    try:
        while True:
            frames = pipeline.wait_for_frames(timeout_ms=5000)
            gyro_frame = frames.first_or_default(rs.stream.gyro)
            if gyro_frame:
                data = gyro_frame.as_motion_frame().get_motion_data()
                gyro = {"gx": data.x, "gy": data.y, "gz": data.z}
            depth = frames.get_depth_frame()
            if not depth:
                continue
            intr = depth.profile.as_video_stream_profile().get_intrinsics()
            image = np.asanyarray(depth.get_data())
            points = downsample_depth(image, scale, (intr.fx, intr.fy, intr.ppx, intr.ppy), stride)
            cols = max(1, image.shape[1] // stride)
            rows = max(1, image.shape[0] // stride)
            yield frame_message(points, gyro, source, time.time() - stamp0, cols, rows)
    finally:
        pipeline.stop()


def main() -> None:
    parser = argparse.ArgumentParser(description="Send RealSense depth frames to Bobcat Fix")
    parser.add_argument("--ws", default="ws://127.0.0.1:8091/signal", help="Bobcat Fix signaling socket")
    parser.add_argument("--bag", default="", help="Replay a .bag recorded in Intel RealSense Viewer")
    parser.add_argument("--live", action="store_true", help="Stream from a connected D400 camera")
    parser.add_argument("--fake", action="store_true", help="Print one synthetic frame and exit")
    parser.add_argument("--stride", type=int, default=20, help="Keep every Nth depth pixel")
    args = parser.parse_args()
    if args.fake:
        json.dump(fake_frame(), sys.stdout)
        sys.stdout.write("\n")
        return
    if not args.live and not args.bag:
        parser.error("pass --live, --bag recording.bag, or --fake")
    sock = SocketWebSocket(args.ws)
    try:
        for message in stream_camera(args.bag or None, max(1, args.stride)):
            sock.send_text(json.dumps(message))
    except KeyboardInterrupt:
        pass
    finally:
        sock.close()


if __name__ == "__main__":
    main()
