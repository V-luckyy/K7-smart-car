#!/usr/bin/env python3
# k7_camera/capture_calibration.py
# 棋盘格标定图采集脚本：低延迟浏览器预览 + SSH 终端回车保存。
# 物理左目默认对应原始拼接图右半幅；保存仍为完整分辨率 PNG。

import argparse
from datetime import datetime, timedelta, timezone
from itertools import count
from pathlib import Path
import os
import select
import sys
import threading
import time

import cv2
import http.server
import socketserver

VIDEO_DEV = 73
WIDTH, HEIGHT = 3840, 1080
STREAM_WIDTH = 1280
STREAM_JPEG_QUALITY = 85

# 只保留最近一帧。慢客户端恢复发送后直接取最新帧，跳过排队的旧帧。
frame_condition = threading.Condition()
latest_frame = None
latest_frame_seq = 0
stopping = threading.Event()


class ThreadedServer(socketserver.ThreadingTCPServer):
    allow_reuse_address = True
    daemon_threads = False
    block_on_close = True


class MjpegHandler(http.server.BaseHTTPRequestHandler):
    def do_GET(self):
        self.send_response(200)
        self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
        self.send_header('Cache-Control', 'no-store, no-cache, must-revalidate')
        self.send_header('Pragma', 'no-cache')
        self.end_headers()

        try:
            self.connection.settimeout(2.0)
            last_seq = -1
            while not stopping.is_set():
                with frame_condition:
                    frame_condition.wait_for(
                        lambda: latest_frame is not None
                        and (latest_frame_seq != last_seq or stopping.is_set()),
                        timeout=1.0,
                    )
                    if stopping.is_set():
                        break
                    frame = latest_frame
                    seq = latest_frame_seq

                if frame is None or seq == last_seq:
                    continue
                last_seq = seq

                width = min(STREAM_WIDTH, frame.shape[1])
                height = max(1, round(frame.shape[0] * width / frame.shape[1]))
                preview = cv2.resize(
                    frame, (width, height), interpolation=cv2.INTER_AREA
                )
                ok, encoded = cv2.imencode(
                    '.jpg', preview,
                    [cv2.IMWRITE_JPEG_QUALITY, STREAM_JPEG_QUALITY],
                )
                if not ok:
                    continue

                packet = (
                    b'--frame\r\nContent-Type: image/jpeg\r\n\r\n'
                    + encoded.tobytes()
                    + b'\r\n'
                )
                self.wfile.write(packet)
        except (BrokenPipeError, ConnectionResetError, TimeoutError, OSError):
            pass

    def log_message(self, *args):
        pass


def split_physical_eyes(frame, actual_w, left_half="right"):
    if frame.ndim < 2 or actual_w != frame.shape[1] or actual_w % 2:
        raise ValueError('双目原始帧宽度必须为偶数且与实际宽度一致')
    first = frame[:, :actual_w // 2]
    second = frame[:, actual_w // 2:]
    if left_half == 'left':
        return first, second
    return second, first


def new_capture_dir(parent=None):
    """每次启动独占一个北京时间命名的采集目录，避免复用旧照片。"""
    root = Path(parent).expanduser().resolve() if parent else Path(__file__).resolve().parent / "data"
    root.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now(timezone(timedelta(hours=8))).strftime("capture_%Y%m%d_%H%M%S")
    for number in count():
        folder = root / (stamp if number == 0 else f"{stamp}_{number:02d}")
        try:
            folder.mkdir()
        except FileExistsError:
            continue
        (folder / "left").mkdir()
        (folder / "right").mkdir()
        return folder


def save_pair(frame, actual_w, left_dir, right_dir, idx, left_half):
    left, right = split_physical_eyes(frame, actual_w, left_half)
    paths = []
    for side, folder, image in (("left", left_dir, left), ("right", right_dir, right)):
        path = Path(folder) / f"{side}_{idx:03d}.png"
        ok, encoded = cv2.imencode(".png", image)
        if not ok:
            raise OSError(f"PNG 编码失败：{path}")
        with path.open("xb") as stream:
            stream.write(encoded)
        paths.append(path)
    print(f"[{idx:03d}] 已保存 {paths[0]} 和 {paths[1]}", flush=True)


def stdin_ready():
    return bool(select.select([sys.stdin], [], [], 0)[0])


def configure_exposure(cap, exposure):
    # V4L2 菜单值：3 自动曝光时间，1 手动。set 返回成功仍须读回核对。
    def apply(prop, value, name):
        ok = cap.set(prop, value)
        actual = cap.get(prop)
        if not ok or actual != value:
            raise RuntimeError(
                f"{name}设置失败：请求 {value}，读回 {actual}，set={ok}"
            )

    apply(cv2.CAP_PROP_AUTO_EXPOSURE, 3 if exposure is None else 1, "曝光模式")
    if exposure is not None:
        apply(cv2.CAP_PROP_EXPOSURE, exposure, "手动曝光值")


def open_stereo_capture(device, eye_size, fps, pixel_format, *, latest_only=False):
    width, height = eye_size
    cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
    if not cap.isOpened():
        raise RuntimeError(f'无法打开 /dev/video{device}，请检查摄像头连接')

    fourcc = cv2.VideoWriter_fourcc(*pixel_format)
    cap.set(cv2.CAP_PROP_FOURCC, fourcc)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 2 * width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    cap.set(cv2.CAP_PROP_FPS, fps)
    try:
        buffer_ok = latest_only and cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    except cv2.error:
        buffer_ok = False

    actual_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    actual_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    actual_fourcc = int(cap.get(cv2.CAP_PROP_FOURCC))
    actual_format = ''.join(
        chr((actual_fourcc >> shift) & 255) for shift in range(0, 32, 8)
    )
    if (actual_w, actual_h, actual_format) != (2 * width, height, pixel_format):
        cap.release()
        raise RuntimeError(
            f'相机模式不匹配：实际 {actual_w}x{actual_h} {actual_format!r}，'
            f'要求 {2 * width}x{height} {pixel_format}'
        )

    actual_fps = cap.get(cv2.CAP_PROP_FPS)
    print(
        f'/dev/video{device} {actual_w}x{actual_h} {actual_format}, '
        f'请求 {fps:g} fps，驱动报告 {actual_fps:g} fps；'
        f'单帧缓冲设置：{buffer_ok}', flush=True
    )
    return cap


def main():
    global latest_frame, latest_frame_seq

    ap = argparse.ArgumentParser()
    ap.add_argument('--auto', type=float, default=0.0,
                    help='自动采集间隔（秒）；0 表示手动回车抓帧')
    ap.add_argument("-o", "--out", default=None,
                    help="采集父目录（默认脚本旁 data/），每次新建北京时间子目录，从 000 编号")
    ap.add_argument('--dev', type=int, default=VIDEO_DEV,
                    help='V4L2 设备号（默认 73）')
    ap.add_argument("--bind", default="0.0.0.0", help="预览监听地址，SSH 转发用 127.0.0.1")
    ap.add_argument('--port', type=int, default=8888,
                    help='预览流 HTTP 端口（默认 8888）')
    ap.add_argument('--warmup', type=float, default=2.0,
                    help='预热秒数，让自动曝光收敛')
    ap.add_argument('--exposure', type=float, default=None,
                    help='手动曝光值（单位因驱动而异）')
    ap.add_argument('--fps', type=float, default=30.0,
                    help='请求相机帧率（默认 30）')
    ap.add_argument('--fourcc', choices=('MJPG', 'YUYV'), default='MJPG',
                    help='相机像素格式（默认 MJPG）')
    ap.add_argument('--left-half', choices=('left', 'right'), default='right',
                    help='包含物理左目的原始半幅；遮挡测试确认后设置')
    args = ap.parse_args()

    if args.auto < 0 or args.warmup < 0 or args.fps <= 0:
        ap.error('--auto/--warmup 不能为负数，--fps 必须大于 0')

    out_dir = new_capture_dir(args.out)
    left_dir = str(out_dir / "left")
    right_dir = str(out_dir / "right")
    idx = 0

    cap = open_stereo_capture(args.dev, (WIDTH // 2, HEIGHT), args.fps, args.fourcc, latest_only=True)
    actual_w = WIDTH
    print(
        f'物理左目对应原始{args.left_half}半幅；输出目录：{os.path.abspath(out_dir)}',
        flush=True,
    )

    try:
        configure_exposure(cap, args.exposure)
    except Exception:
        cap.release()
        raise
    if args.exposure is not None:
        print(f"已核对手动曝光值 {args.exposure}", flush=True)
    else:
        print(f"已核对自动曝光模式 3；预热 {args.warmup:.1f}s...", flush=True)
        warmup_end = time.monotonic() + args.warmup
        while time.monotonic() < warmup_end:
            ok, _ = cap.read()
            if not ok:
                time.sleep(0.01)
        print('预热完成', flush=True)

    stopping.clear()
    server = ThreadedServer((args.bind, args.port), MjpegHandler)
    server_thread = threading.Thread(
        target=server.serve_forever, kwargs={'poll_interval': 0.2}, daemon=True
    )
    server_thread.start()
    print(
        f'浏览器预览：http://{args.bind}:{args.port}/；'
        'SSH 端口转发后在电脑浏览器打开', flush=True
    )
    if args.auto > 0:
        print(f'自动模式：每 {args.auto:g}s 保存一对；输入 q 回车退出', flush=True)
    else:
        print('手动模式：回车保存当前帧，输入 q 回车退出', flush=True)

    last_capture = time.monotonic()
    failures = 0
    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                failures += 1
                if failures >= 30:
                    raise RuntimeError('连续 30 次读取相机帧失败')
                time.sleep(0.01)
                continue
            failures = 0
            if frame.shape[:2] != (HEIGHT, WIDTH):
                raise RuntimeError(
                    f'相机返回尺寸异常：{frame.shape[1]}x{frame.shape[0]}'
                )

            # VideoCapture 返回的新数组不会再被修改，发布引用即可，避免每帧复制约 12 MB。
            with frame_condition:
                latest_frame = frame
                latest_frame_seq += 1
                frame_condition.notify_all()

            now = time.monotonic()
            should_capture = False
            if args.auto > 0:
                should_capture = now - last_capture >= args.auto
            elif stdin_ready():
                line = sys.stdin.readline()
                if not line or line.strip().lower() == 'q':
                    break
                should_capture = True

            if should_capture:
                save_pair(
                    frame, actual_w, left_dir, right_dir, idx, args.left_half
                )
                idx += 1
                last_capture = now
    finally:
        stopping.set()
        with frame_condition:
            frame_condition.notify_all()
        server.shutdown()
        server.server_close()
        server_thread.join()
        cap.release()
        print(f'本次保存 {idx} 组，下一张编号 {idx}，结束。',
              flush=True)


if __name__ == '__main__':
    main()