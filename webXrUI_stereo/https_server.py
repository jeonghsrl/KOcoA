#!/usr/bin/env python3
"""
Webページ（index.html）とステレオカメラの映像を HTTPS で配信する
  https://<このPCのIP>:8443/        … 操作ページ
  https://<このPCのIP>:8443/stream  … ステレオ映像（左右を横に並べた1枚の MJPEG）

ステレオカメラの2種類の見え方に対応する:
  (A) 1つの /dev/videoN から、左右が横に並んだ1枚の画像が出るタイプ
        python3 https_server.py --cam 0 --width 2560 --height 720
  (B) 左右のカメラが別々の /dev/videoN として見えるタイプ
        python3 https_server.py --cam 0 --cam2 2 --width 1280 --height 720
      → 2枚を横に連結して (A) と同じ「左|右」の1枚にして配信する

--width / --height は「各デバイスから取り込むサイズ」。
(A) では左右合わせた全体の幅（例: 片目 1280 なら 2560）を指定する。

必要:   sudo apt install python3-opencv
注意:   同じカメラを ROS のカメラノードが使っていると開けません（先にノードを止める）
"""
import argparse
import http.server
import os
import ssl
import threading
import time

import cv2

ap = argparse.ArgumentParser()
ap.add_argument("--cam", type=int, default=0,
                help="カメラ番号（/dev/videoN の N）。(B) の場合は左カメラ")
ap.add_argument("--cam2", type=int, default=None,
                help="(B) 左右が別デバイスの場合の右カメラ番号。省略時は (A) として扱う")
ap.add_argument("--width", type=int, default=None,
                help="取り込み幅。既定: (A) 2560 / (B) 1280")
ap.add_argument("--height", type=int, default=720)
ap.add_argument("--fps", type=int, default=30)
ap.add_argument("--quality", type=int, default=80, help="JPEG画質（下げると遅延・通信量が減る）")
ap.add_argument("--swap", action="store_true", help="左右が逆に見えるときに入れ替える")
ap.add_argument("--port", type=int, default=8443)
args = ap.parse_args()

two_devices = args.cam2 is not None
if args.width is None:
    args.width = 1280 if two_devices else 2560

here = os.path.dirname(os.path.abspath(__file__))
os.chdir(here)

latest_jpeg = None
frame_id = 0
cond = threading.Condition()


def open_camera(index):
    cap = cv2.VideoCapture(index, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))  # USBカメラの帯域対策
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
    cap.set(cv2.CAP_PROP_FPS, args.fps)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)  # 古いフレームを溜めない（遅延対策）
    if not cap.isOpened():
        print(f"[camera] /dev/video{index} を開けません。カメラ番号を確認してください。")
        return None
    print(f"[camera] /dev/video{index}: "
          f"{int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))}x{int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))}")
    return cap


def publish(frame):
    """左|右 の1枚を JPEG にして最新フレームとして保持する"""
    global latest_jpeg, frame_id
    ok, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, args.quality])
    if ok:
        with cond:
            latest_jpeg = buf.tobytes()
            frame_id += 1
            cond.notify_all()


def swap_halves(frame):
    w = frame.shape[1] // 2
    return cv2.hconcat([frame[:, w:w * 2], frame[:, :w]])


def capture_single():
    """(A) 1台から左右並びの画像がそのまま出るタイプ"""
    cap = open_camera(args.cam)
    if cap is None:
        return
    w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    if w < h * 2:
        print(f"[camera] 注意: {w}x{h} は左右並びにしては幅が狭いです。"
              f"--width に左右合わせた幅（例: 2560）を指定してください。")
    while True:
        ok, frame = cap.read()
        if not ok:
            time.sleep(0.05)
            continue
        publish(swap_halves(frame) if args.swap else frame)


def capture_pair():
    """(B) 左右が別デバイスのタイプ。各カメラを別スレッドで読み、左の新フレームごとに連結する"""
    latest = [None, None]
    new_left = threading.Event()

    def reader(slot, index):
        cap = open_camera(index)
        if cap is None:
            return
        while True:
            ok, frame = cap.read()
            if not ok:
                time.sleep(0.05)
                continue
            latest[slot] = frame
            if slot == 0:
                new_left.set()

    threading.Thread(target=reader, args=(0, args.cam), daemon=True).start()
    threading.Thread(target=reader, args=(1, args.cam2), daemon=True).start()

    while True:
        new_left.wait()
        new_left.clear()
        left, right = latest
        if left is None or right is None:
            continue
        if right.shape[:2] != left.shape[:2]:
            right = cv2.resize(right, (left.shape[1], left.shape[0]))
        publish(cv2.hconcat([right, left] if args.swap else [left, right]))


class Handler(http.server.SimpleHTTPRequestHandler):
    def do_GET(self):
        if self.path.split("?")[0] != "/stream":
            return super().do_GET()
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        last = -1
        try:
            while True:
                with cond:
                    cond.wait_for(lambda: frame_id != last, timeout=1.0)
                    if frame_id == last:
                        continue
                    jpg, last = latest_jpeg, frame_id
                self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n")
                self.wfile.write(f"Content-Length: {len(jpg)}\r\n\r\n".encode())
                self.wfile.write(jpg + b"\r\n")
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, ssl.SSLError):
            pass  # Quest側でページを閉じた

    def log_message(self, *a):
        pass


ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
ctx.load_cert_chain(os.path.join(here, "certs", "cert.pem"),
                    os.path.join(here, "certs", "key.pem"))

print("[mode] " + (f"(B) 2台を連結: 左=/dev/video{args.cam}, 右=/dev/video{args.cam2}"
                   if two_devices else f"(A) 左右並びの1台: /dev/video{args.cam}")
      + ("（左右入れ替え）" if args.swap else ""))
threading.Thread(target=capture_pair if two_devices else capture_single, daemon=True).start()
httpd = http.server.ThreadingHTTPServer(("0.0.0.0", args.port), Handler)
httpd.daemon_threads = True
httpd.socket = ctx.wrap_socket(httpd.socket, server_side=True)
print(f"Quest のブラウザで https://<このPCのIP>:{args.port}/ を開いてください（Ctrl+C で終了）")
httpd.serve_forever()
