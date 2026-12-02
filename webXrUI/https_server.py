#!/usr/bin/env python3
"""
Webページ（index.html）とUSBカメラの映像を HTTPS で配信する
  https://<このPCのIP>:8443/        … 操作ページ
  https://<このPCのIP>:8443/stream  … カメラ映像（MJPEG）

使い方: python3 https_server.py [--cam 0] [--width 1280] [--height 720] [--quality 80]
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
ap.add_argument("--cam", type=int, default=0, help="カメラ番号（/dev/videoN の N）")
ap.add_argument("--width", type=int, default=1280)
ap.add_argument("--height", type=int, default=720)
ap.add_argument("--fps", type=int, default=30)
ap.add_argument("--quality", type=int, default=80, help="JPEG画質（下げると遅延・通信量が減る）")
ap.add_argument("--port", type=int, default=8443)
args = ap.parse_args()

here = os.path.dirname(os.path.abspath(__file__))
os.chdir(here)

latest_jpeg = None
frame_id = 0
cond = threading.Condition()


def capture_loop():
    """カメラから読み続け、最新フレームだけをJPEGで保持する"""
    global latest_jpeg, frame_id
    cap = cv2.VideoCapture(args.cam, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))  # USBカメラの帯域対策
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
    cap.set(cv2.CAP_PROP_FPS, args.fps)
    if not cap.isOpened():
        print(f"[camera] /dev/video{args.cam} を開けません。--cam の番号を確認してください。")
        return
    print(f"[camera] /dev/video{args.cam}: "
          f"{int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))}x{int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))}")
    while True:
        ok, frame = cap.read()
        if not ok:
            time.sleep(0.05)
            continue
        ok, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, args.quality])
        if ok:
            with cond:
                latest_jpeg = buf.tobytes()
                frame_id += 1
                cond.notify_all()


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

threading.Thread(target=capture_loop, daemon=True).start()
httpd = http.server.ThreadingHTTPServer(("0.0.0.0", args.port), Handler)
httpd.daemon_threads = True
httpd.socket = ctx.wrap_socket(httpd.socket, server_side=True)
print(f"Quest のブラウザで https://<このPCのIP>:{args.port}/ を開いてください（Ctrl+C で終了）")
httpd.serve_forever()
