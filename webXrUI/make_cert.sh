#!/bin/bash
# 自己署名証明書を作る（WebXR と wss:// に必要）
# 使い方: ./make_cert.sh 192.168.1.50   ← ロボット側PCのIPアドレス
IP=${1:?"使い方: ./make_cert.sh <このPCのIPアドレス>"}
cd "$(dirname "$0")"
mkdir -p certs
openssl req -x509 -newkey rsa:2048 -nodes -days 825 \
  -keyout certs/key.pem -out certs/cert.pem \
  -subj "/CN=$IP" -addext "subjectAltName=IP:$IP"
echo "certs/cert.pem と certs/key.pem を作成しました（IP: $IP）"
