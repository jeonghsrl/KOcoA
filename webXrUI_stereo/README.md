# Meta Quest ステレオテレオペ（WebXR + rosbridge）

Meta Quest のブラウザから、頭の向きでロボットの首を、左スティックで移動体を操作し、ロボットのステレオカメラ映像をVR内に立体視で表示するシステム。Quest へのアプリのインストールは不要で、外部ライブラリも使わないためインターネット接続なしで動作する。

`webXrUI`（単眼カメラ版）との違いは映像部分だけで、ROS トピック・操作方法・証明書の扱いは同じ。

## 0. ステレオ表示のしくみ

```
 ステレオカメラ                 https_server.py               Quest（index.html）
 ┌────┐┌────┐                ┌──────────┬──────────┐      左目 ← 左半分
 │ 左 ││ 右 │  ──────────→   │    左    │    右    │  →   右目 ← 右半分
 └────┘└────┘                └──────────┴──────────┘      → 1つの立体映像に見える
                              左右並びの1枚の JPEG
```

ステレオカメラは OS からの見え方が2種類あり、どちらにも対応する。

| タイプ | `ls /dev/video*` での見え方 | 起動例 |
| --- | --- | --- |
| (A) 左右並びの1台 | 1台分（例：`video0`）。1枚の画像に左右が横に並んで出る（例：2560×720） | `--cam 0 --width 2560 --height 720` |
| (B) 左右が別デバイス | 2台分（例：`video0` と `video2`） | `--cam 0 --cam2 2 --width 1280 --height 720` |

(B) の場合はサーバー側で2枚を横に連結し、(A) と同じ「左｜右」の1枚にして配信する。どちらのタイプか分からないときは、3.4 の確認方法を参照。

## 1. 構成

```
┌──────────── Meta Quest（Quest Browser）───────────┐
│  index.html（WebXR）                               │
│   ・頭の向き → yaw / pitch [deg]                   │
│   ・左スティック → 速度                            │
│   ・左目に左、右目に右の映像を表示（立体視）       │
└──────┬──────────────────────────┬──────────────────┘
       │ wss://IP:9090            │ https://IP:8443
       │ （姿勢・速度）           │ （ページ・カメラ映像 MJPEG）
┌──────┴──────────────────────────┴──────────────────┐
│ ロボット側ノートPC（Ubuntu + ROS 2）               │
│  rosbridge_server ──→ /head/cmd_deg, /cmd_vel      │
│  https_server.py  ←── ステレオカメラ（/dev/videoN）│
└────────────────────────────────────────────────────┘
```

- 首の角度と速度指令は rosbridge（WebSocket）経由で ROS 2 トピックとして発行する。
- カメラ映像は ROS を通さず、https_server.py がステレオカメラを直接読み取り、左右並びの1枚にして配信する。
- WebXR は https でないと動かないため、ページと rosbridge の両方を自己署名証明書で暗号化する。

## 2. ファイル

| ファイル | 役割 |
| --- | --- |
| `index.html` | Quest で開く操作ページ（WebXR、姿勢・スティックの送信、ステレオ映像の立体表示） |
| `https_server.py` | index.html とステレオ映像（`/stream`、左右並びの MJPEG）を https で配信 |
| `start_teleop.sh` | rosbridge（wss, 9090番）と https_server.py をまとめて起動（引数は https_server.py に渡す） |
| `make_cert.sh` | 自己署名証明書（`certs/cert.pem`, `certs/key.pem`）を作成 |

すべて同じフォルダ（例：`~/quest_teleop`）に置く。

## 3. 構築手順（初回のみ）

### 3.1 パッケージのインストール（Humble の例）

```bash
sudo apt install ros-humble-rosbridge-suite python3-opencv
```

Jazzy の場合は `humble` を `jazzy` に読み替える。`start_teleop.sh` 内の `source /opt/ros/humble/setup.bash` も同様に変更する。

### 3.2 実行権限の付与

```bash
cd ~/quest_teleop
chmod +x make_cert.sh start_teleop.sh https_server.py
```

### 3.3 証明書の作成

ロボット側PCのIPアドレスを確認し（`ip a` など）、そのIPで証明書を作る。

```bash
./make_cert.sh 192.168.1.50
```

IPアドレスが変わったら証明書を作り直し、Quest 側でも再度許可が必要になる。DHCP の場合はルーター側でIPを固定しておくとよい。

### 3.4 カメラ番号の確認

```bash
ls /dev/video*
```

1台のカメラで `video0` と `video1` のように2つ見えることが多く、通常は偶数番号が映像。

ステレオカメラのタイプと対応解像度は次で確認できる（`sudo apt install v4l-utils`）。

```bash
v4l2-ctl --list-devices                         # 1台に映像デバイスが1つなら (A)、2つなら (B)
v4l2-ctl -d /dev/video0 --list-formats-ext      # MJPG の対応解像度
```

(A) では幅が高さの2倍以上ある解像度（例：2560×720、1280×480、3840×1080）が左右並びの映像。

## 4. 使い方

### 4.1 起動（ロボット側PC）

```bash
cd ~/quest_teleop
./start_teleop.sh --cam 0 --width 2560 --height 720     # (A) 左右並びの1台
./start_teleop.sh --cam 0 --cam2 2                      # (B) 左右が別デバイス
```

主なオプション（https_server.py にそのまま渡される）：

| オプション | 既定値 | 内容 |
| --- | --- | --- |
| `--cam` | 0 | カメラ番号（`/dev/videoN` の N）。(B) では左カメラ |
| `--cam2` | なし | (B) の右カメラ番号。指定しなければ (A) として動く |
| `--width` / `--height` | (A) 2560 / 720、(B) 1280 / 720 | 各デバイスから取り込む解像度。(A) は左右合わせた幅 |
| `--fps` | 30 | フレームレート |
| `--quality` | 80 | JPEG画質。下げると遅延・通信量が減る |
| `--swap` | なし | 左右の映像を入れ替える |
| `--port` | 8443 | ページの配信ポート |

起動時に `[mode]` と `[camera]` の行で、どちらのタイプとして何の解像度で開いたかが表示される。

ステレオは単眼の2倍の画素数になるため、遅延が気になる場合は (A) なら `--width 1280 --height 480 --quality 70`、(B) なら `--width 640 --height 480 --quality 70` などに下げる。

終了は Ctrl+C（rosbridge も一緒に終了する）。Ctrl+Z やターミナルを閉じる操作で止めると rosbridge が残るので避ける。

### 4.2 Quest 側の初回設定（証明書の許可）

1. Quest Browser で `https://192.168.1.50:9090` を開き、警告画面で「詳細」→「アクセスする」を選ぶ。
   「Can "Upgrade" only to "WebSocket"」と表示されれば成功（正常な表示）。
2. 続けて `https://192.168.1.50:8443` を開き、同様に許可する。

2回目以降は手順2のURLを開くだけでよい。ブックマークしておくと便利。

### 4.3 操作

1. ページ右上が緑の「接続中：wss://…:9090」になり、左右並びのカメラ映像のプレビューが出ることを確認する。プレビューの左半分が左カメラ、右半分が右カメラになっていること。
2. 「VRで操作を開始」を押してVRに入る。
3. VR内では正面のスクリーンに立体映像が表示される（頭に固定）。

| 操作 | 動作 |
| --- | --- |
| 頭を左右・上下に向ける | 首の yaw / pitch を送信 |
| 左グリップを握りながら左スティックを前後 | 前進・後退 |
| 左グリップを握りながら左スティックを左右 | 旋回 |
| 右コントローラの A ボタン | 今の向きを首の正面（yaw = 0）に設定し直す |
| 右コントローラの B ボタン | 3D（立体）と 2D（両目とも左カメラ）を切り替える |
| 右スティックを左右 | 視差調整。映像が1つに重なり、楽に見える位置に合わせる |
| 右スティックを押し込む | 視差調整を 0 に戻す |
| VRを終了／ヘッドセットを外す／メニューを開く | 速度 0 を送信して停止 |

VRに入っている間だけ姿勢と速度が送信される。2D画面でプレビューを見ているだけでは何も送られない。

## 5. トピック仕様

| トピック | 型 | 内容 | 周期 |
| --- | --- | --- | --- |
| `/head/cmd_deg` | `std_msgs/msg/Int32MultiArray` | `data: [yaw, pitch]`（単位：度） | 30 Hz |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | `linear.x`（前進が正）、`angular.z`（左旋回が正） | 30 Hz |

- yaw：VRに入った瞬間（または A ボタンを押した瞬間）の向きが 0。左を向くと正。範囲 ±90°。
- pitch：水平が 0。上を向くと正。範囲 −45〜+45°。
- 速度：最大 0.3 m/s、0.8 rad/s。左グリップを離すと 0。

## 6. echo の出し方（動作確認）

ROS 2 の環境を読み込んだ別ターミナルで実行する。

```bash
source /opt/ros/humble/setup.bash
ros2 topic list                     # /head/cmd_deg と /cmd_vel があるか
ros2 topic echo /head/cmd_deg std_msgs/msg/Int32MultiArray
ros2 topic echo /cmd_vel geometry_msgs/msg/Twist
```

補助コマンド：

```bash
ros2 topic info /head/cmd_deg -v    # Publisher count が 1 なら rosbridge が発行中
ros2 topic hz /cmd_vel              # 送信周期（約30 Hz）
ros2 node list                      # /rosbridge_websocket が1つだけあるか
```

- トピックは、ページが rosbridge に接続した時点で作られる（VRに入る前でも一覧に出る）。
- 値が流れるのはVRに入っている間だけ。
- 型を省略すると「型が判別できない」と言われることがあるため、型を明示するとよい。
- 初回テストはロボットのモーター電源を切った状態で、echo を見ながら向きと大きさを確認する。

## 7. 設定の変更（index.html 先頭の CONFIG）

| 項目 | 既定値 | 内容 |
| --- | --- | --- |
| `headTopic` / `cmdVelTopic` | `/head/cmd_deg` / `/cmd_vel` | 送信先トピック名 |
| `sendHz` | 30 | 送信周期 [Hz] |
| `maxLinear` / `maxAngular` | 0.3 / 0.8 | 最大速度 [m/s] / [rad/s] |
| `deadzone` | 0.12 | スティックの不感帯 |
| `requireGrip` | true | 左グリップを握っている間だけ走行 |
| `yawLimit` | 90 | yaw の制限（±度） |
| `pitchMin` / `pitchMax` | −45 / 45 | pitch の制限（度） |
| `yawSign` / `pitchSign` | 1 / 1 | ロボットの首の向きが逆なら −1 |
| `screenDistance` / `screenWidth` | 2.0 / 2.4 | VR内スクリーンの距離・幅（片目の映像の幅）[m] |
| `stereo` | true | 立体視で開始（false なら 2D で開始。B ボタンで切替） |
| `swapEyes` | false | 左右の映像を入れ替える（サーバーの `--swap` と同じ効果） |
| `convergence` | 0 | 視差調整の初期値 [m]。正で映像が手前に寄る |
| `convergenceMax` / `convergenceSpeed` | 0.15 / 0.05 | 視差調整の範囲（±m）／右スティックでの変化速度 [m/s] |

立体感はカメラの左右の間隔（基線長）とスクリーンの大きさ・距離で変わる。映像が大きすぎて目が疲れる場合は `screenWidth` を小さくするか `screenDistance` を大きくする。

rosbridge の接続先は、URL に `?ros=wss://IP:9090` を付けて上書きできる。変更後は Quest のページを再読み込みする。

## 8. エラー対策

| 症状 | 原因 | 対処 |
| --- | --- | --- |
| `https://IP:9090` で「Can "Upgrade" only to "WebSocket"」 | 正常（9090番はWebSocket専用） | そのまま 8443 番を開く |
| 「https で開いてください」と表示され VR に入れない | http で開いている | `https://IP:8443` で開く |
| ページ右上が赤い「接続できません」 | 9090番の証明書を未許可／rosbridge が起動していない | Quest で `https://IP:9090` を開いて許可。rosbridge 起動時のエラーを確認 |
| 映像は出るがトピックが出ない | 映像は rosbridge を通らないため、rosbridge 未接続でも映る | 上の「接続できません」と同じ対処 |
| 画面上の角度は変わるが echo されない | rosbridge が複数起動し、古いプロセスが 9090 番を握っている | 下の「古い rosbridge の停止」を実行 |
| `ros2 node list` に `/rosbridge_websocket` が2つ | 以前起動した rosbridge が残っている／bringup でも起動している | 同上 |
| `ros2 topic list` にトピックが出ない | echo 側ターミナルの環境違い | `source` 済みか、`ROS_DOMAIN_ID`・`ROS_LOCALHOST_ONLY` が同じか（`printenv \| grep ROS`）確認 |
| echo で型が判別できない | 型の自動判別の失敗 | 6章のように型を明示する |
| カメラ映像が出ない | カメラ番号違い／ROS のカメラノードが同じカメラを使用中 | `ls /dev/video*` で確認し `--cam` を変更。usb_cam などのノードを止める |
| 証明書の警告が毎回出る・急に接続できなくなった | PCのIPが変わった | `make_cert.sh` で作り直し、Quest で再度許可 |
| 映像の遅延が大きい | 解像度・画質が高い（ステレオは単眼の2倍） | 4.1 のように解像度・画質を下げる |
| VR内で映像が二重に見える・立体に見えない | 左右が逆／視差が合っていない | まずプレビューで左半分が左カメラか確認し、逆なら `--swap`。その上で右スティックで視差調整 |
| プレビューで同じ画像が左右に引き延ばされている・半分しか映らない | (A) なのに解像度が左右並びでない | `v4l2-ctl --list-formats-ext` で幅が高さの2倍以上の解像度を探し、`--width` / `--height` に指定する |
| (B) で片方のカメラが開けない | 同じUSBポート（ハブ）の帯域不足／番号違い | 左右を別のUSBポートに挿す。`--width 640 --height 480` に下げる。`--cam2` の番号を確認 |
| (B) で左右の動きがわずかにずれる | 2台が同期していない（別々のカメラのため） | 動きの速い場面では避けられない。可能なら (A) タイプのカメラを使う |
| 首の動きが逆 | ロボット側の角度の定義の違い | `yawSign` / `pitchSign` を −1 にする |

### 古い rosbridge の停止

```bash
ps aux | grep rosbridge             # 動いている rosbridge を確認
sudo ss -ltnp | grep 9090           # 9090番を使っているプロセス（pid）を確認
```

`ss` の結果が2行でも、同じ pid で `0.0.0.0:9090` と `[::]:9090` なら、IPv4とIPv6で待ち受けているだけなので正常。pid が違う場合や古いプロセスが残っている場合は止める。

```bash
pkill -f rosbridge_websocket
pkill -f rosapi_node
kill <pid>                          # 残っていれば個別に。止まらなければ kill -9 <pid>
                                    # root のプロセスなら先頭に sudo
ros2 daemon stop                    # ros2 node list の古い情報を消す
sudo ss -ltnp | grep 9090           # 何も表示されなければOK
./start_teleop.sh --cam 0 --width 2560 --height 720
```

止めても別の pid で復活する場合は、親プロセス（ros2 launch の respawn 設定や systemd サービス）が再起動している。`ps -fp $(ps -o ppid= -p <pid>)` で親を確認し、bringup 側の rosbridge を外すか、bringup 側に SSL 設定を加えて `start_teleop.sh` の rosbridge 起動行を削除する。

## 9. 安全上の注意

- 走行は左グリップを握っている間だけ有効（デッドマンスイッチ）。グリップを離す、VRを終了する、ヘッドセットを外す、メニューを開くと速度 0 を送る。
- Wi-Fi の切断や Quest の電源断では 0 を送れない。ロボット側の走行ノードに「一定時間（例：0.3秒）`/cmd_vel` が来なければ停止する」処理があることを必ず確認する。
- 初回はモーター電源を切った状態で echo により値を確認してから、低速で動作確認する。
- 立体視は長時間続けると目が疲れやすい。気分が悪くなったら B ボタンで 2D に切り替えるか、VR を終了して休む。
