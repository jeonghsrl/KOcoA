# KOcoA トピックビューア

Windows PC のブラウザで、KOcoA Master / Slave の ROS 2 トピックを確認するアプリ。Windows 側に ROS 2 は不要。

```
OpenCR(Master) ─USB─ Raspberry Pi（micro-ROS Agent + rosbridge）─┐
                                                                  ├─ LAN ─ Windows PC（ブラウザ：kocoa_topic_viewer.html）
OpenCR(Slave)  ─USB─ micro-ROS Agent（同じ LAN・同じ ROS_DOMAIN_ID）┘
```

- Raspberry Pi で動かす **rosbridge** が、ROS 2 のトピックを WebSocket（ポート 9090）でブラウザに中継する。
- Slave のトピックも同じ ROS 2 ネットワーク上にあれば、Master の Raspberry Pi の rosbridge 1 つで両方見られる。

## 表示できるもの

| 画面 | 内容 |
|---|---|
| 関節角度 | J1～J16 の **指令（Master の `/xxx/cmd_deg`）** と **状態（Slave の `/xxx/state_deg`）** を並べて表示し、差（指令−状態）が 5° 以上なら色付き |
| `/cmd_vel` | Master のジョイスティックから作った移動指令（linear.x、angular.z） |
| `/odom` | Slave の車輪オドメトリ（位置 x / y、向き yaw、速度） |
| 受信状況 | KOcoA の全トピックの周期 [Hz]・最終受信からの時間・状態（受信中 / 停止 / 未受信） |
| トピック一覧 | ROS 2 上のすべてのトピック。行をクリックすると中身（JSON）を表示する |

受信が 1 秒以上止まったトピックの値は薄く表示する。

## 1. Raspberry Pi 側の環境構築（最初に1回）

Master の micro-ROS Agent を動かしている Raspberry Pi（ROS 2 Humble の例）で行う。

```bash
sudo apt update
sudo apt install ros-humble-rosbridge-suite
```

- ファイアウォール（ufw）を有効にしている場合は、ポートを開ける：`sudo ufw allow 9090/tcp`
- Raspberry Pi の IP アドレスを確認しておく：`hostname -I`

### Slave のトピックも見るための条件

Slave の micro-ROS Agent を別の機器で動かしている場合は、次をそろえる。

- Master の Raspberry Pi と同じ LAN（同じサブネット）につなぐ。
- 両方の機器で `ROS_DOMAIN_ID` を同じ値にする（設定していなければどちらも 0 で同じ）。
- `ROS_LOCALHOST_ONLY` を 1 にしていないこと。

確認方法：Master の Raspberry Pi で `ros2 topic list` を実行し、`/left_arm/state_deg` などの Slave のトピックが出ればよい。

## 2. 起動（毎回）

Raspberry Pi で、端末を2つ開いてそれぞれ実行する。

```bash
# 端末1：micro-ROS Agent（今までどおり。デバイス名は環境に合わせる）
source /opt/ros/humble/setup.bash
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyACM0

# 端末2：rosbridge（WebSocket サーバー、ポート 9090）
source /opt/ros/humble/setup.bash
ros2 launch rosbridge_server rosbridge_websocket_launch.xml
```

rosbridge の起動ログに `Rosbridge WebSocket server started on port 9090` と出れば準備完了。

## 3. Windows PC での使い方

1. `kocoa_topic_viewer.html` を **Chrome または Edge** で開く（ダブルクリックでよい。インストール不要）。
2. 上の欄に `ws://<Raspberry Pi の IP アドレス>:9090` を入れて「接続」（例：`ws://192.168.1.50:9090`）。
   - 入れた URL はブラウザに記憶され、次回から自動で入る。
   - 接続が切れると、3 秒ごとに自動で再接続する。
3. Master / Slave を起動すると、関節角度と受信状況が更新される。
4. ほかのトピックを見たいときは、「トピック一覧」の「一覧を更新」を押し、見たいトピックの行をクリックする。

## うまくいかないとき

| 症状 | 確認すること |
|---|---|
| 「接続できません」「再接続待ち…」のまま | rosbridge が起動しているか。IP アドレスとポート（9090）が正しいか。Windows PC と Raspberry Pi が同じ LAN にあるか（`ping <IP>`）。ufw でポートを閉じていないか |
| Master のトピックが「未受信」 | micro-ROS Agent が起動していて、OpenCR とつながっているか（Raspberry Pi で `ros2 topic list`）。そのモジュールの搭載設定（`USE_xxx`）が 1 か |
| Slave のトピックだけ「未受信」 | Master の Raspberry Pi の `ros2 topic list` に Slave のトピックが出るか（出なければ「Slave のトピックも見るための条件」を確認） |
| `ros2 topic echo` では見えるのに、アプリでは「未受信」 | rosbridge の QoS が送信側と合っていない可能性がある（Slave の関節状態は best effort）。`sudo apt upgrade` で rosbridge を新しくして試す |
| 「トピック一覧」が取得できない | `rosbridge_websocket_launch.xml` で起動しているか（一覧は同時に起動する rosapi を使う） |

## 補足

- アプリは表示だけを行い、トピックを publish することはない（ロボットは動かない）。
- 指令・状態の差は、指令の整数値と状態の整数値の差。Slave が動いている途中は差が出るのが普通で、止まった状態で差が残る関節を確認する。
- 表示しているトピック名・型・配列の順番は `specKocoaMaster.md` 第2章、`specKocoaSlave.md` 第3章と同じ。トピックを変えた場合は、`kocoa_topic_viewer.html` の `TOPICS` も直す。
