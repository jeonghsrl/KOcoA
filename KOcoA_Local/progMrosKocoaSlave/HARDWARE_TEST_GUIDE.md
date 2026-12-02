# KOcoA Slave 実機確認手順書

`progMrosKocoaSlave` を実機に書き込み、関節・車輪・ROS 2トピックが仕様（`specKocoaSlave.md`）どおりに動くことを確認する手順。

Masterと組み合わせた確認は `progMrosKocoaMaster/HARDWARE_TEST_GUIDE.md` の「結合確認」を参照すること。本書の確認をすべて終えてから行う。

## 1. 確認の流れ

| 段階 | 内容 | 本書の章 |
|---|---|---|
| 1 | 事前準備（ID設定、可動範囲の計測） | 3 |
| 2 | 書き込みと初期化の確認 | 4 |
| 3 | micro-ROS接続の確認 | 5 |
| 4 | 状態トピックの確認 | 6 |
| 5 | 関節の指令確認（首→グリッパー→アーム） | 7 |
| 6 | 車輪・`/cmd_vel`・`/odom` の確認 | 8 |
| 7 | 安全機能の確認 | 9 |

各段階で問題があれば、次へ進まずに原因を解消する。

## 2. 安全上の注意

- 周囲に人や障害物がない状態で行う。非常時にすぐDynamixelの電源を切れるようにしておく。
- 起動するとアーム・グリッパー・首のトルクがONになり、その場の姿勢を保持する。
- 指令を送ると、関節は `profileVel = 300`（約69 rpm）の速さで動く。**初回の確認では `dxlrobot_v1_0_5.cpp` の `profileVel` を 50 程度に下げておくことを推奨する。**
- 車輪の確認は、**移動体を台に載せて車輪を浮かせた状態**で行う。
- 指令角度は小さな値（±10°程度）から始め、問題がないことを確かめてから大きくする。

## 3. 事前準備

### 3.1 必要なもの

- KOcoA Slave本体、OpenCR、Dynamixel用電源、USBケーブル
- Arduino IDE 1.8.19（OpenCRボードパッケージ 1.5.2、micro_ros_arduino 2.0.7 humble）
- ROS 2 Humble が入ったPC（Ubuntu）と micro-ROS Agent
- Dynamixel Wizard 2.0（IDの確認・設定用）

### 3.2 Dynamixel ID の確認

Dynamixel Wizard 2.0 で、全モーターのIDが次の表と一致し、重複がないことを確認する。通信速度は 1 Mbps。

| 関節 | モジュール | ID | Operating Mode（ファームウェアが設定） |
|---|---|---|---|
| J1～J6 | 左アーム | 1～6 | Extended Position (4) |
| J7 | 左グリッパー | 7 | Extended Position (4) |
| J8～J13 | 右アーム | 11～16 | Extended Position (4) |
| J14 | 右グリッパー | 17 | Extended Position (4) |
| J15～J16 | 首（yaw, pitch） | 21～22 | Extended Position (4) |
| J17～J18 | 左右車輪 | 31～32 | Velocity (1) |

- 車輪（ID 31, 32）は、Wizard で Drive Mode の Reverse を**設定しない**こと。回転方向はファームウェアの `ReverseMode_J17/J18` で合わせる（8.2）。

### 3.3 可動範囲の計測（推奨）

グリッパー・首の可動範囲は仮の値になっている。先に `joint_range_measurement_slave` で可動範囲を計測し、`dxlrobot_v1_0_5.h` の `MinAng_Jn` / `MaxAng_Jn` に反映しておく（同フォルダの `EXECUTION_GUIDE.md` 参照）。

### 3.4 設定値の確認

`dxlrobot_v1_0_5.h` と `avatarRos2Lib.h` の次の値を確認する。仮の値のまま進める場合は、記録表に「仮値」と記入しておく。

| 項目 | ファイル | 現在の値 |
|---|---|---|
| `USE_LEFT_ARM` / `USE_RIGHT_ARM` / `USE_GRIPPER` / `USE_HEAD` / `USE_MOBILE_BASE` | `dxlrobot_v1_0_5.h` | すべて 1（搭載していないモジュールは 0 にする。`specKocoaSlave.md` 1.1） |
| `OffsetDxlAng_J7, J14～J16` | `dxlrobot_v1_0_5.h` | 180（仮値） |
| `MinAng/MaxAng_J7, J14～J16` | `dxlrobot_v1_0_5.h` | 仮値 |
| `MinVel/MaxVel_J17, J18` | `dxlrobot_v1_0_5.h` | ±150 deg/s（仮値） |
| `WHEEL_RADIUS_M` / `WHEEL_TREAD_M` | `avatarRos2Lib.h` | 0.050 m / 0.300 m（仮値） |

## 4. 書き込みと初期化の確認

### 4.1 書き込み

1. アーム・首を基準姿勢（`OffsetDxlAng_Jn` を設定したときの姿勢）に合わせ、落下しないよう支える。
2. Arduino IDEで `progMrosKocoaSlave.ino` を開き、ボード `OpenCR Board`、Bootloader `OpenCR Bootloader` を選ぶ。
3. 「検証」でコンパイルエラーがないことを確認してから書き込む。

### 4.2 初期化メッセージの確認

micro-ROSとシリアルモニタは同じUSBポートを使うため、**初期化の確認はAgentを起動する前に**シリアルモニタ（115200 bps）で行う。Agentがない状態では、初期化の最後（`ros2Setup()`）で停止するが、トルクONで姿勢を保持するので問題ない。

1. シリアルモニタを開いた状態でOpenCRのリセットボタンを押す。
2. 次を確認する。

| 確認項目 | 期待する表示 |
|---|---|
| 全18軸の応答 | `ID n found.`（高い短音）が ID 1～7, 11～17, 21, 22, 31, 32 の18個。`not found`（低い長音）がない |
| 位置制御関節の設定 | `Safe initialization completed for ID n` が16個（ID 31, 32 以外） |
| 車輪の設定 | `Secceed to set mode:1` が2回（ID 31, 32） |
| 初期化完了 | `Initilizing Finish` |
| 現在角度 | `J1(ID 1) posraw.n: ... ang.n: ...` が J1～J18 分。基準姿勢なら J1～J16 の `ang.n` が0付近 |
| 接続数 | `Connected joints: 18 / 18` |

- 一部の関節が `not found` でも、Slaveは接続されている関節だけで起動する。指令を受け取ると接続されている関節だけが動き、未接続の関節を含むモジュールの状態トピックは配信されない。車輪が片側だけ接続されている場合は、`/cmd_vel` でその車輪だけが回る（その場で旋回する）ので注意する。全関節を使う場合は、`not found` の関節の配線・電源・ID設定を確認する。
- `initialization failed -> not used (torque OFF)` → 応答はあるが初期化に失敗。その関節はトルクOFFのまま使われない。
- `Dynamixel initialization failed: no joint is connected.` と低音3回 → 1軸も応答していない。電源・配線・通信速度を確認する。
- 基準姿勢なのに `ang.n` が大きくずれている → `OffsetDxlAng_Jn` / `ReverseMode_Jn` を見直す。

3. シリアルモニタを閉じる。

## 5. micro-ROS 接続の確認

1. PCでAgentを起動する（OpenCRのポートが `/dev/ttyACM0` の場合）。

   ```bash
   # Docker を使う場合
   docker run -it --rm -v /dev:/dev --privileged --net=host \
     microros/micro-ros-agent:humble serial --dev /dev/ttyACM0 -b 115200
   # ビルド済み Agent を使う場合
   ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyACM0 -b 115200
   ```

2. Agentが起動した状態でOpenCRのリセットボタンを押す。初期化に十数秒かかる。
3. Agentに `session established` と表示されることを確認する。
4. 別の端末で確認する。

   ```bash
   ros2 node list          # /kocoa_slave_node があること
   ros2 topic list         # 下表のトピックがすべてあること
   ```

| 種類 | トピック |
|---|---|
| 指令（subscribe） | `/left_arm/cmd_deg` `/right_arm/cmd_deg` `/gripper/cmd_deg` `/head/cmd_deg` `/cmd_vel` |
| 状態（publish） | `/left_arm/state_deg` `/right_arm/state_deg` `/left_gripper/state_deg` `/right_gripper/state_deg` `/head/state_deg` `/odom` |

- ノードが見つからない場合：Agentを先に起動してからOpenCRをリセットしたか、ポート名が正しいか、PCとAgentの `ROS_DOMAIN_ID` が同じかを確認する。

## 6. 状態トピックの確認

```bash
ros2 topic hz /left_arm/state_deg      # 約50 Hz
ros2 topic echo /left_arm/state_deg    # [J1..J6]
ros2 topic echo /right_arm/state_deg   # [J8..J13]
ros2 topic echo /left_gripper/state_deg
ros2 topic echo /right_gripper/state_deg
ros2 topic echo /head/state_deg        # [yaw, pitch]
ros2 topic echo /odom
```

| 確認項目 | 期待する結果 |
|---|---|
| 配信周期 | 各状態トピックが約50 Hz（`/odom` も同程度） |
| 要素数 | アーム6、首2、グリッパーは単一値 |
| 値 | 4.2で表示された `ang.n` を四捨五入した値と一致 |
| `/odom` | 車輪が止まっていれば位置・速度とも0付近で変化しない |

## 7. 関節の指令確認

### 7.1 起動時の姿勢保持

起動直後、指令の初期値は各関節の現在角度になっている。最初に1つのモジュールへ指令を送っても、**他のモジュールが動かない**ことを確認する（7.2で首に指令したとき、アーム・グリッパーが動かないこと）。

### 7.2 首（最初に確認する）

```bash
ros2 topic pub --once /head/cmd_deg std_msgs/msg/Int32MultiArray "{data: [10, 0]}"   # yaw +10°
ros2 topic pub --once /head/cmd_deg std_msgs/msg/Int32MultiArray "{data: [0, 10]}"   # pitch +10°
ros2 topic pub --once /head/cmd_deg std_msgs/msg/Int32MultiArray "{data: [0, 0]}"    # 戻す
```

| 確認項目 | 期待する結果 |
|---|---|
| 動作 | 指定した軸だけが動く |
| 方向 | +方向が想定どおり（逆なら `ReverseMode_Jn` とWizardのDrive Mode設定を見直す） |
| 状態値 | `/head/state_deg` が指令値に一致する |
| 他モジュール | アーム・グリッパーが動かない（7.1） |

### 7.3 可動範囲の制限

可動範囲外の値を送り、範囲端で止まることを確認する（例：首 yaw の `MaxAng_J15` = 60°）。

```bash
ros2 topic pub --once /head/cmd_deg std_msgs/msg/Int32MultiArray "{data: [90, 0]}"
# → yaw は 60° で止まる。/head/state_deg が 60 になる
ros2 topic pub --once /head/cmd_deg std_msgs/msg/Int32MultiArray "{data: [0, 0]}"
```

### 7.4 要素数不足の指令の破棄

```bash
ros2 topic pub --once /head/cmd_deg std_msgs/msg/Int32MultiArray "{data: [10]}"
# → 何も動かない（要素数2未満は破棄）
```

### 7.5 グリッパー

```bash
ros2 topic pub --once /gripper/cmd_deg std_msgs/msg/Int32MultiArray "{data: [10, 0]}"   # 左 J7
ros2 topic pub --once /gripper/cmd_deg std_msgs/msg/Int32MultiArray "{data: [0, 10]}"   # 右 J14
ros2 topic pub --once /gripper/cmd_deg std_msgs/msg/Int32MultiArray "{data: [0, 0]}"
```

左右が入れ替わっていないこと、開閉方向が想定どおりであることを確認する。

### 7.6 左右アーム

1関節ずつ、+10° を送って動きを確認し、0° に戻す。配列の位置と関節の対応に注意する。

```bash
# 左アーム J1 のみ +10°（配列は [J1, J2, J3, J4, J5, J6]）
ros2 topic pub --once /left_arm/cmd_deg std_msgs/msg/Int32MultiArray "{data: [10, 0, 0, 0, 0, 0]}"
ros2 topic pub --once /left_arm/cmd_deg std_msgs/msg/Int32MultiArray "{data: [0, 0, 0, 0, 0, 0]}"
# 右アーム J8 のみ +10°（配列は [J8, J9, J10, J11, J12, J13]）
ros2 topic pub --once /right_arm/cmd_deg std_msgs/msg/Int32MultiArray "{data: [10, 0, 0, 0, 0, 0]}"
ros2 topic pub --once /right_arm/cmd_deg std_msgs/msg/Int32MultiArray "{data: [0, 0, 0, 0, 0, 0]}"
```

- `MinAng_Jn` が 0 より大きい関節（例：J4 は 0～110°）では、0° を送ると範囲端で止まる。必要に応じて範囲内の値に置き換える。
- 全12関節について、動いた関節・方向・`/left_arm/state_deg`（`/right_arm/state_deg`）の値を記録表に記入する。

## 8. 車輪・`/cmd_vel`・`/odom` の確認

**移動体を台に載せ、車輪を浮かせた状態で行う。**

### 8.1 前進・後退

```bash
# 前進 0.05 m/s を 10 Hz で送り続ける（Ctrl+C で停止）
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.05}}"
```

| 確認項目 | 期待する結果 |
|---|---|
| 回転方向 | 左右の車輪とも前進方向に回る |
| 回転速度 | 約57 deg/s（0.05 m/s ÷ 半径0.05 m）。約6秒で1回転 |
| `/odom` | `pose.pose.position.x` が増加、`twist.twist.linear.x` が約0.05 |

`linear.x: -0.05` で後退も確認する。

### 8.2 回転方向が逆のとき

- 片方の車輪だけ逆 → その車輪の `ReverseMode_J17`（左）または `ReverseMode_J18`（右）を `-1` にする。
- 両方とも逆 → 両方を `-1` にする。
- 左右が入れ替わっている → ID 31（左）、32（右）の配線・ID設定を確認する。

変更後は書き込み直して 8.1 からやり直す。`ReverseMode` は速度指令と `/odom` の両方に反映される。

### 8.3 旋回

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{angular: {z: 0.3}}"
```

- 左車輪が後退方向、右車輪が前進方向に回る（上から見て反時計回り＝`angular.z` 正）。
- `/odom` の `twist.twist.angular.z` が約0.3、向き（`orientation.z`）が変化する。

### 8.4 速度上限と比率縮小

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}, angular: {z: 0.5}}"
```

- 速い方の車輪（右）が約150 deg/s（約2.4秒で1回転）で頭打ちになる。
- 左右の速度比が保たれる（左は右の約 (0.3−0.075)/(0.3+0.075) = 0.6 倍）。

### 8.5 オドメトリの距離確認（床で行う）

安全を確認したうえで移動体を床に下ろし、前進 0.05 m/s で20秒走らせる（約1 m）。

1. 実際の移動距離をメジャーで測る。
2. `/odom` の `position.x` と比べる。
3. ずれが大きい場合は `WHEEL_RADIUS_M` を「現在値 × 実測距離 ÷ odom距離」に修正する。
4. その場で1回転（`angular.z` を指定）させ、`/odom` の向きと実際の回転角を比べる。ずれる場合は `WHEEL_TREAD_M` を調整する。

## 9. 安全機能の確認

| 確認項目 | 手順 | 期待する結果 |
|---|---|---|
| `/cmd_vel` 途絶時の停止 | 8.1 の `ros2 topic pub -r 10` を Ctrl+C で止める | 約0.5秒以内に車輪が止まる |
| Agent切断時の停止 | 車輪を回している状態でAgentを停止する | 約0.5秒以内に車輪が止まる。アームは姿勢を保持する |
| 未接続の関節がある状態での起動 | 左アーム J6（ID 6）のケーブルを外した状態で起動する | ID 6 が `not found`、`Connected joints: 17 / 18` で起動する。`/left_arm/cmd_deg` を送ると J1～J5 だけが動く。`/left_arm/state_deg` は配信されない。他のモジュールは通常どおり動く |
| 車輪が片側だけ接続された状態での起動（車輪を浮かせて行う） | 右車輪（ID 32）のケーブルを外した状態で起動する | `/cmd_vel` を送ると左車輪だけが回り、送るのをやめると0.5秒以内に止まる。`/odom` は配信されない。アーム・首は通常どおり動く |

> ケーブルの抜き差しは、必ずDynamixelの電源を切ってから行うこと。

## 10. 確認結果記録表

| 章 | 項目 | 結果（OK/NG） | 備考 |
|---|---|---|---|
| 4.2 | 全18軸の応答・初期化完了（`Connected joints: 18 / 18`） | | |
| 4.2 | 基準姿勢での J1～J16 の角度 | | |
| 5 | ノード・トピックの存在 | | |
| 6 | 状態トピックの周期・値 | | |
| 7.1 | 起動時の姿勢保持 | | |
| 7.2 | 首 yaw / pitch の動作・方向 | | |
| 7.3 | 可動範囲の制限 | | |
| 7.4 | 要素数不足の指令の破棄 | | |
| 7.5 | 左右グリッパーの動作・方向 | | |
| 7.6 | 左アーム J1～J6 の動作・方向 | | |
| 7.6 | 右アーム J8～J13 の動作・方向 | | |
| 8.1 | 前進・後退の方向・速度 | | |
| 8.1 | `/odom` の前進量 | | |
| 8.3 | 旋回の方向・`/odom` の向き | | |
| 8.4 | 速度上限と比率縮小 | | |
| 8.5 | 車輪半径・トレッドの補正値 | | 補正後の値を記入 |
| 9 | `/cmd_vel` 途絶時の停止 | | |
| 9 | Agent切断時の停止 | | |

確認日：　　　　　　確認者：　　　　　　ファームウェア：`progMrosKocoaSlave`（dxlrobot_v1_0_5 / dynamixelSdkHsrlLib_v0_3_1）

## 11. よくあるトラブル

| 症状 | 確認すること |
|---|---|
| `ID n not found` | 配線、電源、ID、通信速度（1 Mbps）。その関節は動かず、そのモジュールの状態トピックは配信されない |
| Agentにつながらない | Agentを先に起動したか。シリアルモニタを閉じたか。ポート名・`ROS_DOMAIN_ID` |
| 指令を送っても動かない | 要素数が足りているか（アーム6、グリッパー2、首2）。トピック名の綴り |
| 関節が途中で止まる | `MinAng_Jn` / `MaxAng_Jn` の範囲で制限されていないか |
| 車輪がすぐ止まる | `/cmd_vel` を `--once` で送っていないか（0.5秒で停止する）。`-r 10` で送り続ける |
| `/odom` の距離・角度がずれる | `WHEEL_RADIUS_M` / `WHEEL_TREAD_M` の補正（8.5） |
