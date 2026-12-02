# KOcoA Master 実機確認手順書

`progMrosKocoaMaster` を実機に書き込み、Masterの関節角度とジョイスティックから、仕様（`specKocoaMaster.md`）どおりにSlave用の指令トピックが生成されることを確認する手順。後半（第8章）で、MasterからSlaveを実際に動かす結合確認を行う。

結合確認の前に、Slave単体の確認（`progMrosKocoaSlave/HARDWARE_TEST_GUIDE.md`）を終えておくこと。

## 1. 確認の流れ

| 段階 | 内容 | 本書の章 |
|---|---|---|
| 1 | 事前準備（IDの書き換え、可動範囲の計測） | 3 |
| 2 | 書き込みと初期化の確認 | 4 |
| 3 | micro-ROS接続の確認 | 5 |
| 4 | 関節の指令トピックの確認（Slaveなし） | 6 |
| 5 | ジョイスティックと `/cmd_vel` の確認（Slaveなし） | 7 |
| 6 | 安全機能の確認（Slaveなし） | 7.4 |
| 7 | Master→Slave 結合確認 | 8 |

第4～6段階はSlaveを接続せずに行う。トピックの値が正しいことを確かめてから、第8章でSlaveを動かす。

## 2. 安全上の注意

- Masterは読み取り専用で、全関節のトルクはOFFのまま。アームと首は自重で落ちるため、保持台などで支える。
- 第8章の結合確認では、MasterがトピックをpublishするとSlaveが**すぐにMasterの姿勢へ動く**。開始前にMasterとSlaveの姿勢を合わせ、モジュールを1つずつ有効にして確認する（8.3）。
- 結合確認中はSlaveの周囲に人がいないことを確認し、Slaveの電源をすぐ切れるようにしておく。

## 3. 事前準備

### 3.1 必要なもの

- KOcoA Master本体、OpenCR、Dynamixel用電源、USBケーブル
- Arduino IDE 1.8.19（OpenCRボードパッケージ 1.5.2、micro_ros_arduino 2.0.7 humble）
- ROS 2 Humble が入ったPC（Ubuntu）と micro-ROS Agent
- Dynamixel Wizard 2.0（IDの確認・書き換え用）
- 第8章のみ：単体確認を終えたKOcoA Slave一式

### 3.2 Dynamixel ID の書き換え

旧Master（12関節、ID 1～12）から、IDの割り当てをSlaveと同じにした。**右アームのIDは書き換えが必要。**

| 関節 | モジュール | 新ID | 旧ID |
|---|---|---|---|
| J1～J6 | 左アーム | 1～6 | 1～6（変更なし） |
| J7 | 左グリッパー | 7 | （追加） |
| J8～J13 | 右アーム | 11～16 | **7～12** |
| J14 | 右グリッパー | 17 | （追加） |
| J15～J16 | 首（yaw, pitch） | 21～22 | （追加） |
| J17 | ジョイスティック 直進 | 31 | （追加） |
| J18 | ジョイスティック 旋回 | 32 | （追加） |

1. Dynamixel Wizard 2.0 で、旧ID 7～12 の右アームのモーターを ID 11～16 に書き換える。
   - **ID 7 は新しく左グリッパーに使う**ため、右アームのID 7 を先に別のIDに変えてから、グリッパーを接続・設定する。
   - ID 7→11、8→12、9→13、10→14、11→15、12→16 の順に、上の番号から変えると重複しにくい（12→16、11→15、…、7→11）。
2. 全18個のIDが表と一致し、重複がないことを確認する。通信速度は 1 Mbps。

### 3.3 可動範囲の計測

グリッパー・首・ジョイスティックの可動範囲は仮の値になっている。先に `joint_range_measurement_master` で全18軸の可動範囲を計測し、`dxlrobot_v1_0_5.h` の `MinAng_Jn` / `MaxAng_Jn` に反映しておく（同フォルダの `EXECUTION_GUIDE.md` 参照）。

- ジョイスティック（J17, J18）の `MinAng/MaxAng` は「この角度で最大速度」になる値。計測した可動端より少し内側の値にする。

### 3.4 設定値の確認

| 項目 | ファイル | 現在の値 |
|---|---|---|
| `USE_LEFT_ARM` / `USE_RIGHT_ARM` / `USE_GRIPPER` / `USE_HEAD` / `USE_MOBILE_BASE` | `dxlrobot_v1_0_5.h` | すべて 1（搭載していないモジュールは 0 にする。Slaveと同じ値にする。`specKocoaMaster.md` 1.1） |
| `OffsetDxlAng_J7, J14～J18` | `dxlrobot_v1_0_5.h` | 180（仮値） |
| `MinAng/MaxAng_J7, J14～J18` | `dxlrobot_v1_0_5.h` | 仮値（ジョイスティックは ±30°） |
| `JOY_DEADZONE_DEG` | `avatarRos2Lib.h` | 3° |
| `MAX_LINEAR_MPS` / `MAX_ANGULAR_RADPS` | `avatarRos2Lib.h` | 0.10 m/s / 0.20 rad/s |
| `CMD_PUB_PERIOD_MS` | `avatarRos2Lib.h` | 50 ms |

最大速度は、Slaveの車輪速度上限に収まるように決めてある（`specKocoaMaster.md` 第5章）。Slaveの車輪半径・トレッドを補正した場合は見直す。

## 4. 書き込みと初期化の確認

### 4.1 書き込み

1. アーム・首を基準姿勢（`OffsetDxlAng_Jn` を設定したときの姿勢）に、ジョイスティックを中立位置に合わせる。
2. Arduino IDEで `progMrosKocoaMaster.ino` を開き、ボード `OpenCR Board`、Bootloader `OpenCR Bootloader` を選ぶ。
3. 「検証」でコンパイルエラーがないことを確認してから書き込む。

### 4.2 初期化メッセージの確認

micro-ROSとシリアルモニタは同じUSBポートを使うため、**初期化の確認はAgentを起動する前に**シリアルモニタ（115200 bps）で行う。Agentがない状態では、初期化の最後（`ros2Setup()`）で停止する。

1. シリアルモニタを開いた状態でOpenCRのリセットボタンを押す。
2. 次を確認する。

| 確認項目 | 期待する表示 |
|---|---|
| 全18軸の応答 | `ID n found.`（高い短音）が ID 1～7, 11～17, 21, 22, 31, 32 の18個。`not found`（低い長音）がない |
| 全関節の設定 | `Safe initialization completed for ID n` が18個 |
| 接続数 | `Connected joints: 18 / 18` |
| 初期化完了 | `Initilizing Finish` |
| 現在角度 | `J1(ID 1) ang.n: ...` が J1～J18 分。`[read failed]` がない。基準姿勢・中立位置なら0付近 |
| トルク | 全関節が手で自由に動かせる（トルクOFF） |

- 一部の関節が `not found` でも、Masterは接続されている関節だけで起動する。ただし、その関節を含むモジュールの指令は送られない。全関節を使う場合は、`not found` の関節の配線・電源・ID設定を確認する。
- `initialization failed -> not used` → 応答はあるが初期化に失敗。その関節は使われない。
- `Dynamixel initialization failed: no joint is connected.` と低音3回 → 1軸も応答していない。電源・配線・通信速度を確認する。
- 基準姿勢なのに `ang.n` が大きくずれている → `OffsetDxlAng_Jn` / `ReverseMode_Jn` を見直す。

3. シリアルモニタを閉じる。

## 5. micro-ROS 接続の確認

**この段階ではSlaveを接続しない（またはSlaveの電源を切っておく）。**

1. PCでAgentを起動する（OpenCRのポートが `/dev/ttyACM0` の場合）。

   ```bash
   docker run -it --rm -v /dev:/dev --privileged --net=host \
     microros/micro-ros-agent:humble serial --dev /dev/ttyACM0 -b 115200
   # または
   ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyACM0 -b 115200
   ```

2. Agentが起動した状態でOpenCRのリセットボタンを押す。初期化に十数秒かかる。
3. 別の端末で確認する。

   ```bash
   ros2 node list     # /kocoa_master_node があること
   ros2 topic list    # /left_arm/cmd_deg /right_arm/cmd_deg /gripper/cmd_deg /head/cmd_deg /cmd_vel があること
   ros2 topic hz /left_arm/cmd_deg    # 約20 Hz
   ```

## 6. 関節の指令トピックの確認（Slaveなし）

各トピックを表示しながら、Masterの関節を1つずつ手で動かす。

```bash
ros2 topic echo /left_arm/cmd_deg    # [J1, J2, J3, J4, J5, J6]
ros2 topic echo /right_arm/cmd_deg   # [J8, J9, J10, J11, J12, J13]
ros2 topic echo /gripper/cmd_deg     # [左 J7, 右 J14]
ros2 topic echo /head/cmd_deg        # [yaw J15, pitch J16]
```

| 確認項目 | 期待する結果 |
|---|---|
| 対応 | 動かした関節に対応する要素だけが変化する（配列の位置がずれていない） |
| 方向 | Masterを動かした方向と、Slaveの同じ関節が動いてほしい方向の符号が一致する |
| 可動範囲 | 可動範囲（`MinAng/MaxAng_Jn`）を超えて動かしても、値が範囲端で止まる |
| 周期 | 各トピックが約20 Hz |

- 方向が逆の関節は、Slaveの単体確認（Slave手順書 7章）で確認した+方向と比べ、Master側の Drive Mode（Wizard）と `ReverseMode_Jn` を見直す。
- 全関節について記録表に記入する。

## 7. ジョイスティックと `/cmd_vel` の確認（Slaveなし）

```bash
ros2 topic echo /cmd_vel
```

### 7.1 中立と不感帯

| 操作 | 期待する結果 |
|---|---|
| J17, J18 とも中立 | `linear.x` = 0、`angular.z` = 0 |
| J17 を ±3° 以内で動かす | `linear.x` = 0 のまま（不感帯） |
| J18 を ±3° 以内で動かす | `angular.z` = 0 のまま（不感帯） |

### 7.2 直進（J17）

| 操作 | 期待する結果 |
|---|---|
| J17 を前進方向へ少し倒す | `linear.x` が正の小さな値 |
| J17 を前進方向の端（`MaxAng_J17`）まで倒す | `linear.x` = 0.10（`MAX_LINEAR_MPS`）で頭打ち |
| J17 を後退方向の端まで倒す | `linear.x` = −0.10 |
| J17 操作中 | `angular.z` は変化しない |

### 7.3 旋回（J18）

| 操作 | 期待する結果 |
|---|---|
| J18 を左旋回方向の端まで倒す | `angular.z` = +0.20（上から見て反時計回りが正） |
| J18 を右旋回方向の端まで倒す | `angular.z` = −0.20 |
| J18 操作中 | `linear.x` は変化しない |

- 符号が逆の場合は、Wizard で該当モーターの Drive Mode の Reverse を設定し、`ReverseMode_J17`（または `J18`）を `-1` にして、中立位置で `OffsetDxlAng` を合わせ直す。

### 7.4 読み取り失敗時の動作

> ケーブルの抜き差しは、必ずDynamixelの電源を切ってから行うこと。

| 確認項目 | 手順 | 期待する結果 |
|---|---|---|
| 未接続の関節がある状態での起動 | 首（ID 21, 22）のケーブルを外して起動する | ID 21, 22 が `not found`、`Connected joints: 16 / 18` で起動する。`/head/cmd_deg` は配信されず、他のトピックは配信される |
| 運転中の読み取り失敗 | （任意）運転中に首のモーターの電源系統だけを切れる場合に実施 | `/head/cmd_deg` の配信が止まり、他のトピックは続く |
| ジョイスティックが未接続 | ジョイスティック（ID 31, 32）のケーブルを外して起動する | `/cmd_vel` が配信され、値は常に 0 になる |

## 8. Master→Slave 結合確認

### 8.1 接続

MasterとSlaveを同じPCに接続する場合、Agentを2つ起動する。

```bash
# 端末1：Slave（例：/dev/ttyACM0）
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyACM0 -b 115200
# 端末2：Master（例：/dev/ttyACM1）
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyACM1 -b 115200
```

- どちらがどのポートかは `ls /dev/ttyACM*` で、片方ずつ接続して確認する。
- 別々のPCにつなぐ場合は、同じネットワークで `ROS_DOMAIN_ID` を揃える。

### 8.2 開始前の準備

1. `avatarRos2Lib.h`（Master）の `__pub_*` を、**`__pub_head_cmd` 以外すべてコメントアウト**して書き込む（首だけを送る状態にする）。
2. Slaveの車輪を浮かせる。
3. Slaveを起動し、`ros2 node list` に `/kocoa_slave_node` が出ることを確認する。Slaveは起動時の姿勢を保持する。
4. **MasterとSlaveの首の姿勢を合わせる**（Masterの首をSlaveの首と同じ角度にする）。

### 8.3 モジュールごとの確認

1. Masterを起動する（Agentを起動した状態でリセット）。
2. Masterの首をゆっくり動かし、Slaveの首が同じように動くことを確認する。
3. 確認できたら、Masterの `__pub_*` を1つずつ有効にして書き込み直し、同じ手順を繰り返す。各回とも、**有効にするモジュールのMaster姿勢をSlaveに合わせてから**Masterを起動する。

| 順 | 有効にする定義 | 確認内容 |
|---|---|---|
| 1 | `__pub_head_cmd` | 首 yaw / pitch が追従する。方向が一致する |
| 2 | `__pub_gripper_cmd` | 左右グリッパーが追従する。左右が入れ替わっていない |
| 3 | `__pub_left_arm_cmd` | 左アーム J1～J6 が追従する |
| 4 | `__pub_right_arm_cmd` | 右アーム J8～J13 が追従する |
| 5 | `__pub_cmd_vel` | 8.4 の確認を行う |

- 有効にしていないモジュールは、Slaveで起動時の姿勢を保持し、動かないこと。
- 追従の遅れ・振動・異音がないことを確認する。

### 8.4 移動体（Slaveの車輪を浮かせた状態）

| 操作（Master） | Slaveの期待する動作 |
|---|---|
| J17・J18 とも中立 | 車輪は止まっている |
| J17 を前進方向へ倒す | 左右の車輪が前進方向に回る。倒す量に応じて速くなる |
| J17 を後退方向へ倒す | 左右の車輪が後退方向に回る |
| J18 を左旋回方向へ倒す | 左車輪が後退、右車輪が前進方向に回る |
| J17・J18 を同時に端まで倒す | 速い方の車輪が上限（150 deg/s）以下で回る |
| ジョイスティックから手を離して中立に戻す | 車輪が止まる |

車輪の動作を確認できたら、安全を確認したうえでSlaveを床に下ろし、低速で前進・旋回できることを確認する。

### 8.5 通信が切れたときの動作

| 確認項目 | 手順 | Slaveの期待する動作 |
|---|---|---|
| Master Agentの停止 | J17を倒して車輪を回している状態で、MasterのAgent（端末2）を Ctrl+C で止める | 約0.5秒以内に車輪が止まる。アーム・首は最後の姿勢を保持する |
| MasterのUSB切断 | 同上で、MasterのUSBケーブルを抜く | 同上 |
| Masterの再接続 | MasterのAgentを再起動し、Masterをリセットする | Masterの姿勢へ再び追従する（**再接続前にMasterの姿勢をSlaveに合わせておく**） |

確認がすべて終わったら、Masterの `__pub_*` をすべて有効に戻して書き込む。

## 9. 確認結果記録表

| 章 | 項目 | 結果（OK/NG） | 備考 |
|---|---|---|---|
| 3.2 | 右アームのID書き換え（11～16） | | |
| 4.2 | 全18軸の応答・初期化完了・トルクOFF（`Connected joints: 18 / 18`） | | |
| 4.2 | 基準姿勢・中立位置での角度 | | |
| 5 | ノード・トピックの存在、約20 Hz | | |
| 6 | 左アーム J1～J6 の対応・方向・範囲 | | |
| 6 | 右アーム J8～J13 の対応・方向・範囲 | | |
| 6 | 左右グリッパーの対応・方向 | | |
| 6 | 首 yaw / pitch の対応・方向 | | |
| 7.1 | 中立と不感帯 | | |
| 7.2 | 直進（J17）の符号・最大値 | | |
| 7.3 | 旋回（J18）の符号・最大値 | | |
| 7.4 | 読み取り失敗時の動作 | | |
| 8.3 | 首の追従 | | |
| 8.3 | グリッパーの追従 | | |
| 8.3 | 左アームの追従 | | |
| 8.3 | 右アームの追従 | | |
| 8.4 | 移動体の前進・後退・旋回 | | |
| 8.4 | 床での低速走行 | | |
| 8.5 | Master切断時の車輪停止・姿勢保持 | | |

確認日：　　　　　　確認者：　　　　　　ファームウェア：`progMrosKocoaMaster` / `progMrosKocoaSlave`（dxlrobot_v1_0_5 / dynamixelSdkHsrlLib_v0_3_1）

## 10. よくあるトラブル

| 症状 | 確認すること |
|---|---|
| `ID n not found` | 配線、電源、ID（右アームを11～16に書き換えたか）、通信速度（1 Mbps）。その関節を含むモジュールの指令は送られない |
| Agentにつながらない | Agentを先に起動したか。シリアルモニタを閉じたか。ポート名・`ROS_DOMAIN_ID` |
| 一部のトピックが出ない | `avatarRos2Lib.h` の `__pub_*` がコメントアウトされていないか。そのモジュールの関節が読めているか（4.2） |
| `/cmd_vel` が常に0 | J17・J18 が読めているか。不感帯（3°）の内側にいないか |
| `/cmd_vel` の最大値に届かない | `MinAng/MaxAng_J17, J18` が実際に倒せる範囲より外側になっていないか |
| Slaveが動かない | Slaveの `/kocoa_slave_node` があるか。`ros2 topic info -v /left_arm/cmd_deg` で Publisher と Subscriber が1つずつあるか |
| Slaveが急に動く | Master起動前に姿勢を合わせたか（8.2, 8.3） |
