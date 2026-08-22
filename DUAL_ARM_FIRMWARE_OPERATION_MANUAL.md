# MasterDualArm / SlaveDualArm ファームウェア運用マニュアル

## 1. 目的

本書は、次の2つのOpenCR用ファームウェアの実行プロセス、相互通信、起動・停止手順、および実機運用時の注意点をまとめたものである。

- Slave側：`progMrosConductorSlaveDualArm_v0_3_0`
- Master側：`progMrosConductorMasterDualArm_v0_3_0`

MasterDualArmの関節姿勢をROS 2トピックとして送信し、SlaveDualArmを追従させる運用を対象とする。

## 2. システム構成

### 2.1 役割

| 項目 | MasterDualArm | SlaveDualArm |
|------|---------------|---------------------------|
| 主な用途 | 操作者が手で動かす入力装置 | Masterの姿勢へ追従する実働アーム |
| 関節数 | 12 | 12 |
| 通常時Torque | OFF | ON |
| ROS 2ノード名 | `myMArm_node` | `myArm_node` |
| 主なPublish | `rArmCmdDeg` | `rArmJointDeg` |
| Publish周期 | 50 ms | 20 ms |
| 主なSubscribe | `rMArmCmdDeg` | `rArmCmdDeg` |
| Actuation | 標準設定では無効 | 有効 |

### 2.2 データの流れ

```text
MasterDualArmの12関節
        │ 角度読取り（Torque OFF）
        ▼
myMArm_node
        │ Publish: rArmCmdDeg / Int32MultiArray[12] / 50 ms
        ▼
myArm_node（SlaveDualArm）
        │ Subscribe → 可動範囲制限 → Dynamixel Sync Write
        ▼
SlaveDualArmの12関節
        │ 角度読取り
        ▼
Publish: rArmJointDeg / Int32MultiArray[12] / 20 ms
```

Master側の `rMArmCmdDeg` Subscriberは作成されるが、標準設定では `__Actuation` が無効なため、受信値によるDynamixel駆動は行わない。

## 3. 共通ハードウェア・通信条件

- 制御ボード：OpenCR
- Dynamixel：ID 1～12
- Dynamixel Protocol：2.0
- Dynamixel通信速度：1 Mbps
- OpenCRシリアルモニタ：115200 bps
- micro-ROS transport：USB
- ROSメッセージ型：`std_msgs/msg/Int32MultiArray`
- コマンド・状態配列：12要素、単位は整数度

MasterとSlaveは別々のOpenCRを使用する。PC側では、それぞれのOpenCRに対応するmicro-ROS Agentを起動し、同じROS 2ネットワークから両ノードが見える状態にする。

## 4. ファームウェアの主要設定

### 4.1 共通設定

各フォルダの `dxlrobot_v0_3_0.h` に次の設定がある。

- `J1_id`～`J12_id`：Dynamixel ID
- `OffsetDxlAng_J1`～`OffsetDxlAng_J12`：基準姿勢のオフセット角度
- `InitAng_J1`～`InitAng_J12`：基準姿勢に割り当てる関節角度
- `ReverseMode_J1`～`ReverseMode_J12`：関節方向
- `MinAng_J1` / `MaxAng_J1`～`MinAng_J12` / `MaxAng_J12`：指令角度範囲

### 4.2 MasterとSlaveの相違点

MasterDualArmとSlaveDualArmではDynamixel機種構成とオフセット値が一部異なる。特にJ3は次のとおりである。

| 設定 | MasterDualArm | SlaveDualArm |
|------|---------------|------------------|
| `OffsetDxlAng_J3` | 180度 | 220度 |

設定ファイルを相互にコピーして使用しないこと。誤ったHoming Offsetを書き込むと、表示角度や追従姿勢が一致しなくなる。

### 4.3 コンパイルスイッチ

両プログラムでは `MicroRos` が有効であり、通常はmicro-ROSモードで動作する。

Master側の `__Actuation` は標準状態でコメントアウトされている。

```cpp
//#define __Actuation
```

この状態ではMasterのTorqueはOFFで、ROS 2から指令を受信してもMaster自身は駆動しない。`__Actuation` を有効にするとMasterが駆動側になるため、通常運用では変更しないこと。

## 5. SlaveDualArmの起動プロセス

対象スケッチ：`progMrosConductorSlaveDualArm_v0_3_0.ino`

### 5.1 `setup()` の処理順序

1. `Serial.begin(115200)` でシリアルモニタを初期化する。
2. `set_microros_transports()` でUSB transportを設定する。
3. 2秒待機する。
4. `rb_setupDynamixelArm()` を実行する。
5. ID 1～12へPingを実行する。
6. 各軸をTorque OFFにし、Homing Offset、Extended Position Mode、Profile Acceleration、Profile Velocityを設定する。
7. 現在位置をGoal Positionへ同期してからTorque ONにする。
8. 関節可動範囲を設定し、全関節の現在角度を読む。
9. `ros2Setup()` でノード、Publisher、Subscriber、Timer、Executorを作成する。
10. micro-ROS Agentと時刻同期する。
11. 100 ms待機して `loop()` へ移行する。

### 5.2 `loop()` の処理

1. `rclc_executor_spin_some()` でTimerとSubscriber callbackを処理する。
2. 10秒ごとにAgentとの時刻同期を試行する。
3. `rArmCmdDeg` を受信した場合、12要素を内部バッファへ保存する。
4. 新規指令がある場合だけ、度からDynamixel raw値へ変換する。
5. 各関節の `MinAng` / `MaxAng` で指令を制限する。
6. ID 1～12へSync Writeし、Slaveを目標姿勢へ動かす。

### 5.3 角度状態のPublish

20 ms周期のTimer callbackで全12軸をSync Readし、成功した場合に `rArmJointDeg` をPublishする。

Slave側では1軸でもSync Readに失敗すると、その周期のPublishを中止する。状態トピックが途切れた場合はDynamixel通信を点検する。

## 6. MasterDualArmの起動プロセス

対象スケッチ：`progMrosConductorMasterDualArm_v0_3_0.ino`

### 6.1 `setup()` の処理順序

1. `Serial.begin(115200)` でシリアルモニタを初期化する。
2. `set_microros_transports()` でUSB transportを設定する。
3. 2秒待機する。
4. 標準設定では `rb_setupDynamixelArm(false)` を実行する。
5. ID 1～12へPingを実行する。
6. 各軸をTorque OFFにし、Homing Offset、Extended Position Mode、Profile Acceleration、Profile Velocityを設定する。
7. 現在位置をGoal Positionへ同期するが、Torque ONにはしない。
8. 念のためID 1～12へ再度Torque OFFを実行する。
9. `ros2Setup()` でノード、Publisher、Subscriber、Timer、Executorを作成する。
10. micro-ROS Agentと時刻同期する。
11. 100 ms待機して `loop()` へ移行する。

### 6.2 `loop()` の処理

1. `rclc_executor_spin_some()` でTimerとSubscriber callbackを処理する。
2. 10秒ごとにAgentとの時刻同期を試行する。
3. 標準設定では受信した `rMArmCmdDeg` の新規データフラグを破棄し、Dynamixelへ指令しない。
4. 操作者がTorque OFFのMaster関節を手動で動かす。

### 6.3 Master角度のPublish

50 ms周期でID 1～12の角度を読み、`rArmCmdDeg` としてPublishする。

一部の関節を読めなかった場合は、その関節の直前値を保持して残りの値をPublishする。警告は最大1秒に1回、次の形式で表示される。

```text
Joint read incomplete; publishing previous values for missing joints.
```

この警告中はSlaveへ古い関節値が送られる可能性があるため、操作を中止して通信を点検する。

## 7. micro-ROSトピック一覧

| ノード | 方向 | トピック | 型 | 周期・条件 | 内容 |
|--------|------|----------|----|-----------|------|
| `myMArm_node` | Publish | `rArmCmdDeg` | `Int32MultiArray` | 50 ms | Masterの12関節角度 |
| `myMArm_node` | Subscribe | `rMArmCmdDeg` | `Int32MultiArray` | 新規受信時 | 標準設定では駆動に使用しない |
| `myArm_node` | Subscribe | `rArmCmdDeg` | `Int32MultiArray` | 新規受信時 | Slaveの目標角度 |
| `myArm_node` | Publish | `rArmJointDeg` | `Int32MultiArray` | 20 ms | Slaveの12関節角度 |

Subscriberは12要素未満の配列を無視する。12要素を超える場合は先頭12要素のみ使用する。

## 8. 実行前チェックリスト

### 8.1 機械・安全

- MasterとSlaveを保持台へ固定している。
- Slaveの可動範囲内に人、工具、ケーブル、障害物がない。
- 非常時にDynamixel電源を直ちに切れる。
- Slaveが急にTorque ONになっても落下・衝突しない基準姿勢になっている。
- MasterはTorque OFFで自重落下する可能性があるため、保持できている。

### 8.2 設定

- MasterへMaster用ファームウェアを選択している。
- Slaveへ `progMrosConductorSlaveDualArm_v0_3_0` を選択している。
- 両方のDynamixel IDが1～12で重複・欠落していない。
- MasterとSlaveそれぞれのHoming Offsetが実機に合っている。
- 実測した可動範囲を `MinAng` / `MaxAng` に反映している。
- Master側の `__Actuation` がコメントアウトされている。

### 8.3 PC・ROS 2

- 両OpenCRを識別できるUSBポートへ接続している。
- 各OpenCR用のmicro-ROS Agentを起動している。
- 両ノードが同じROS 2 domainを使用している。
- `myMArm_node` と `myArm_node` がROS 2 graphに表示される。
- `rArmCmdDeg` と `rArmJointDeg` の型が `std_msgs/msg/Int32MultiArray` である。

## 9. 推奨起動手順

1. MasterとSlaveのDynamixel電源をOFFにする。
2. 両アームを、それぞれのHoming Offsetを設定した基準姿勢へ合わせる。
3. Masterを支え、Slaveの周辺を立入禁止にする。
4. PCと両OpenCRをUSB接続する。
5. Master用とSlave用のmicro-ROS Agentを起動する。
6. AgentがUSBポートを正常に開いたことを確認する。
7. Master側Dynamixel電源を投入し、MasterのOpenCRをリセットする。
8. シリアルモニタでID 1～12の認識と初期化完了を確認する。
9. Masterの全関節がTorque OFFで手動操作できることを確認する。
10. Slaveを支えた状態でSlave側Dynamixel電源を投入し、SlaveのOpenCRをリセットする。
11. シリアルモニタでID 1～12の認識と初期化完了を確認する。
12. ROS 2でノードとトピックを確認する。
13. Masterを数度だけゆっくり動かし、Slaveが同じ関節方向へ少量追従することを確認する。
14. 全軸の方向と可動範囲が正しいことを確認してから通常操作を開始する。

micro-ROS Agentより先にOpenCRを起動すると、`ros2Setup()` の初期化失敗により `error_loop()` へ入り、復帰しない場合がある。その場合はAgentを起動した後にOpenCRをリセットする。

## 10. 通常操作

1. Masterを両手で支える。
2. 1回の確認では1軸だけを低速・小角度で動かす。
3. Slaveの対応軸、方向、応答を確認する。
4. 問題がなければ複数軸の操作へ移行する。
5. シリアル警告とROS 2トピックの更新を監視する。

MasterのPublish周期は50 msである。速い手動操作では指令が段階的になり、Slaveが急に追従する可能性があるため、Masterはゆっくり動かす。

## 11. 推奨停止手順

1. Masterの動きを止める。
2. Slaveが停止したことを確認する。
3. Slaveを支える。
4. SlaveのDynamixel電源を切る。
5. Masterを支える。
6. MasterのDynamixel電源を切る。
7. micro-ROS Agentを停止する。
8. OpenCRのUSB接続を外す。

AgentやUSBを先に切断してもSlaveのTorqueは自動的にOFFにならない。通信断時は最後に受信したGoal Positionを保持するため、必ずSlaveのDynamixel電源を安全に切る。

## 12. 実行時の重要な注意点

### 12.1 Homing Offsetは起動時に書き換えられる

両プログラムは起動時にHoming Offsetを計算し、Dynamixelへ書き込む。基準姿勢が誤っている場合や別機体用設定を使用した場合、関節座標が不正になる。

### 12.2 Slaveは初期化中にTorque ONになる

Slaveは現在位置をGoal Positionへ同期した後にTorque ONになる。同期処理により急変を抑制しているが、保持不足や設定誤りがあると動く可能性がある。

### 12.3 可動範囲初期値は暫定値

現在の `MinAng` / `MaxAng` は全軸 `-180～180度` である。実機の機械的可動範囲として十分安全とは限らない。関節可動範囲計測結果に基づき、機械干渉やケーブル余裕を考慮した安全側の値へ変更する。

### 12.4 通信断時の自動Torque OFFはない

micro-ROS通信が切断されてもSlaveはTorque ONを維持し、最後のGoal Positionを保持する。通信ウォッチドッグによる停止処理は実装されていない。

### 12.5 指令値は整数度

Publish時に関節角度を `int32_t` へ変換するため、小数部は失われる。細かい追従精度が必要な用途ではメッセージ型と変換方法の再検討が必要である。

### 12.6 ROS 2初期化エラーは無限ループになる

`RCCHECK` 対象の処理が失敗すると `error_loop()` へ入り、プログラムは処理を継続しない。Agent、USB接続、ROS 2環境を修復した後、OpenCRをリセットする。

## 13. 異常時対応

### 13.1 `ID n not found.`

1. 操作を開始しない。
2. Dynamixel電源を切る。
3. ID、配線、コネクタ、終端側の接続、電源容量を確認する。
4. 問題解消後に基準姿勢へ戻して再起動する。

### 13.2 `Dynamixel initialization failed. All torque disabled.`

初期化処理に失敗し、全軸Torque OFFを試行した後、プログラムは停止する。低音ブザーが3回鳴る。

1. 両アームを支える。
2. Dynamixel電源を切る。
3. エラー直前に表示されたIDと処理を確認する。
4. 配線、電源、ID、機種、設定値を点検する。

### 13.3 Masterの関節読取り警告

`Joint read incomplete...` が表示された場合はMasterの操作を止める。一部の軸では直前値がSlaveへ送信され続ける可能性がある。

### 13.4 Slaveが追従しない

1. `myMArm_node` と `myArm_node` の存在を確認する。
2. `rArmCmdDeg` が12要素で更新されているか確認する。
3. Slaveのシリアル出力にDynamixelエラーがないか確認する。
4. SlaveのTorque、ID、Homing Offset、可動範囲を確認する。

### 13.5 Slaveが逆方向へ動く

直ちにSlaveのDynamixel電源を切る。MasterとSlaveの `ReverseMode`、Homing Offset、機械取付方向を比較し、小角度試験からやり直す。

### 13.6 Agentが切断された

1. Masterの操作を止める。
2. Slaveを支える。
3. SlaveのDynamixel電源を切る。
4. AgentとUSB接続を復旧する。
5. 両アームを基準姿勢へ戻してから再起動する。

## 14. 運用前に推奨する改善

実機の継続運用前に、次の改善を推奨する。

- 実測値に基づく関節可動範囲の設定
- `rArmCmdDeg` の受信タイムアウト監視
- 通信断時のSlave Torque OFFまたは安全姿勢保持
- Emergency Stop入力
- 指令角速度・加速度の制限
- MasterとSlaveの起動完了状態を示すステータストピック
- `malloc` とROSメッセージ初期化の成否確認
- Slave側Sync Read失敗時の警告表示
- 実機固有設定と共通ライブラリの分離

## 15. 最終チェックリスト

- [ ] MasterとSlaveに正しいファームウェアを書き込んだ
- [ ] Masterの `__Actuation` は無効
- [ ] Agentを2系統起動した
- [ ] MasterはTorque OFF
- [ ] Slave周辺に人・障害物がない
- [ ] Homing Offsetと基準姿勢を確認した
- [ ] 実測可動範囲を設定した
- [ ] 12要素の `rArmCmdDeg` を確認した
- [ ] 小角度・単軸試験を完了した
- [ ] 非常停止手順を作業者全員が理解した
