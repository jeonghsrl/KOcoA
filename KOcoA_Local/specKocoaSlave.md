# KOcoA Slave 仕様

OpenCR上で動作するSlaveファームウェア（`progMrosKocoaSlave`）の関節構成とROS 2通信仕様。

## 1. 構成概要

| モジュール | 軸数 | 関節番号 | Dynamixel ID | 制御 |
|---|---:|---|---|---|
| 左アーム | 6 | J1～J6 | 1～6 | 位置 |
| 左グリッパー | 1 | J7 | 7 | 位置 |
| 右アーム | 6 | J8～J13 | 11～16 | 位置 |
| 右グリッパー | 1 | J14 | 17 | 位置 |
| 首 | 2 | J15～J16 | 21～22 | 位置 |
| 移動体（左右車輪） | 2 | J17～J18 | 31～32 | 速度 |
| **合計** | **18** | | | |

- 関節番号（J番号）はプログラム上の連番、Dynamixel IDはモーターとの通信用IDとして別管理する。J番号をDynamixel IDとして直接扱わない（通信には `J[jn].id` を使う）。
- 未使用IDは 8～10、18～20、23～30。実機のIDが表と一致し、バス上で重複していないことを確認すること。

### 1.1 モジュールの搭載設定

搭載していないモジュールは、`dxlrobot_v1_0_5.h` の搭載設定を `0` にする。Masterの同名の設定と同じ値にすること。

| 設定 | 対象 | `0` にしたときに作らないトピック |
|---|---|---|
| `USE_LEFT_ARM` | 左アーム J1～J6 | `/left_arm/cmd_deg`、`/left_arm/state_deg` |
| `USE_RIGHT_ARM` | 右アーム J8～J13 | `/right_arm/cmd_deg`、`/right_arm/state_deg` |
| `USE_GRIPPER` | 左右グリッパー J7, J14 | `/gripper/cmd_deg`、`/left_gripper/state_deg`、`/right_gripper/state_deg` |
| `USE_HEAD` | 首 J15～J16 | `/head/cmd_deg`、`/head/state_deg` |
| `USE_MOBILE_BASE` | 移動体（左右車輪） J17～J18 | `/cmd_vel`、`/odom` |

- `0` のモジュールは、応答確認・初期化・読み書きをしない（警告音も鳴らさない）。起動時のシリアル表示は `not installed (USE_xxx = 0)`。
- `1` なのに応答しない関節は「未接続」として警告し、第4章の未接続の扱いになる。「搭載していない」と「搭載したが応答しない（故障・配線ミス）」を区別するための設定。
- 起動時の接続数の表示は `Connected joints: 接続数 / 搭載数`（搭載数は `1` のモジュールの関節数。全搭載なら `18`）。
- グリッパーは指令が1トピックのため、左右まとめて設定する。片側だけ搭載する場合は `1` のままにし、もう片側は未接続として扱われる（起動時に警告音が鳴る）。
- 状態トピックの publish 有無を個別に切る `avatarRos2Lib.h` の `__pub_xxx_state` は従来どおり使える。`USE_xxx = 0` のモジュールは `__pub_xxx_state` の定義にかかわらず publish しない。
- MasterとSlaveの設定が一致しているかは自動では確認しない。一致していない場合、そのモジュールのトピックは送り手か受け手のどちらかがいないだけで、エラーにはならない。
- すべて `0` にするとコンパイルエラーになる。

## 2. 関節構成

| 関節番号 | モジュール | 関節 | ID | モーター | Operating Mode |
|---|---|---|---:|---|---|
| J1 | 左アーム | 関節1 | 1 | XH540-W270-R | Extended Position (4) |
| J2 | 左アーム | 関節2 | 2 | XH540-W150-R | Extended Position (4) |
| J3 | 左アーム | 関節3 | 3 | XH540-W150-R | Extended Position (4) |
| J4 | 左アーム | 関節4 | 4 | XH540-W270-R | Extended Position (4) |
| J5 | 左アーム | 関節5 | 5 | XH540-W150-R | Extended Position (4) |
| J6 | 左アーム | 関節6 | 6 | XH540-W150-R | Extended Position (4) |
| J7 | 左グリッパー | 開閉 | 7 | XL430-W250 | Extended Position (4) |
| J8 | 右アーム | 関節1 | 11 | XH540-W270-R | Extended Position (4) |
| J9 | 右アーム | 関節2 | 12 | XH540-W150-R | Extended Position (4) |
| J10 | 右アーム | 関節3 | 13 | XM430-W150-R | Extended Position (4) |
| J11 | 右アーム | 関節4 | 14 | XM430-W270-R | Extended Position (4) |
| J12 | 右アーム | 関節5 | 15 | XL330-W150-R | Extended Position (4) |
| J13 | 右アーム | 関節6 | 16 | XL330-W150-R | Extended Position (4) |
| J14 | 右グリッパー | 開閉 | 17 | XL430-W250 | Extended Position (4) |
| J15 | 首 | yaw（左右旋回） | 21 | XL430-W250 | Extended Position (4) |
| J16 | 首 | pitch（上下俯仰） | 22 | XL430-W250 | Extended Position (4) |
| J17 | 移動体 | 左車輪 | 31 | XH540-W150-R | Velocity (1) |
| J18 | 移動体 | 右車輪 | 32 | XH540-W150-R | Velocity (1) |

- アーム・グリッパー・首（J1～J16）は Homing Offset で初期姿勢を設定し、関節ごとの可動範囲で指令を制限する。
- 車輪（J17～J18）は角速度で制御し、速度範囲で指令を制限する。Homing Offset は使用しない。
- アーム関節の「関節1～6」は仮の名称。肩・肘・手首などの軸名は実機の配置に合わせて確定する。

## 3. ROS 2トピック

### 3.1 指令（Slaveがsubscribe）

| モジュール | トピック | メッセージ型 | 内容 |
|---|---|---|---|
| 左アーム | `/left_arm/cmd_deg` | `std_msgs/msg/Int32MultiArray` | `[J1, J2, J3, J4, J5, J6]` [deg] |
| 右アーム | `/right_arm/cmd_deg` | `std_msgs/msg/Int32MultiArray` | `[J8, J9, J10, J11, J12, J13]` [deg] |
| グリッパー（左右） | `/gripper/cmd_deg` | `std_msgs/msg/Int32MultiArray` | `[左 J7, 右 J14]` [deg] |
| 首 | `/head/cmd_deg` | `std_msgs/msg/Int32MultiArray` | `[yaw J15, pitch J16]` [deg] |
| 移動体 | `/cmd_vel` | `geometry_msgs/msg/Twist` | `linear.x` [m/s]、`angular.z` [rad/s] |

- 3.1・3.2 のトピックは、搭載設定（1.1）が `1` のモジュールのものだけを作る。

### 3.2 状態（Slaveがpublish）

| モジュール | トピック | メッセージ型 | 内容 |
|---|---|---|---|
| 左アーム | `/left_arm/state_deg` | `std_msgs/msg/Int32MultiArray` | `[J1, J2, J3, J4, J5, J6]` [deg] |
| 右アーム | `/right_arm/state_deg` | `std_msgs/msg/Int32MultiArray` | `[J8, J9, J10, J11, J12, J13]` [deg] |
| 左グリッパー | `/left_gripper/state_deg` | `std_msgs/msg/Int32` | J7 [deg] |
| 右グリッパー | `/right_gripper/state_deg` | `std_msgs/msg/Int32` | J14 [deg] |
| 首 | `/head/state_deg` | `std_msgs/msg/Int32MultiArray` | `[yaw J15, pitch J16]` [deg] |
| 移動体 | `/odom` | `nav_msgs/msg/Odometry` | 車輪回転から算出したオドメトリ |

### 3.3 メッセージ仕様

- 角度の指令・状態は度（deg）の整数。状態は現在角度を四捨五入した値。
- 要素数が規定数に満たない配列指令は破棄する。
- `/cmd_vel` は差動二輪の移動指令。左右車輪の角速度 [deg/s] への変換はSlave側で行う。
  - 左車輪速度 = `linear.x − angular.z × トレッド / 2`
  - 右車輪速度 = `linear.x + angular.z × トレッド / 2`
  - どちらかの車輪が速度範囲（±150 deg/s）を超える場合は、左右を同じ比率で縮小する（旋回半径を保つ）。
- `/odom` は J17, J18 の現在位置の変化量から位置・姿勢・速度を積算する。`header.frame_id` は `odom`、`child_frame_id` は `base_link`。共分散は未設定（0）。

### 3.4 グリッパー指令を1トピックにしている理由

使用している micro_ros_arduino 2.0.7（humble）のプリコンパイル済みライブラリは、subscription数の上限が5（`RMW_UXRCE_MAX_SUBSCRIPTIONS=5`）。左右グリッパーを別トピックにすると指令が6本になり初期化に失敗するため、グリッパー指令のみ `/gripper/cmd_deg` に統合している。状態トピックは左右別（publisher上限は10）。上限を変更する場合はライブラリの再ビルドが必要。

## 4. 通信・安全仕様

| 項目 | 仕様 |
|---|---|
| 状態の配信周期 | 20 ms |
| QoS | 関節状態：best effort／`/odom`：reliable（メッセージがMTU 512 Bを超えるため） |
| 起動時の指令初期値 | J1～J16は起動時の現在角度、車輪は0。未受信モジュールが0°へ動くのを防ぐ |
| 搭載しないモジュール（`USE_xxx = 0`） | 応答確認・初期化・読み書きをせず、警告音も鳴らさない。そのモジュールの指令・状態トピックを作らない（1.1） |
| 起動時に応答しない関節（搭載設定が `1` で未接続） | 警告音（低音の長音）を鳴らし、初期化・読み書きの対象から外す。すべてのモジュール（アーム・グリッパー・首・車輪）の指令を受け付け、接続されている関節だけを動かす（未接続の関節の値は使わない）。車輪が片側だけ接続されている場合、`/cmd_vel` を受けるとその車輪だけが回る。未接続の関節を含むモジュールの状態は publish しない（車輪が片側でも未接続なら `/odom` を publish しない） |
| 起動時に初期化に失敗した関節 | トルクOFFにして、未接続と同じ扱い |
| 起動時の位置読み込み失敗 | 接続されている関節の読み込みが5回再試行後も失敗した場合は停止（トルクONで現在位置を保持） |
| `/cmd_vel` 途絶 | 500 ms受信しない場合、車輪を停止 |
| 1軸も接続されていない | 警告音（低音3回）を鳴らして停止（搭載設定が `1` の関節がすべて応答しない場合も同じ） |

## 5. ファームウェア構成

| ファイル | 役割 |
|---|---|
| `progMrosKocoaSlave.ino` | `setup()` / `loop()`。指令受信時に全関節へ一括送信 |
| `avatarRos2Lib.h / .cpp` | micro-ROSノード、トピックのsubscribe/publish、`/cmd_vel` 変換、オドメトリ |
| `dxlrobot_v1_0_5.h / .cpp` | モジュールの搭載設定（`USE_xxx`）、関節定義（J番号・ID・モード・Offset・可動範囲）、初期化、指令送信 |
| `dynamixelSdkHsrlLib_v0_3_1.h / .cpp` | Dynamixel SDKのラッパー（モード設定、Sync Read/Write、単位変換） |

## 6. 要実機確認の設定値

以下は仮の値。実機に合わせて調整すること。

| 項目 | 対象 | 設定場所 |
|---|---|---|
| Homing Offset角度・反転設定・可動範囲 | グリッパー（J7, J14）、首（J15, J16） | `dxlrobot_v1_0_5.h` |
| 回転方向・速度範囲（±150 deg/s）・加速度 | 車輪（J17, J18） | `dxlrobot_v1_0_5.h`、`dxlrobot_v1_0_5.cpp` |
| 車輪半径（0.050 m）・トレッド（0.300 m） | 移動体 | `avatarRos2Lib.h`（`WHEEL_RADIUS_M`, `WHEEL_TREAD_M`） |
| `/cmd_vel` タイムアウト（500 ms） | 移動体 | `avatarRos2Lib.h`（`CMD_VEL_TIMEOUT_MS`） |

## 7. 関連ツール

| フォルダ / ファイル | 用途 |
|---|---|
| `joint_range_measurement_slave` | シリアルモニタで位置制御関節（J1～J16）の可動範囲（`MinAng_Jn` / `MaxAng_Jn`）を計測する（`EXECUTION_GUIDE.md` 参照） |
| `joint_range_web_v2_slave` + `joint_range_web_app/joint_range_web_v2.html` | Webブラウザ（Chrome / Edge、Web Serial）で、`OffsetDxlAng_Jn` / `InitAng_Jn` の決定、Homing Offset のモーターへの書き込み、`J[jn].ang.n` による可動範囲の計測を行い、`dxlrobot_v1_0_5.h` を作成する（車輪 J17, J18 は対象外。`joint_range_web_app/readme.md` 参照） |
| `ros_topic_viewer/kocoa_topic_viewer.html` | Windows PC のブラウザから rosbridge（Raspberry Pi）に接続し、Master の指令トピックと Slave の状態トピックを表示する（`ros_topic_viewer/readme.md` 参照） |

- 各ツールのフォルダには、`progMrosKocoaSlave` と同一の `dxlrobot_v1_0_5.h / .cpp` と `dynamixelSdkHsrlLib_v0_3_1.h / .cpp` を置く。ヘッダを変更したら、すべてのフォルダを同じ内容にすること。
- 初期化は本体と同じ関数（`rb_setupDynamixelArm()`）を使い、計測中は全関節を Torque OFF にして手で関節を動かす。

## 8. 旧仕様からの変更点

- 関節数を12軸（左右アーム）から18軸（グリッパー・首・車輪を追加）に変更。右アームのIDを 7～12 から 11～16 に変更。
- 旧トピック `rArmCmdDeg` / `rArmJointDeg`（全関節1本の配列）を廃止し、モジュール別トピックに変更。
- Master（`progMrosKocoaMaster`）は本仕様の指令トピックを publish するように変更済み（`specKocoaMaster.md` 参照）。
- モジュールの搭載設定（`USE_xxx`）を追加。搭載しないモジュールを応答確認・トピック作成の対象から外せるようにした（1.1）。
- `dxlrobot_v1_0_0` → `dxlrobot_v1_0_1`：Homing Offset（`-ReverseMode × OffsetDxlAng + InitAng`）がマイナスになる場合、4096（360°）の倍数を足してプラスにしてから書き込むように変更（マイナスのままだと初期化直後の関節角度が1回転ずれることがあるため）。
- `dxlrobot_v1_0_1` → `dxlrobot_v1_0_2`：Homing Offset を「初期姿勢で DXL の角度が 0 になる値」（`-ReverseMode × OffsetDxlAng`）に変更し、InitAng はソフトウェアで足す（関節角度 = DXL角度 + InitAng、Slave の Goal Position = 指令 − InitAng）。ReverseMode はモーターの Drive Mode から読み取った値を使う（読めない場合はヘッダの値）。初期化直後に DXL 角度が1回転ずれていた場合はソフトウェアで補正する。v1_0_1 のマイナス値をプラスに直す処理は廃止。
- `dxlrobot_v1_0_2` → `dxlrobot_v1_0_3`：起動時に、ヘッダの `ReverseMode_Jn` をモーターの Drive Mode（Reverse ビット）に書き込むように変更（値が違うときだけ、位置制御関節のみ）。関節の回転方向をヘッダで決められるようにした。
- `dxlrobot_v1_0_3` → `dxlrobot_v1_0_4`：OffsetDxlAng を「初期姿勢で読める DXL の角度そのもの」とし、Homing Offset = `-OffsetDxlAng` に変更（ReverseMode は掛けない。回転方向は起動時に ReverseMode_Jn をモーターの Drive Mode に書き込んで決める）。従来のヘッダ値は、ReverseMode = -1 の関節で OffsetDxlAng の符号を反転して同じ動作にした。
- `dxlrobot_v1_0_4` → `dxlrobot_v1_0_5`：Homing Offset = `OffsetDxlAng + InitAng` に変更（InitAng も Homing Offset に含め、関節角度 = Homing Offset 適用後の DXL 角度とする。Slave の Goal Position = 関節角度指令）。従来のヘッダ値は OffsetDxlAng の符号を反転して同じ動作にした。
