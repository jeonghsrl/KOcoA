# KOcoA Master 仕様

OpenCR上で動作するMasterファームウェア（`progMrosKocoaMaster`）の関節構成とROS 2通信仕様。

Masterは操作者が手で動かす読み取り専用デバイス。各関節の角度を読み取り、KOcoA Slave（`specKocoaSlave.md`）を動かすためのROS 2指令トピックを publish する。

## 1. 構成概要

J番号・Dynamixel IDは Slave と同じ。

| モジュール | 軸数 | 関節番号 | Dynamixel ID | Slaveでの対応 |
|---|---:|---|---|---|
| 左アーム | 6 | J1～J6 | 1～6 | 左アーム J1～J6 |
| 左グリッパー | 1 | J7 | 7 | 左グリッパー J7 |
| 右アーム | 6 | J8～J13 | 11～16 | 右アーム J8～J13 |
| 右グリッパー | 1 | J14 | 17 | 右グリッパー J14 |
| 首 | 2 | J15～J16 | 21～22 | 首 J15～J16 |
| ジョイスティック | 2 | J17～J18 | 31～32 | 移動体（`/cmd_vel` を生成） |
| **合計** | **18** | | | |

- 全関節を Extended Position Control (Mode 4) + Homing Offset で設定し、トルクOFFのまま角度を読み取る。ジョイスティック（J17, J18）も他の関節と同じ手順で設定する。
- **すべての関節が接続されていなくても動作する。** 起動時に関節ごとに応答を確認し、応答した関節だけを初期化・読み取りする。未接続の関節を含むモジュールの指令は送らない（第3章）。搭載していないモジュールは、搭載設定（1.1）で応答確認から外せる。
- J17 は直進（`linear.x`）、J18 は旋回（`angular.z`）のジョイスティックとして使う。
- 関節番号（J番号）とDynamixel IDは別管理し、通信には `J[jn].id` を使う。
- 旧Master（12関節、ID 1～12）から変更した。右アーム側のモーターは、実機のIDを 7～12 から 11～16 に書き換える必要がある。

### 1.1 モジュールの搭載設定

搭載していないモジュールは、`dxlrobot_v1_0_5.h` の搭載設定を `0` にする。Slaveの同名の設定（`specKocoaSlave.md` 1.1）と同じ値にすること。

| 設定 | 対象 | `0` にしたときに送らないトピック |
|---|---|---|
| `USE_LEFT_ARM` | 左アーム J1～J6 | `/left_arm/cmd_deg` |
| `USE_RIGHT_ARM` | 右アーム J8～J13 | `/right_arm/cmd_deg` |
| `USE_GRIPPER` | 左右グリッパー J7, J14 | `/gripper/cmd_deg` |
| `USE_HEAD` | 首 J15～J16 | `/head/cmd_deg` |
| `USE_MOBILE_BASE` | ジョイスティック J17～J18 | `/cmd_vel` |

- `0` のモジュールは、応答確認・初期化・読み取りをしない（警告音も鳴らさない）。トピックそのものを作らない。起動時のシリアル表示は `not installed (USE_xxx = 0)`。
- `1` なのに応答しない関節は「未接続」として警告し、第3章の未接続の扱いになる。「搭載していない」と「搭載したが応答しない（故障・配線ミス）」を区別するための設定。
- ジョイスティックが `1` で未接続の場合は `/cmd_vel` に速度0を送り続ける。PCなど別の送り元から `/cmd_vel` を送る場合は `USE_MOBILE_BASE` を `0` にする。
- 起動時の接続数の表示は `Connected joints: 接続数 / 搭載数`（搭載数は `1` のモジュールの関節数。全搭載なら `18`）。
- グリッパーは指令が1トピックのため、左右まとめて設定する。片側だけ搭載する場合は `1` のままにし、もう片側は未接続として扱われる（起動時に警告音が鳴り、3章のとおりグリッパー指令は送らない）。
- 指令の publish 有無を個別に切る `avatarRos2Lib.h` の `__pub_xxx_cmd` は従来どおり使える（結合確認で使う）。`USE_xxx = 0` のモジュールは `__pub_xxx_cmd` の定義にかかわらず送らない。
- MasterとSlaveの設定が一致しているかは自動では確認しない。一致していない場合、そのモジュールのトピックは送り手か受け手のどちらかがいないだけで、エラーにはならない。
- すべて `0` にするとコンパイルエラーになる。

## 2. ROS 2トピック（Masterがpublish）

トピック名・型・配列順は `specKocoaSlave.md`「3.1 指令」と同じ。

| モジュール | トピック | メッセージ型 | 内容 |
|---|---|---|---|
| 左アーム | `/left_arm/cmd_deg` | `std_msgs/msg/Int32MultiArray` | `[J1, J2, J3, J4, J5, J6]` [deg] |
| 右アーム | `/right_arm/cmd_deg` | `std_msgs/msg/Int32MultiArray` | `[J8, J9, J10, J11, J12, J13]` [deg] |
| グリッパー（左右） | `/gripper/cmd_deg` | `std_msgs/msg/Int32MultiArray` | `[左 J7, 右 J14]` [deg] |
| 首 | `/head/cmd_deg` | `std_msgs/msg/Int32MultiArray` | `[yaw J15, pitch J16]` [deg] |
| 移動体 | `/cmd_vel` | `geometry_msgs/msg/Twist` | J17 → `linear.x` [m/s]、J18 → `angular.z` [rad/s] |

- 上表のトピックは、搭載設定（1.1）が `1` のモジュールのものだけを作る。
- 角度指令は、各関節の現在角度を可動範囲（`MinAng_Jn` / `MaxAng_Jn`）に制限し、四捨五入した整数 [deg]。
- Masterはsubscriptionを持たない。

### 2.1 ジョイスティックから `/cmd_vel` への変換

```
ratio = 0                                          （|角度| ≤ 不感帯）
ratio = ±(|角度| − 不感帯) / (可動範囲端 − 不感帯)    （上限 ±1）

linear.x  = ratio(J17) × MAX_LINEAR_MPS
angular.z = ratio(J18) × MAX_ANGULAR_RADPS
```

- 中立位置（`InitAng_J17/J18` = 0°）で速度0。可動範囲端（`MinAng/MaxAng_J17/J18`）で最大速度。
- Slave側で左右車輪の角速度に変換される。

## 3. 通信・安全仕様

| 項目 | 仕様 |
|---|---|
| 指令の配信周期 | 50 ms（Slaveの `/cmd_vel` タイムアウト 500 ms より十分短い） |
| QoS | reliable（Slaveのsubscriptionが reliable のため） |
| 搭載しないモジュール（`USE_xxx = 0`） | 応答確認・初期化・読み取りをせず、警告音も鳴らさない。そのモジュールの指令トピックを作らない（1.1） |
| 起動時に応答しない関節（搭載設定が `1` で未接続） | 警告音（低音の長音）を鳴らし、読み取り対象から外す。その関節を含むモジュールの角度指令は送らない（Slaveはそのモジュールの姿勢を保持）。グリッパーは左右を1トピック（`/gripper/cmd_deg`）で送るため、左右どちらか一方でも未接続・読み取り失敗なら、左右とも送らない |
| 起動時に初期化に失敗した関節 | 未接続と同じ扱い |
| 関節の読み取り失敗 | そのモジュールの角度指令はその周期は送らない（Slaveは直前の指令を保持）。起動後に一度も読めていないモジュールも送らない |
| ジョイスティックの未接続・読み取り失敗 | `/cmd_vel` に速度0を送る（Slaveの車輪を停止）。`USE_MOBILE_BASE = 0` の場合は `/cmd_vel` を送らない |
| 1軸も接続されていない | 警告音（低音3回）を鳴らして停止（搭載設定が `1` の関節がすべて応答しない場合も同じ） |

## 4. ファームウェア構成

| ファイル | 役割 |
|---|---|
| `progMrosKocoaMaster.ino` | `setup()` / `loop()`。トルクOFFで初期化し、micro-ROSを実行 |
| `avatarRos2Lib.h / .cpp` | micro-ROSノード、指令トピックのpublish、ジョイスティック→`/cmd_vel` 変換 |
| `dxlrobot_v1_0_5.h / .cpp` | モジュールの搭載設定（`USE_xxx`）、Master用の関節定義（J番号・ID・Offset・可動範囲）、初期化、角度読み取り |
| `dynamixelSdkHsrlLib_v0_3_1.h / .cpp` | Dynamixel SDKのラッパー（Slave・計測プログラムと同一ファイル） |

`dxlrobot_v1_0_5` は Slave と同じファイル名だが、内容はMaster用（全関節位置制御・読み取り専用）。

## 5. 要実機確認の設定値

| 項目 | 対象 | 設定場所 |
|---|---|---|
| モーター種別 | J7, J14～J18 | `dxlrobot_v1_0_5.h` |
| Homing Offset角度・反転設定・可動範囲 | グリッパー（J7, J14）、首（J15, J16）、ジョイスティック（J17, J18） | `dxlrobot_v1_0_5.h` |
| ジョイスティックの操作範囲（±30°） | J17, J18 | `dxlrobot_v1_0_5.h`（`MinAng/MaxAng_J17/J18`） |
| 不感帯（3°）・最大速度（0.10 m/s、0.20 rad/s） | `/cmd_vel` | `avatarRos2Lib.h`（`JOY_DEADZONE_DEG`, `MAX_LINEAR_MPS`, `MAX_ANGULAR_RADPS`） |

最大速度は、Slaveの車輪速度上限（150 deg/s）と車輪半径・トレッドから `MAX_LINEAR_MPS + MAX_ANGULAR_RADPS × トレッド / 2 ≦ 150 deg/s × 車輪半径`（現在の仮値で約0.131 m/s）となるように設定する。Slave側の車輪パラメータを変えた場合は、あわせて見直すこと。

## 6. 関連ツール

| フォルダ / ファイル | 用途 |
|---|---|
| `joint_range_measurement_master` | シリアルモニタで可動範囲（`MinAng_Jn` / `MaxAng_Jn`）を計測する（`EXECUTION_GUIDE.md` 参照） |
| `joint_range_web_v2_master` + `joint_range_web_app/joint_range_web_v2.html` | Webブラウザ（Chrome / Edge、Web Serial）で、`OffsetDxlAng_Jn` / `InitAng_Jn` の決定、Homing Offset のモーターへの書き込み、`J[jn].ang.n` による可動範囲の計測を行い、`dxlrobot_v1_0_5.h` を作成する（`joint_range_web_app/readme.md` 参照） |
| `ros_topic_viewer/kocoa_topic_viewer.html` | Windows PC のブラウザから rosbridge（Raspberry Pi）に接続し、Master の指令トピックと Slave の状態トピックを表示する（`ros_topic_viewer/readme.md` 参照） |

- 各ツールのフォルダには、`progMrosKocoaMaster` と同一の `dxlrobot_v1_0_5.h / .cpp` と `dynamixelSdkHsrlLib_v0_3_1.h / .cpp` を置く。ヘッダを変更したら、すべてのフォルダを同じ内容にすること。
- 初期化は本体と同じ関数（`rb_setupDynamixelArm()`）を使い、Torque OFF のまま手で関節を動かして計測する。

## 7. 旧仕様からの変更点

- 関節数を12軸から18軸に変更（グリッパー・首・ジョイスティックを追加）。J番号・IDをSlaveと統一。
- 旧トピック `rArmCmdDeg`（12要素の配列1本）の publish と、`rMArmCmdDeg` の subscribe を廃止し、Slaveのモジュール別指令トピックを publish するように変更。
- Actuation（`__Actuation`）オプションと、それに伴う指令受信・送信処理を削除（Masterは読み取り専用）。
- モジュールの搭載設定（`USE_xxx`）を追加。搭載しないモジュールを応答確認・トピック作成の対象から外せるようにした（1.1）。
- 運転中のシリアル出力（関節読み取り失敗の警告）を削除（micro-ROSの通信と同じUSBシリアルを使うため）。
- `dxlrobot_v1_0_0` → `dxlrobot_v1_0_1`：Homing Offset（`-ReverseMode × OffsetDxlAng + InitAng`）がマイナスになる場合、4096（360°）の倍数を足してプラスにしてから書き込むように変更（マイナスのままだと初期化直後の関節角度が1回転ずれることがあるため）。
- `dxlrobot_v1_0_1` → `dxlrobot_v1_0_2`：Homing Offset を「初期姿勢で DXL の角度が 0 になる値」（`-ReverseMode × OffsetDxlAng`）に変更し、InitAng はソフトウェアで足す（関節角度 = DXL角度 + InitAng、Slave の Goal Position = 指令 − InitAng）。ReverseMode はモーターの Drive Mode から読み取った値を使う（読めない場合はヘッダの値）。初期化直後に DXL 角度が1回転ずれていた場合はソフトウェアで補正する。v1_0_1 のマイナス値をプラスに直す処理は廃止。
- `dxlrobot_v1_0_2` → `dxlrobot_v1_0_3`：起動時に、ヘッダの `ReverseMode_Jn` をモーターの Drive Mode（Reverse ビット）に書き込むように変更（値が違うときだけ、位置制御関節のみ）。関節の回転方向をヘッダで決められるようにした。
- `dxlrobot_v1_0_3` → `dxlrobot_v1_0_4`：OffsetDxlAng を「初期姿勢で読める DXL の角度そのもの」とし、Homing Offset = `-OffsetDxlAng` に変更（ReverseMode は掛けない。回転方向は起動時に ReverseMode_Jn をモーターの Drive Mode に書き込んで決める）。従来のヘッダ値は、ReverseMode = -1 の関節で OffsetDxlAng の符号を反転して同じ動作にした。
- `dxlrobot_v1_0_4` → `dxlrobot_v1_0_5`：Homing Offset = `OffsetDxlAng + InitAng` に変更（InitAng も Homing Offset に含め、関節角度 = Homing Offset 適用後の DXL 角度とする。Slave の Goal Position = 関節角度指令）。従来のヘッダ値は OffsetDxlAng の符号を反転して同じ動作にした。
