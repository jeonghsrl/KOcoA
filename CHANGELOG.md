# 変更履歴

このファイルには、`KOcoA_dualArm`プログラムの主な変更内容を記録します。
バージョン番号はSemantic Versioning（`MAJOR.MINOR.PATCH`）に基づきます。
Arduinoスケッチ名では、ドットの代わりにアンダースコアを使用します。

## v0.3.1 - 2026-08-22

### 名称変更

- Slave側の命名をMaster側と統一するため、スケッチフォルダを
  `progmicrorosConductorArmDual_v0_3_0`から
  `progMrosConductorSlaveDualArm_v0_3_0`へ変更。
- Arduino IDEのスケッチフォルダ規則に合わせ、メインスケッチを
  `progMrosConductorSlaveDualArm_v0_3_0.ino`へ変更。
- 関節可動範囲計測資料と統合運用マニュアル内の旧名称を更新。
- 機体の表示名称を `MasterDualArm` / `SlaveDualArm` に統一。

## v0.3.0 - 2026-08-21

### 修正

- Extended Position ModeとHoming Offsetの初期化中にTorque ON/OFFを繰り返す処理を廃止。
- Homing Offset適用後のPresent PositionをGoal Positionへ同期してからTorque ONする安全な初期化処理を追加。
- 初期化途中で通信またはDynamixelエラーが発生した場合、Torque OFFのまま終了するよう変更。
- 1軸でも初期化に失敗した場合、全軸をTorque OFFにしてプログラムを停止するフェイルセーフを追加。
- 全軸Torque OFFで停止する際、200 Hz・400 msの低音ブザーを3回鳴らして初期化失敗を通知する機能を追加。
- J6だけProfile AccelerationとProfile Velocityの引数が逆になっていた問題を修正。
- publisher timerとsubscriberを1つのrclc executorへ統合。
- executorの最大待機時間を10 ms×2回から1 ms×1回へ短縮。
- 新しい関節角度指令を受信した場合だけDynamixelへSync Writeするよう変更。
- Agentとの時刻同期を20 msごとのpublisher callbackから削除し、起動時および10秒ごとの実行へ変更。
- 12軸の関節位置取得を個別ReadからSync Readへ変更。
- 未使用のHardwareTimer割り込みと空の`timerloop()`を削除。
- `rArmCmdDeg`の実体定義を追加し、メッセージ配列初期化をループ処理へ修正。
- 安全化・micro-ROS最適化版として、スケッチフォルダ、`.ino`、Dynamixel関連ファイルを`v0_3_0`へ改名。

### Master Dual Arm版

- `progMrosConductorMasterDualArm`にも同等の安全初期化、関節可動範囲制限、フェイルセーフブザーを適用。
- Master版固有の`rMArmCmdDeg`購読、`rArmCmdDeg`配信、`__Actuation`切替を維持したままexecutorを一本化。
- Master版のDynamixel状態取得を12軸個別ReadからSync Readへ変更。
- Master版の時刻同期を起動時と10秒ごとへ低頻度化し、新規指令受信時だけSync Writeするよう変更。
- HardwareTimer割り込み内のDynamixel通信を廃止し、非micro-ROSテストを`loop()`内の非ブロッキング処理へ変更。
- Master版を`progMrosConductorMasterDualArm_v0_3_0`へ改名し、関連ファイル名と`#include`を`v0_3_0`へ統一。
- Master版のSync Readで一部の軸が取得できない場合、取得成功軸のみ更新し、失敗軸は直前角度を保持して12軸topicを継続配信するよう変更。
- Master版初期化に`enable_torque_after_init`を追加。現在の読取り専用構成ではTorque OFFを維持し、将来`__Actuation`を有効にした場合はGoal Position同期後にTorque ONできるよう変更。
- Master版のmicro-ROS処理変更を明示するため、`EducarRos2Lib.cpp/.h`を`EducarRos2Lib_v0_3_0.cpp/.h`へ改名し、include guardと`#include`を更新。

## v0.2.0 - 2026-08-21

### 追加

- Extended Position ModeとHoming Offsetを維持したまま、各関節の可動範囲をソフトウェアで制限する機能を追加。
- 関節ごとの可動範囲を、Homing Offset適用後の関節座標系の角度（度）で設定可能にした。
- `rb_setJointAngleLimit()`を追加。
  - 指定した関節の最小角度と最大角度を`J[jn].ang.lim_min`、`J[jn].ang.lim_max`へ登録する。
  - 関節番号と上下限の妥当性を確認し、成否を`bool`で返す。
- `rb_limitJointAngle()`を追加。
  - 目標角度が可動範囲を超えた場合、最小値または最大値へクランプする。
- Homing Offsetによる各関節の初期角度設定後に、J1～J12の可動範囲を登録する初期化処理を追加。

### 変更

- ROS 2から受信した12軸のSync位置指令を、Dynamixelへ送信する直前に関節可動範囲内へ制限するよう変更。
- 次の個別位置指令関数にも関節可動範囲の制限を適用。
  - `rb_moveToGoalJointAngle()`
  - `rb_moveToGoalJointAngleWithPause()`
- 各関節の可動範囲設定用定数を`dxlrobot_v0_2_0.h`へ追加。
  - `MinAng_J1`～`MinAng_J12`
  - `MaxAng_J1`～`MaxAng_J12`
- 初期の可動範囲を全関節`-180.0`～`180.0`度に設定。
- バージョン管理を明確にするため、Arduinoスケッチフォルダとメインスケッチを次の名前へ変更。
  - フォルダ：`progmicrorosConductorArmDual_v0_2_0`
  - スケッチ：`progmicrorosConductorArmDual_v0_2_0.ino`
- バージョンを含む関連ファイル名を更新。
  - `dxlrobot_v0.1.cpp` → `dxlrobot_v0_2_0.cpp`
  - `dxlrobot_v0.1.h` → `dxlrobot_v0_2_0.h`
  - `dynamixelSdkHsrlLib_v0.1.cpp` → `dynamixelSdkHsrlLib_v0_2_0.cpp`
  - `dynamixelSdkHsrlLib_v0.1.h` → `dynamixelSdkHsrlLib_v0_2_0.h`
- ファイル名の変更に合わせて、内部の`#include`を更新。

### 削除

- Extended Position Modeでは動作制限として機能しないDynamixel EEPROMのMin/Max Position Limit方式を削除。

### 注意事項

- `MinAng_J*`と`MaxAng_J*`の初期値は仮の値であり、実機の機械的可動範囲と干渉条件に合わせて変更する必要がある。
- 可動範囲はDynamixel本体のEEPROM制限ではなく、プログラム上のソフトウェア制限である。
- `moveRawPosition()`やDynamixel SDKの書き込み関数を直接呼び出した場合は、この制限を迂回できる。
- Extended Position ModeとHoming Offsetによる初期関節角度設定の計算方法は変更していない。
- Arduino CLIが環境にないため、実機向けのコンパイルおよび動作確認は未実施。

## v0.1.0

### 初期版

- Dynamixel Xシリーズ12軸の制御処理。
- Extended Position Modeによる位置制御。
- Homing Offsetを使用した任意の初期関節角度設定。
- ROS 2／micro-ROSによる関節角度指令の受信と関節状態の配信。
- Dynamixelの位置、速度、電流の取得処理。
- Sync WriteおよびBulk Readによる複数軸通信。
