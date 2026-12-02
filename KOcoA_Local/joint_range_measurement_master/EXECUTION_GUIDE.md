# KOcoA Master 関節可動範囲計測プログラム 実行手順書

## 1. 目的

KOcoA Masterの全関節（J1～J18）について、手で関節を動かしたときの最小角度と最大角度を計測する。計測結果は `progMrosKocoaMaster/dxlrobot_v1_0_5.h` の可動範囲（`MinAng_Jn` / `MaxAng_Jn`）の設定に使う。

J17, J18 は、Slaveの `/cmd_vel`（直進・旋回）を生成するジョイスティックである。J17, J18 の可動範囲は、ジョイスティックの操作範囲（範囲の端で最大速度）として使われる。

## 2. 対象

- 制御ボード：OpenCR
- スケッチ：`joint_range_measurement_master.ino`
- シリアル通信速度：115200 bps
- 計測対象：J1～J18

| 関節番号 | モジュール | Dynamixel ID | 表示名 |
|---|---|---|---|
| J1～J6 | 左アーム | 1～6 | `L-Arm` |
| J7 | 左グリッパー | 7 | `L-Grip` |
| J8～J13 | 右アーム | 11～16 | `R-Arm` |
| J14 | 右グリッパー | 17 | `R-Grip` |
| J15～J16 | 首（yaw, pitch） | 21～22 | `Head` |
| J17 | ジョイスティック 直進（`linear.x`） | 31 | `Joy-Lin` |
| J18 | ジョイスティック 旋回（`angular.z`） | 32 | `Joy-Ang` |

## 3. 安全上の注意

- 作業は周囲に人や障害物がない状態で行う。
- 電源投入前に、アームと首が自重で落下しないよう保持台などで支える。
- 起動時は、接続されている関節だけをTorque OFFのまま初期化し、初期化完了後もTorque OFFを維持する。
- `Connected joints: n / 18 (torque OFF).` が表示されるまで、関節を手で動かさない。
- 関節の抜き差しは、必ずDynamixelの電源を切ってから行う。
- 関節はゆっくり動かし、強い力を加えない。
- ケーブルが張る位置や、部品同士が接触する位置まで無理に動かさない。
- 異音、発熱、意図しない動作が発生した場合は、直ちにDynamixelの電源を切る。

## 4. 事前準備

次のものを準備する。

- KOcoA Master本体
- OpenCR
- Dynamixel用電源
- USBケーブル
- Arduino IDE 1.8.19
- `joint_range_measurement_master` フォルダ一式

スケッチフォルダに次のファイルがあることを確認する。

```text
joint_range_measurement_master/
├── joint_range_measurement_master.ino
├── dxlrobot_v1_0_5.cpp
├── dxlrobot_v1_0_5.h
├── dynamixelSdkHsrlLib_v0_3_1.cpp
└── dynamixelSdkHsrlLib_v0_3_1.h
```

## 5. 設定値の確認

`dxlrobot_v1_0_5.h` を開き、次の設定が実機と一致していることを確認する。

- `J1_id`～`J18_id`：Dynamixel ID
- `OffsetDxlAng_J1`～`OffsetDxlAng_J18`：基準姿勢のオフセット角度
- `InitAng_J1`～`InitAng_J18`：基準姿勢に割り当てる初期角度
- `ReverseMode_J1`～`ReverseMode_J18`：関節方向

本プログラムは起動時に、これらの設定からHoming Offsetを計算してDynamixelへ書き込む。計測前に、アームと首を基準姿勢へ、ジョイスティック（J17, J18）を中立位置（速度0にしたい位置）へ合わせる。

旧Master（12関節）から、右アームのIDを 7～12 から 11～16 に変更している。実機のIDが表と一致していることを確認すること。

本プログラムは、**接続されている関節だけで計測できる**。起動時に関節ごとに応答を確認し、応答した関節だけを初期化して計測する。応答しない関節（未接続、ID違いなど）は `N/C` として計測順から飛ばす。組み立て途中で一部のモジュールだけを接続した状態でも計測できる。`progMrosKocoaMaster` 本体も同様に、接続されている関節だけで動作する（未接続の関節を含むモジュールの指令は送らない）。

Master用設定と Slave用設定は、ファイル名は同じ `dxlrobot_v1_0_5.h` でも内容が異なる（例：`OffsetDxlAng_J3` はMasterが180度、Slaveが220度）。MasterへSlave用プログラムを書き込まないこと。

## 6. Arduino IDEの設定

1. `joint_range_measurement_master.ino` をArduino IDEで開く。
2. 「ツール」→「ボード」から `OpenCR Board` を選択する。
3. Bootloaderとして `OpenCR Bootloader` を選択する。
4. OpenCRが接続されているCOMポートを選択する。
5. 「検証」を実行し、コンパイルエラーがないことを確認する。

## 7. プログラムの書き込み

1. アームと首が基準姿勢、ジョイスティックが中立位置になっていることを確認する。
2. アームと首を保持し、Torque OFF状態でも落下しない状態にする。
3. OpenCRとDynamixelへ電源を供給する。
4. Arduino IDEの「マイコンボードに書き込む」を実行する。
5. `ボードへの書き込みが完了しました。` と表示されることを確認する。

## 8. 計測開始

1. Arduino IDEのシリアルモニタを開く。
2. 通信速度を `115200 bps` に設定する。
3. 右下の改行設定を **「改行のみ」または「CRおよびLF」** にする。「改行なし」のままだと Enter（空行の送信）が届かず、計測を確定できない。
4. 起動直後の約3秒は待ち時間。その間にシリアルモニタを開いておく。
5. `Checking joints...` に続いて、関節ごとの接続確認の結果が表示される。計測したい関節が `OK (torque OFF)` になっていることを確認する。

```text
Checking joints...
Safe initialization completed for ID 1, Present/Goal Position: ...
J1 (ID 1, L-Arm): OK (torque OFF)
...
J7 (ID 7, L-Grip): not connected -> skipped
...
```

| 表示 | ビープ音 | 意味 |
|---|---|---|
| `OK (torque OFF)` | 高い短音（700 Hz） | 接続・初期化に成功。計測対象になる |
| `not connected -> skipped` | 低い長音（100 Hz） | 応答なし（未接続、ID違い、電源なし）。計測しない |
| `initialization failed -> skipped` | 高い短音のあと低い長音 | 応答はあるが初期化に失敗。計測しない |
| `ERROR torque OFF failed` | 停止時に低音3回（200 Hz） | トルクOFFに失敗。安全のため計測を開始しない |

音だけでも、関節ごとの接続状況（短音＝接続、長音＝未接続）がJ1から順にわかる。1軸も接続されていない場合も、低音3回を鳴らして停止する。

6. 最後に次のメッセージが表示されるまで待つ。

```text
Connected joints: 12 / 18 (torque OFF). Not connected joints (N/C) are skipped.
Measure connected joints one by one from J1 to J18 (J17: linear joystick, J18: angular joystick).
Commands: Enter=confirm, r=redo current, b=back, p=print all, h=print #define
Set the Serial Monitor line ending to 'Newline' or 'Both NL & CR'.

>>> Now measuring J1 (ID 1, L-Arm). Move it to both ends, then press Enter.
```

この表示が出た時点で、接続されている関節のトルクはOFFになり、最初の接続済み関節の計測が開始されている。1軸も接続されていない場合は `ERROR: No joint is connected.` と表示され、計測は開始しない。

## 9. 可動範囲の計測

接続されている関節を J1 から J18 の順に **1つずつ** 計測する（`N/C` の関節は自動で飛ばす）。計測中の関節だけ最小値・最大値が更新され、Enter で確定すると次の関節に進む。確定した関節の値は保持され、後の関節を動かしても変わらない。

1. `>>> Now measuring Jn ...` に表示された関節を確認する。
2. その関節を、片側の安全な可動端までゆっくり動かす。
3. 同じ関節を、反対側の安全な可動端までゆっくり動かす。
4. 500 ms ごとに表示される `Min` と `Max` が両端の値になっていることを確認する。
5. シリアルモニタの入力欄を空のまま **Enter（送信）** を押す。
6. `CONFIRMED Jn ...` と確定した値が表示され、次の関節の `>>> Now measuring ...` が表示される。
7. 最後の接続済み関節まで 1～6 を繰り返す。J17（直進）、J18（旋回）は、ジョイスティックとして使う範囲の両端まで動かす。
8. 最後の関節を確定すると `=== All connected joints confirmed. ===` と全関節の一覧、`#define` 形式の出力が表示される。

計測中の表示例：

```text
>>> Now measuring J8 (ID 11, R-Arm). Move it to both ends, then press Enter.
[Measuring J8 (ID 11, R-Arm)]  Current: -10.02  Min: -45.09  Max: 70.14   (Enter: confirm)
CONFIRMED J8 (ID 11, R-Arm)  Min: -45.09  Max: 70.14
```

計測中に使えるコマンド（入力欄に文字を入れて送信する）：

| 入力 | 動作 |
|---|---|
| Enter のみ（空行） | 計測中の関節を確定し、次の関節へ進む。まだ1回も角度が読めていない関節は確定できない |
| `r` | 計測中の関節の値を消して測り直す |
| `b` | 1つ前の接続済み関節に戻る。その関節の確定は取り消され、測り直しになる |
| `p` | 全関節の状況（`CONFIRMED` / `MEASURING` / `--`）と値を一覧表示する |
| `h` | 確定済みの関節を `#define` 形式で出力する（未確定の関節は `not confirmed`） |

一覧（`p`）の表示例：

```text
J   ID  Module   Status     Min[deg]  Max[deg]
1   1   L-Arm    CONFIRMED  -80.24    91.58
2   2   L-Arm    MEASURING  -12.40    35.02
3   3   L-Arm    --         --        --
7   7   L-Grip   N/C        --        --
```

## 10. 計測結果の設定への反映

1. 接続されている関節をすべて確定すると、`#define` 形式の結果が自動で表示される（途中で確認する場合は `h` を送信する）。未接続の関節は `// Jn: not connected` のコメント行になるので、その関節の設定値は変更しない。
2. 次の形式で出力された行を、`progMrosKocoaMaster/dxlrobot_v1_0_5.h` の可動範囲の部分に反映する。

```text
#define MinAng_J1  -80.2
#define MaxAng_J1  91.6
...
```

3. アーム・グリッパー・首は、実際の可動端ぎりぎりではなく、数度の余裕をとった値にすることを推奨する。
4. ジョイスティック（J17, J18）は、この範囲の端で最大速度になる。端まで倒さなくても最大速度に届くよう、計測値より少し内側の値にすることを推奨する。
5. 同じ変更を、このフォルダの `dxlrobot_v1_0_5.h` にも反映する。

## 11. 計測結果記録表

| J | ID | モジュール | Min [deg] | Max [deg] | 備考 |
|---:|---:|---|----------:|----------:|------|
| 1  | 1  | 左アーム | | | |
| 2  | 2  | 左アーム | | | |
| 3  | 3  | 左アーム | | | |
| 4  | 4  | 左アーム | | | |
| 5  | 5  | 左アーム | | | |
| 6  | 6  | 左アーム | | | |
| 7  | 7  | 左グリッパー | | | |
| 8  | 11 | 右アーム | | | |
| 9  | 12 | 右アーム | | | |
| 10 | 13 | 右アーム | | | |
| 11 | 14 | 右アーム | | | |
| 12 | 15 | 右アーム | | | |
| 13 | 16 | 右アーム | | | |
| 14 | 17 | 右グリッパー | | | |
| 15 | 21 | 首 yaw | | | |
| 16 | 22 | 首 pitch | | | |
| 17 | 31 | ジョイスティック 直進 | | | |
| 18 | 32 | ジョイスティック 旋回 | | | |

## 12. 終了手順

1. 最終結果を記録する。
2. 関節が自重で落下しないようアームと首を支える。
3. Dynamixelの電源を切る。
4. OpenCRの電源およびUSBケーブルを外す。

## 13. エラー発生時

### `Jn (ID m, ...): ERROR torque OFF failed`

接続されている関節のトルクOFFに失敗している。プログラムは安全のため計測を開始しない（`ERROR: Not all connected joints are torque-free.`）。

1. Dynamixelの電源を切る。
2. 該当ID、配線、コネクタおよび電源を確認する。
3. 問題を解消してから再起動する。

### Enter を押しても確定されない

- シリアルモニタの改行設定が「改行なし」になっていないか確認する（「改行のみ」または「CRおよびLF」にする）。
- `Cannot confirm Jn ...: no measurement yet.` と表示される場合は、その関節の角度がまだ1回も読めていない。次の `WARN` の項を確認する。

### `WARN: Position read failed for Jn (ID m)`

計測中の関節の角度取得に失敗している（1秒に1回表示）。その関節の表示値は更新されない。

1. Dynamixelの電源と通信配線を確認する。
2. IDが `dxlrobot_v1_0_5.h` の設定と一致しているか確認する。
3. 警告が続く場合は電源を切り、接続を点検する。

### 接続しているはずの関節が `not connected -> skipped` になる

該当関節が応答していない。その関節は計測されない（他の関節の計測はできる）。

1. Dynamixelの電源を切る。
2. 配線、コネクタ、電源を確認する。
3. IDが `dxlrobot_v1_0_5.h` と一致しているか確認する（右アームは 11～16 に変更済みか）。通信速度は 1 Mbps。
4. OpenCRを再起動する（起動後に接続した関節は認識されない）。

### `initialization failed -> skipped`

応答はあるが、Homing Offset などの設定に失敗している。直前に表示された `... failed for ID n` のメッセージで失敗した処理を確認し、配線・電源を点検してから再起動する。

### `ERROR: No joint is connected.`

1軸も応答していない。Dynamixelの電源、OpenCRとの配線、通信速度（1 Mbps）を確認する。

## 14. 再計測

- 計測中の関節を測り直す場合は `r` を送信する。
- 確定済みの関節を測り直す場合は、その関節に戻るまで `b` を送信する（戻った関節から先は測り直しになる）。
- 全関節を最初から測り直す場合は、OpenCRを再起動する。再起動するとHoming Offsetの初期化から再実行されるため、再起動前にアームと首を基準姿勢へ、ジョイスティックを中立位置へ合わせる。
