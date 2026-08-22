# MasterDualArm 関節可動範囲計測プログラム 実行手順書

## 1. 目的

MasterDualArmの12関節について、手動で関節を動かしたときの最小角度と最大角度を計測する。

## 2. 対象

- 制御ボード：OpenCR
- 対象関節：Dynamixel ID 1～12
- スケッチ：`joint_range_mesearment_master.ino`
- シリアル通信速度：115200 bps

## 3. 安全上の注意

- 作業はロボットの周囲に人や障害物がない状態で行う。
- 電源投入前に、アームが自重で落下しないよう保持台などで支える。
- 起動時は `rb_setupDynamixelArm(false)` を使用し、初期化完了後もTorque OFFを維持する。
- `All 12 joints: torque OFF.` が表示されるまで、関節を手で動かさない。
- 関節はゆっくり動かし、強い力を加えない。
- ケーブルが張る位置や、部品同士が接触する位置まで無理に動かさない。
- 異音、発熱、意図しない動作が発生した場合は、直ちにDynamixelの電源を切る。

## 4. 事前準備

次のものを準備する。

- MasterDualArm本体
- OpenCR
- Dynamixel用電源
- USBケーブル
- Arduino IDE 1.8.19
- `joint_range_mesearment_master` フォルダ一式

スケッチフォルダに次のファイルがあることを確認する。

```text
joint_range_mesearment_master/
├── joint_range_mesearment_master.ino
├── dxlrobot_v0_3_0.cpp
├── dxlrobot_v0_3_0.h
├── dynamixelSdkHsrlLib_v0_3_0.cpp
└── dynamixelSdkHsrlLib_v0_3_0.h
```

## 5. 設定値の確認

`dxlrobot_v0_3_0.h` を開き、次の設定が実機と一致していることを確認する。

- `J1_id`～`J12_id`：Dynamixel ID
- `OffsetDxlAng_J1`～`OffsetDxlAng_J12`：基準姿勢のオフセット角度
- `InitAng_J1`～`InitAng_J12`：基準姿勢に割り当てる初期角度
- `ReverseMode_J1`～`ReverseMode_J12`：関節方向

本プログラムは起動時に、これらの設定からHoming Offsetを計算してDynamixelへ書き込む。
計測前に、アームをこれらの値を設定したときの基準姿勢へ合わせる。

MasterDualArm用設定では `OffsetDxlAng_J3` は180度である。SlaveDualArm用の220度とは異なるため、
MasterDualArmへSlaveDualArm用プログラムを書き込まないこと。

## 6. Arduino IDEの設定

1. `joint_range_mesearment_master.ino` をArduino IDEで開く。
2. 「ツール」→「ボード」から `OpenCR Board` を選択する。
3. Bootloaderとして `OpenCR Bootloader` を選択する。
4. OpenCRが接続されているCOMポートを選択する。
5. 「検証」を実行し、コンパイルエラーがないことを確認する。

## 7. プログラムの書き込み

1. アームが基準姿勢になっていることを確認する。
2. アームを保持し、Torque OFF状態でも落下しない状態にする。
3. OpenCRとDynamixelへ電源を供給する。
4. Arduino IDEの「マイコンボードに書き込む」を実行する。
5. `ボードへの書き込みが完了しました。` と表示されることを確認する。

## 8. 計測開始

1. Arduino IDEのシリアルモニタを開く。
2. 通信速度を `115200 bps` に設定する。
3. 初期化メッセージを確認する。
4. 最後に次のメッセージが表示されるまで待つ。

```text
All 12 joints: torque OFF.
Move each joint by hand. R: reset, P: print now.
```

この表示が出た時点で、12関節のトルクはOFFになり、計測が開始されている。

## 9. 可動範囲の計測

1. シリアルモニタの送信欄に `R` を入力して送信する。
2. `Measurement values reset.` と表示されることを確認する。
3. ID 1の関節だけを、片側の安全な可動端までゆっくり動かす。
4. 同じ関節を反対側の安全な可動端までゆっくり動かす。
5. ID 2～12について同じ操作を繰り返す。
6. 必要に応じて `P` を送信し、その時点の結果を表示する。
7. 全関節の `Min[deg]` と `Max[deg]` を記録する。

表示例：

```text
ID  Current[deg]  Min[deg]  Max[deg]
1   25.31         -80.24   91.58
2   -10.02        -45.09   70.14
```

- `Current[deg]`：現在角度
- `Min[deg]`：`R`送信後に観測された最小角度
- `Max[deg]`：`R`送信後に観測された最大角度

## 10. 計測結果記録表

| ID | Min [deg] | Max [deg] | 備考 |
|---:|----------:|----------:|------|
| 1  | | | |
| 2  | | | |
| 3  | | | |
| 4  | | | |
| 5  | | | |
| 6  | | | |
| 7  | | | |
| 8  | | | |
| 9  | | | |
| 10 | | | |
| 11 | | | |
| 12 | | | |

## 11. 終了手順

1. 最終結果を記録する。
2. 関節が自重で落下しないようアームを支える。
3. Dynamixelの電源を切る。
4. OpenCRの電源およびUSBケーブルを外す。

## 12. エラー発生時

### `ERROR: Torque OFF failed for ID n`

該当IDのトルクOFFに失敗している。プログラムは安全のため計測を開始しない。

1. Dynamixelの電源を切る。
2. 該当ID、配線、コネクタおよび電源を確認する。
3. 問題を解消してから再起動する。

### `WARN: Position read failed for ID n`

該当IDの角度取得に失敗している。そのIDの表示値は更新されない。

1. Dynamixelの電源と通信配線を確認する。
2. IDが `dxlrobot_v0_3_0.h` の設定と一致しているか確認する。
3. 警告が続く場合は電源を切り、接続を点検する。

### `Dynamixel initialization failed. All torque disabled.`

初期化に失敗している。エラー直前に表示されたIDと処理内容を確認し、配線、電源、ID設定を点検する。

## 13. 再計測

同じ起動中に再計測する場合は、アームを任意の開始姿勢に戻してから `R` を送信する。
OpenCRを再起動した場合はHoming Offsetの初期化から再実行されるため、再起動前にアームを基準姿勢へ合わせる。
