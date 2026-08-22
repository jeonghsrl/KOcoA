# MasterDualArm 関節可動範囲計測プログラム

## 対象

- MasterDualArm用12関節
- OpenCR Board
- Dynamixel ID 1～12
- 参考ファームウェア：`progMrosConductorMasterDualArm_v0_3_0`

## 機能

- MasterDualArm用のID、初期角度、Homing Offset、回転方向を使用して初期化する。
- `rb_setupDynamixelArm(false)` により、初期化後も全関節のTorque OFFを維持する。
- ID順に現在角度を読み、計測開始後の最小角度と最大角度を記録する。
- 計測値を20 ms間隔で更新し、500 ms間隔でシリアルモニタへ表示する。
- 1軸の読取り失敗が発生しても、他軸の計測を継続する。

## Arduino IDEでの実行

1. `joint_range_mesearment_master.ino` をArduino IDEで開く。
2. ボードに `OpenCR Board`、Bootloaderに `OpenCR Bootloader` を選択する。
3. MasterDualArmを設定時の基準姿勢に合わせ、アームを保持する。
4. OpenCRへ書き込む。
5. シリアルモニタを115200 bpsで開く。
6. `All 12 joints: torque OFF.` が表示されたことを確認する。
7. `R`を送信して計測値をリセットする。
8. 各関節を安全な可動端までゆっくり動かし、`Min[deg]`と`Max[deg]`を記録する。

`P`を送信すると、その時点の計測値を直ちに表示する。

## MasterDualArm用設定

設定は同じフォルダ内の `dxlrobot_v0_3_0.h` に保持する。

- `J1_id`～`J12_id`
- `OffsetDxlAng_J1`～`OffsetDxlAng_J12`
- `InitAng_J1`～`InitAng_J12`
- `ReverseMode_J1`～`ReverseMode_J12`

特にMasterDualArmでは `OffsetDxlAng_J3` が180度であり、SlaveDualArm版の220度とは異なる。

## 安全上の注意

- `All 12 joints: torque OFF.` が表示されるまで関節を手で動かさない。
- Torque OFFの失敗が1軸でも検出された場合、計測は開始しない。
- 起動前にアームを基準姿勢へ合わせ、自重で落下しないよう支える。
- 異音、発熱、意図しない動作が発生した場合は直ちにDynamixelの電源を切る。

詳細な実機操作については `EXECUTION_GUIDE.md` を参照すること。
