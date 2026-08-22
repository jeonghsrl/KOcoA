# 関節の可動範囲計測プログラム
## 条件
- conductor arm用 12関節
- `progMrosConductorSlaveDualArm_v0_3_0`を参考にする

##　機能
- 初期角度設定後、torqueをoffにする。
- id順に関節の角度を読み取り、最大値と最小値を記録表示

## 使用方法
1. Arduino IDEで `joint_range_measurement_slave.ino` を開き、SlaveDualArmへ書き込む。
2. シリアルモニタを115200 bpsで開く。
3. `All 12 joints: torque OFF.` と表示されたことを確認する。
4. 各関節を手で可動端まで動かし、IDごとの `Min[deg]` と `Max[deg]` を確認する。

計測値は20 ms間隔で更新し、500 ms間隔で表示する。シリアルモニタから
`R`を送ると全IDの最小値・最大値をリセットし、`P`を送ると直ちに表示する。

初期角度、Homing Offset、Dynamixel IDなどは
`progMrosConductorSlaveDualArm_v0_3_0` と同じ設定を、`joint_range_measurement_slave`フォルダ内の
`dxlrobot_v0_3_0.h` に保持している。

> 安全上の注意: トルクOFFの失敗が1軸でも検出された場合、計測は開始しない。
> エラーがないことを確認してから関節を手で動かすこと。

詳細な実機操作については `EXECUTION_GUIDE.md` を参照すること。
