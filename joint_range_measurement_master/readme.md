# 関節の可動範囲計測プログラム（KOcoA Master）

## 対象

- KOcoA Master 18軸構成（`specKocoaMaster.md` 参照）
- OpenCR Board
- `progMrosKocoaMaster` と同じ Dynamixel 設定を使う。`dxlrobot_v1_0_5` と `dynamixelSdkHsrlLib_v0_3_1` は `progMrosKocoaMaster` と同じファイルをこのフォルダに置いている。

| 関節番号 | モジュール | Dynamixel ID |
|---|---|---|
| J1～J6 | 左アーム | 1～6 |
| J7 | 左グリッパー | 7 |
| J8～J13 | 右アーム | 11～16 |
| J14 | 右グリッパー | 17 |
| J15～J16 | 首（yaw, pitch） | 21～22 |
| J17 | ジョイスティック 直進（`linear.x`） | 31 |
| J18 | ジョイスティック 旋回（`angular.z`） | 32 |

## 機能

- **接続されている関節だけで計測できる。** 起動時に関節ごとに応答を確認し、応答した関節だけを `progMrosKocoaMaster` と同じ手順（Extended Position Mode + Homing Offset）で初期化する。初期化後もTorque OFFを維持する。
  - 応答しない関節、初期化に失敗した関節は `N/C`（未接続）として計測順から飛ばす。
  - `progMrosKocoaMaster` 本体も同様に、接続されている関節だけで動作する（未接続の関節を含むモジュールの指令は送らない）。
- 接続されている関節を J1 から J18 の順に、**1関節ずつ**最小角度と最大角度を計測する。ジョイスティック（J17, J18）も他の関節と同じく計測する。
  - 計測中の関節だけ最小値・最大値を更新する。
  - Enter を押すと、その関節の計測値を確定し、次の関節の計測に進む。
  - 確定した関節の最小値・最大値は、そのまま保持される（後の関節を動かしても変わらない）。
  - 接続されている関節をすべて確定すると、結果の一覧と `#define` 形式の出力を自動で表示する。
- 計測値を20 ms間隔で更新し、計測中の関節の値を500 ms間隔でシリアルモニタへ表示する。
- 計測結果を `dxlrobot_v1_0_5.h` の `MinAng_Jn` / `MaxAng_Jn` の形式で出力できる。

## Arduino IDEでの実行

1. `joint_range_measurement_master.ino` をArduino IDEで開く。
2. ボードに `OpenCR Board`、Bootloaderに `OpenCR Bootloader` を選択する。
3. Masterを設定時の基準姿勢に合わせ、アームと首を保持する。ジョイスティックは中立位置にする。
4. OpenCRへ書き込む。
5. シリアルモニタを115200 bpsで開き、改行設定を **「改行のみ」または「CRおよびLF」** にする（「改行なし」では Enter が届かない）。
6. `Checking joints...` の一覧で、計測したい関節が `OK (torque OFF)` になっていることを確認する。
7. `Connected joints: n / 18` と `>>> Now measuring Jn ...` が表示されたことを確認する。
8. 表示された関節を安全な可動端まで両方向にゆっくり動かし、Enter を押して確定する。
9. 次の接続済みの関節が表示されるので、最後の関節まで同じ操作を繰り返す。

シリアルモニタから送るコマンドは次のとおり（入力欄に文字を入れて送信する）。

| 入力 | 動作 |
|---|---|
| Enter のみ（空行） | 計測中の関節を確定し、次の関節へ進む |
| `r` | 計測中の関節の値を消して測り直す |
| `b` | 1つ前の関節に戻り、確定を取り消して測り直す |
| `p` | 全関節の計測状況（確定済み・計測中・未接続）を一覧表示 |
| `h` | 確定済みの関節を `#define MinAng_Jn` / `#define MaxAng_Jn` 形式で出力（未接続・未確定の関節はコメント行） |

## Master用設定

設定は同じフォルダ内の `dxlrobot_v1_0_5.h` に保持する（`progMrosKocoaMaster` と同一）。

- `J1_id`～`J18_id`
- `OffsetDxlAng_J1`～`OffsetDxlAng_J18`
- `InitAng_J1`～`InitAng_J18`
- `ReverseMode_J1`～`ReverseMode_J18`

`progMrosKocoaMaster` 側の設定を変更した場合は、このフォルダの `dxlrobot_v1_0_5.h` も同じ内容にすること。

Master と Slave は、ファイル名は同じ `dxlrobot_v1_0_5.h` でも内容が異なる（例：Masterの `OffsetDxlAng_J3` は180度、Slaveは220度。MasterのJ17, J18はジョイスティック、Slaveは車輪）。MasterへSlave用プログラムを書き込まないこと。

## 安全上の注意

- `Connected joints: n / 18 (torque OFF).` が表示されるまで関節を手で動かさない。
- 計測中の関節以外は計測されないので、表示されている関節を確認してから動かす。
- 接続されている関節でTorque OFFの失敗が1軸でも検出された場合、計測は開始しない。
- 関節の抜き差しは、必ずDynamixelの電源を切ってから行う。起動後に接続した関節は計測されない（再起動が必要）。
- 起動前にアームと首を基準姿勢へ合わせ、自重で落下しないよう支える。
- 異音、発熱、意図しない動作が発生した場合は直ちにDynamixelの電源を切る。

詳細な実機操作については `EXECUTION_GUIDE.md` を参照すること。
