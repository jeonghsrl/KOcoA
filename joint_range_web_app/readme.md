# KOcoA 関節設定・可動範囲計測（Webブラウザ版）

シリアルモニタの代わりに、Webブラウザで関節の設定と可動範囲の計測を行う。Master と Slave の両方で使える。

| アプリ | OpenCR スケッチ | できること |
|---|---|---|
| `joint_range_web_v2.html` | `joint_range_web_v2_master` / `joint_range_web_v2_slave` | OffsetDxlAng / InitAng の決定と Homing Offset の書き込み、MinAng / MaxAng の計測、`dxlrobot_v1_0_5.h` の作成 |

（v1 の `joint_range_web.html` と `joint_range_web_master` / `_slave` は廃止）

## v2：関節設定アプリ（joint_range_web_v2.html）

### 仕組み
- OpenCR は本体（progMrosKocoaMaster / Slave）と同じ関数で初期化し（`rb_setupDynamixelArm()`、ヘッダの値で Homing Offset を設定、Torque OFF）、本体と同じ Sync Read（`rb_updateAllJointPositions()`）で角度を読む。送るのは次の3つ：
  - Homing Offset = 0 のときの DXL 角度（`Present Position − J[jn].dxlHomingoffset`）。アプリで OffsetDxlAng / InitAng を変えたときの計算に使う。
  - 本体が計算した関節角度 `J[jn].ang.n`。アプリの「J[jn].ang.n」に表示する。
  - 書き込んだ Homing Offset で読み込んだ DXL 角度（`@DXL`）。アプリの「Homing後のDXL角度」に表示する。
  - Slave の車輪（J17, J18）の速度（`@VEL`）。計測対象外だが、状態確認のため関節一覧の車輪の行に °/s と rpm で表示する（向きは本体の速度指令と同じ）。
- 起動時（本体の初期化で Homing Offset を書き込む前）に、各関節を Homing Offset = 0 にして DXL 角度を実測し、`@JOINT` の最後の項目で送る。「計測中の関節」のヘッダの現在値の下に「起動時：Homing前 DXL角度 / Homing Offset」として表示する（起動時の1回だけの値。Homing Offset は本体の初期化でモーターに書き込んだヘッダの値）。
- アプリで OffsetDxlAng / InitAng を変えても、モーターの Homing Offset は変わらない。App関節角度は `DXL角度（Homing 適用前） − (OffsetDxlAng + InitAng)` で計算したアプリ独自の値（表には表示しない）。本体の J[jn].ang.n とは別の計算のため、Homing Offset を設定した後も一致しない。
  - 関節一覧の「Homing書き込み」列の「書込」ボタンを押すと、OpenCR に `h,<jn>,<OffsetDxlAng>,<InitAng>` を送り、Homing Offset（`OffsetDxlAng + InitAng`）をモーターに書き込む（結果は `@HOMING`）。
  - 「全Homing書き込み」は、計測できる全関節を1関節ずつ順に書き込む（各関節の `@HOMING` を待つ。2 秒返事がなければ次へ進み、最後に書き込めなかった関節を表示する）。
- 関節一覧の行をクリックすると、その関節を計測する（入力欄・ボタンのクリックは除く）。計測バー（J[jn].ang.n の現在値・計測範囲・InitAng）は、計測中の関節の行のすぐ下に表示される。
  - Homing後のDXL角度は、モーターに設定済みの Homing Offset で読み込んだ実際の角度。関節一覧の Homing Offset は、モーターの値と違う（未設定）とき色付きで表示する。設定後は Homing後のDXL角度と J[jn].ang.n が一致する。
  - OpenCR を再起動すると、ヘッダの値で Homing Offset が設定し直される。
- モーターの Reverse 設定（Drive Mode bit0）と、`dxlrobot_v1_0_5.h` の OffsetDxlAng / InitAng / ReverseMode / MinAng / MaxAng の現在値も送る。
- 関節角度は、progMrosKocoaMaster / Slave（dxlrobot_v1_0_5）と同じ式になる。
  - `HomingOffset[raw] = round(OffsetDxlAng × 4096/360) + round(InitAng × 4096/360)`（dxlrobot_v1_0_5）
  - `Homing後のDXL角度 = DXL角度（Homing Offset = 0） + HomingOffset`（初期姿勢で InitAng）
  - `本体の関節角度 J[jn].ang.n = Homing後のDXL角度`（アプリの「App関節角度」は別の式で計算した値）
  - ReverseMode は計算に使わない（dxlrobot_v1_0_5）。
  - dxlrobot_v1_0_3 からは、本体（と v2 スケッチ）が起動時にヘッダの `ReverseMode_Jn` をモーターの Drive Mode に書き込むため、通常は DXL の値とヘッダの値が一致する。回転方向を変えたいときは、ヘッダの `ReverseMode_Jn` を変えて書き込み直し、OffsetDxlAng を測り直す。
- 接続直後の OffsetDxlAng の初期値は、起動時に実測した DXL 角度（Homing 前）。モーターの Reverse が 1（Normal）の関節は符号を反転して入れる（-1 の関節はそのまま）（実測できなかった関節はヘッダの値）。InitAng の初期値はヘッダの値。このためモーターの Homing Offset（ヘッダの値）とは違う値になり、関節一覧の Homing Offset は「未設定」の色になる。
- 「計測中の関節」には、関節名・手順・ヘッダの現在値・起動時の値を表示する（計測バーは関節一覧の計測中の行の下）。OffsetDxlAng / InitAng の入力と Homing Offset の書き込みは関節一覧で行う。
- 可動範囲（MinAng / MaxAng）と計測中の関節のバーは、本体の関節角度 J[jn].ang.n で記録・表示する。このため、計測の前に Homing Offset をモーターに書き込んでおくこと（書き込むと、その関節の未確定の範囲は消えて測り直しになる）。確定後に OffsetDxlAng / InitAng を変えても MinAng / MaxAng は計算し直されない。

### 使い方
1. `joint_range_web_v2_master.ino`（Slave なら `joint_range_web_v2_slave.ino`）を OpenCR に書き込み、シリアルモニタを閉じる。
2. `joint_range_web_v2.html` を Chrome / Edge で開き、「接続」でポートを選ぶ。
3. 計測中の関節ごとに：
   1. 関節一覧で OffsetDxlAng / InitAng を確認・入力し、必要なら「書込」（全関節なら「全Homing書き込み」）でモーターに書き込む。
   2. 関節を両端まで動かす（J[jn].ang.n で MinAng / MaxAng が表示される）。
   3. Enter キーで確定して次の関節へ（ボタンはない。R：範囲を測り直す / B：前の関節へ戻る / S：飛ばす）。
4. 全関節が終わったら、「元にする dxlrobot_v1_0_5.h」に今の `progMrosKocoaMaster/dxlrobot_v1_0_5.h`（Slave なら `progMrosKocoaSlave/...`）を読み込み、注意事項を確認して「dxlrobot_v1_0_5.h を保存」。
5. 保存したファイルで `progMrosKocoaMaster` / `Slave`（と各計測フォルダ）の `dxlrobot_v1_0_5.h` を置き換える。

- 書き換えるのは「確定」した関節の OffsetDxlAng_Jn / InitAng_Jn / MinAng_Jn / MaxAng_Jn だけ。ReverseMode・ID・搭載設定・コメントなどは元のまま。
- MinAng は小数1桁に切り下げ、MaxAng は切り上げる（範囲が狭くならないように）。
- ファイルを読み込まない場合は、`#define` の一覧だけを表示する（コピーして手で貼り付ける）。
- アプリで決めた値をヘッダに反映したら、v2 スケッチも書き込み直し、「起動時」の Homing Offset がアプリの Homing Offset と同じになっていることを確認する。
- 各スケッチフォルダの `dxlrobot_v1_0_5.h / .cpp` は、それぞれ `progMrosKocoaMaster` / `progMrosKocoaSlave` と同一ファイルにしておくこと（搭載設定 `USE_xxx` や Offset を変えたら、すべてのフォルダにコピーする）。

### 操作

| 操作 | 方法 |
|---|---|
| 計測中の関節を確定し、次の関節へ | Enter |
| 計測中の関節の範囲を測り直す | R |
| 1つ前の関節に戻る | B |
| 計測中の関節を飛ばす（未確定のまま） | S |
| 任意の関節を計測する | 関節一覧の行をクリック |
| Homing Offset をモーターに書き込む | 関節一覧の「書込」／「全Homing書き込み」 |
| すべての計測範囲を消去 | 「計測結果をすべて消去」 |
| 計測結果を記録する | 「CSV保存」 |

### 関節一覧の状態

| 表示 | 意味 |
|---|---|
| 計測中 / 未計測 / 確定 | 計測できる関節 |
| 未接続 | 搭載設定が `1` なのに応答しない、または初期化に失敗した関節（計測できない） |
| 未搭載 | 搭載設定（`USE_xxx`）が `0` のモジュールの関節 |
| 接続（速度のみ） | Slave の車輪（J17, J18）。計測対象外で、速度だけを表示する。未接続なら「未接続」 |

### 注意

- 計測結果はブラウザ上にだけある。ページを閉じる・再読み込みすると消える（確定済みの値があるときは確認が出る）。
- Arduino IDE のシリアルモニタと同時には使えない（ポートを開けるのは1つのアプリだけ）。
- 「接続」後に関節一覧が出ないときは、「OpenCR のログ」を開いて初期化メッセージを確認する。1軸も接続されていない場合、OpenCR は警告音（低音3回）を鳴らして停止する。
- `file://` で開いて「接続」が使えない場合は、このフォルダで `python -m http.server` を実行し、`http://localhost:8000/joint_range_web_v2.html` を開く。

### 通信プロトコル v2（115200 bps、1行1メッセージ）

| 方向 | 形式 | 内容 |
|---|---|---|
| OpenCR → PC | `@HELLO,<MASTER\|SLAVE>,2` | ボード種別とプロトコル版 |
| OpenCR → PC | `@JOINT,<jn>,<id>,<module>,<status>,<revMotor>,<revHeader>,<offset>,<init>,<min>,<max>,<homingRaw>,<preHomingDeg>` | 関節情報。status = OK / NC / NI / EX。revMotor はモーターの Drive Mode bit0（1 / -1、0:不明）。offset〜max はヘッダの値 [deg]。homingRaw は起動時に書き込んだ Homing Offset [raw]、preHomingDeg は起動時に実測した Homing 前の DXL 角度 [deg]（読めないときは `x`） |
| OpenCR → PC | `@READY` | 関節一覧の終わり |
| OpenCR → PC | `@POS,<ms>,<jn>,<raw>,...` | Homing Offset = 0 のときの位置 [raw]。読み取り失敗は `x` |
| OpenCR → PC | `@ANG,<ms>,<jn>,<deg>,...` | 本体が計算した関節角度 J[jn].ang.n [deg] |
| OpenCR → PC | `@DXL,<ms>,<jn>,<deg>,...` | 書き込んだ Homing Offset で読み込んだ DXL 角度 [deg] |
| OpenCR → PC | `@VEL,<ms>,<jn>,<deg/s>,...` | 接続している車輪の速度 [deg/s]。読み取り失敗は `x` |
| OpenCR → PC | `@HOMING,<jn>,<offset>,<homingRaw>,<OK\|NG>` | `h` コマンドの結果 |
| OpenCR → PC | `@` で始まらない行 | ログ（初期化メッセージなど） |
| PC → OpenCR | `i` | 関節一覧を再送 |
| PC → OpenCR | `h,<jn>,<OffsetDxlAng>,<InitAng>` | その関節の Homing Offset（OffsetDxlAng + InitAng）をモーターに書き込む |
