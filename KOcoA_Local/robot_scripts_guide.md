# ロボット起動スクリプト 作成方法と使い方

Raspberry Pi（Ubuntu 22.04 / ROS 2 Humble）で、micro-ROS・Wi-Fi接続・teleop を端末のタブで順番に起動するためのスクリプト一式のまとめです。

| スクリプト | 用途 | 起動方法 |
|---|---|---|
| `start_all.sh` | micro-ROS / Wi-Fi接続 / teleop を、実行した端末にタブを追加して順番に起動 | 手動で実行 |
| `autostart_robot.sh` | micro-ROS / Wi-Fi接続 を、GUIログイン後に自動で起動 | ログイン時に自動 |
| `script/connect_wifi.sh` | 指定したSSIDを探して接続（上の2つから呼ばれる） | 単体でも実行可 |

---

## 1. 動作環境

対象は Raspberry Pi 上の Ubuntu 22.04 Desktop（Wayland / Xorg どちらでも可）と ROS 2 Humble です。端末は標準の `gnome-terminal`、Wi-Fi は NetworkManager（`nmcli`）を使います。Ubuntu Server 版で netplan のみで管理している場合は `nmcli` が使えないため、`systemctl status NetworkManager` で NetworkManager が動いていることを確認してください。

---

## 2. 作成方法（ファイルの配置）

### 2.1 ディレクトリ構成

次の構成で配置します（例として `~/robot` に置く場合）。`start_all.sh` と `autostart_robot.sh` は、`script/` と `webXrUI/` がある親ディレクトリに置いてください。スクリプトは自分の置き場所を基準に各ファイルを探します。

```
~/robot/
├── start_all.sh
├── autostart_robot.sh
├── script/
│   ├── startmicrorosOpenCRttyACM0.sh   (既存)
│   └── connect_wifi.sh
└── webXrUI/
    └── start_teleop.sh                 (既存)
```

各スクリプトの全文は本書末尾の「付録」にあります。テキストエディタで同じ名前のファイルを作り、内容を貼り付けて保存してください。

### 2.2 実行権限を付ける

```bash
cd ~/robot
chmod +x start_all.sh autostart_robot.sh script/connect_wifi.sh
```

### 2.3 Wi-Fi の設定

`script/connect_wifi.sh` の冒頭を、接続したいWi-Fiに合わせて書き換えます。無線インターフェース名は `ip a` で確認できます（Raspberry Pi では通常 `wlan0`）。

```bash
SSID="${1:-MyRobotAP}"                     # 接続したいSSID
PASSWORD="${WIFI_PASSWORD:-your_password}" # パスワード(初回接続時のみ使用)
IFACE="${WIFI_IFACE:-wlan0}"               # 無線インターフェース名
```

一度接続に成功すると NetworkManager に接続プロファイルが保存されるため、2回目以降はパスワードを使わずに接続します。

### 2.4 sudo パスワードファイルの作成

micro-ROS の起動スクリプトが `sudo` を使うため、パスワードを自動入力するためのファイルを作ります。自分だけが読めるよう、必ず権限を 600 にしてください。

```bash
echo 'あなたのsudoパスワード' > ~/.microros_sudo_pass
chmod 600 ~/.microros_sudo_pass
```

---

## 3. start_all.sh の使い方

### 3.1 実行

デスクトップ上の gnome-terminal を開き、次を実行します。

```bash
cd ~/robot
./start_all.sh
```

実行した端末ウィンドウに、次のようにタブが追加されます。

```
[ start_all ] [ 1: micro-ROS OpenCR ] [ 2: Wi-Fi ] [ 3: teleop ]
```

起動中（3秒ほど）は他の端末ウィンドウをクリックしないでください。新しいタブは「最後にアクティブだった gnome-terminal ウィンドウ」に追加されるため、別のウィンドウにタブが入ることがあります。タブは `Ctrl+PageUp` / `Ctrl+PageDown` または `Alt+1`〜`Alt+4` で切り替えられます。

### 3.2 動作の流れ

タブ1では、パスワードファイルを使って `sudo -v` で先に認証を済ませてから、`script/startmicrorosOpenCRttyACM0.sh` を実行します。同じタブ内の `sudo` は認証の有効時間（標準15分）のあいだパスワードなしで通ります。

タブ2では `script/connect_wifi.sh` を実行し、接続に成功すると `/tmp/wifi_ready`、失敗すると `/tmp/wifi_failed` という目印ファイルを作ります。

タブ3は起動直後には何もせず、`/tmp/wifi_ready` ができるのを1秒ごとに確認します。見つかったら `webXrUI/start_teleop.sh` を実行します。Wi-Fi接続に失敗した場合や、180秒のタイムアウトになった場合は teleop を起動しません。

どのタブも、処理が終わったりエラーになったりしても閉じずに残るため、ログを確認できます。

### 3.3 設定項目

| 変数 | 既定値 | 内容 |
|---|---|---|
| `BASE_DIR` | スクリプトの置き場所 | `script/` と `webXrUI/` がある親ディレクトリ |
| `WAIT_TIMEOUT` | `180` | タブ3がWi-Fi接続を待つ最大秒数 |
| `SUDO_PASS_FILE` | `~/.microros_sudo_pass` | sudoパスワードを書いたファイル |

---

## 4. autostart_robot.sh の使い方

GUIにログインすると端末が1つ開き、次の2つのタブで処理が自動実行されます（teleop は含みません）。

```
[ 1: micro-ROS OpenCR ] [ 2: Wi-Fi ]
```

### 4.1 動作テスト

登録する前に、待ち時間なしで実行して動作を確認します。

```bash
cd ~/robot
./autostart_robot.sh --now
```

### 4.2 自動起動に登録

```bash
./autostart_robot.sh --install
```

`~/.config/autostart/robot-autostart.desktop` が作られ、次回のログインから自動で実行されます。スクリプトを別の場所に移動した場合は、登録ファイルに書かれた絶対パスが変わるため、もう一度 `--install` を実行してください。

### 4.3 自動ログインの設定（任意）

キーボードやマウスなしで起動させたい場合は、「設定」→「ユーザー」→「自動ログイン」をオンにします。オフのままだと、ログインした時点で実行されます。

### 4.4 再起動して確認

```bash
sudo reboot
```

ログインから約10秒後に端末が開けば成功です。

### 4.5 自動起動の解除

```bash
./autostart_robot.sh --uninstall
```

### 4.6 動作の流れ

ログイン直後はデスクトップの準備が整っていないことがあるため、10秒待ってから起動します。

起動時に、パスワードファイルの中身を返すだけのヘルパー `~/.microros_askpass.sh` を自動で作ります。タブ1では `sudo` を `sudo -A`（パスワードをヘルパーから受け取るモード）に置き換えるため、`startmicrorosOpenCRttyACM0.sh` の中で呼ばれる `sudo` も含めて、毎回自動でパスワードが入力されます。認証の有効時間に左右されません。

タブ1は、OpenCR（`/dev/ttyACM0`）が認識されるまで最大60秒待ってから、sudo認証と micro-ROS の起動を行います。タブ2は `connect_wifi.sh` で指定SSIDに接続します。

### 4.7 設定項目

| 変数 | 既定値 | 内容 |
|---|---|---|
| `START_DELAY` | `10` | ログイン後、起動するまでの待ち時間（秒） |
| `SERIAL_DEV` | `/dev/ttyACM0` | OpenCR のデバイス |
| `SERIAL_TIMEOUT` | `60` | デバイスの出現を待つ最大秒数 |
| `SUDO_PASS_FILE` | `~/.microros_sudo_pass` | sudoパスワードを書いたファイル |
| `ASKPASS` | `~/.microros_askpass.sh` | sudo自動入力用ヘルパー（自動生成） |
| `LOG_FILE` | `~/.robot_autostart.log` | 自動起動時のログ |

---

## 5. 困ったとき

| 症状 | 確認すること |
|---|---|
| 自動起動で端末が開かない | `~/.robot_autostart.log` を確認する。ファイルが見つからないなどのエラーはデスクトップ通知にも出る |
| 「見つかりません: ...」と出る | スクリプトが `script/` と `webXrUI/` の親ディレクトリに置かれているか確認する |
| sudo のパスワードを聞かれる | `~/.microros_sudo_pass` があり、権限が 600 で、パスワードが正しいか確認する |
| sudo認証に失敗する | パスワードファイルの内容が正しいか確認する（余計な空白に注意） |
| Wi-Fi に接続できない | `connect_wifi.sh` の SSID・パスワード・インターフェース名を確認する。SSH経由で実行した場合は権限不足のことがあるため `sudo` を付けて試す |
| teleop が起動しない | タブ2の表示を確認する。Wi-Fi接続に失敗またはタイムアウトすると teleop は起動しない |
| タブが別のウィンドウに入る | `start_all.sh` の起動中は他の端末ウィンドウをクリックしない |
| OpenCR が見つからない | USB接続を確認する。`ls /dev/ttyACM*` でデバイス名を確認し、違う場合は `SERIAL_DEV` を変更する |

---

## 6. セキュリティについて

sudo パスワードファイルはパスワードを平文で保存します。権限 600 にしていても、Raspberry Pi を他の人も触る環境ではおすすめできません。`sudo` を何に使っているかによっては、パスワード自体を不要にする次の方法のほうが安全です。

シリアルポートの権限変更（`sudo chmod 666 /dev/ttyACM0` など）に使っている場合は、`sudo usermod -aG dialout $USER` を実行して再ログインすると、`sudo` なしで `/dev/ttyACM0` にアクセスできます。

Docker で micro-ROS Agent を起動している場合は、`sudo usermod -aG docker $USER` を実行して再ログインすると、`sudo docker` が不要になります。

それ以外の特定のコマンドの場合は、`sudo visudo -f /etc/sudoers.d/microros` で設定ファイルを開き、`ユーザー名 ALL=(ALL) NOPASSWD: /usr/bin/chmod 666 /dev/ttyACM0` のような行を追加すると、そのコマンドだけパスワードなしで実行できます。

---

## 付録: スクリプト全文

### start_all.sh

```bash
#!/bin/bash
# 実行した端末にタブを追加して、順番に実行するスクリプト
#   タブ1: script/startmicrorosOpenCRttyACM0.sh
#   タブ2: script/connect_wifi.sh
#   タブ3: webXrUI/start_teleop.sh  (タブ2のWi-Fi接続完了後に実行)
#
# このスクリプトは script/ と webXrUI/ がある親ディレクトリに置き、
# gnome-terminal の中から実行してください。
#   例) ~/robot/start_all.sh
#       ~/robot/script/...
#       ~/robot/webXrUI/...

# ===== 設定 =====
BASE_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"  # 別の場所なら直接パスを書く
READY_FLAG=/tmp/wifi_ready     # Wi-Fi接続成功の目印
FAIL_FLAG=/tmp/wifi_failed     # Wi-Fi接続失敗の目印
WAIT_TIMEOUT=180               # タブ3がWi-Fi接続を待つ最大秒数
SUDO_PASS_FILE="$HOME/.microros_sudo_pass"  # micro-ROS用sudoパスワードを書いたファイル
# ================

# 事前チェック
if ! command -v gnome-terminal >/dev/null 2>&1; then
    echo "gnome-terminal が見つかりません。"; exit 1
fi
if [ -z "${DISPLAY:-}" ] && [ -z "${WAYLAND_DISPLAY:-}" ]; then
    echo "GUI環境がありません(SSH接続など)。デスクトップ上の端末から実行してください。"; exit 1
fi
for f in script/startmicrorosOpenCRttyACM0.sh script/connect_wifi.sh webXrUI/start_teleop.sh; do
    [ -f "$BASE_DIR/$f" ] || { echo "見つかりません: $BASE_DIR/$f"; exit 1; }
done

# 前回の目印ファイルを削除
rm -f "$READY_FLAG" "$FAIL_FLAG"

# ---- タブ1: micro-ROS (OpenCR) ----
# sudoパスワードは ~/.microros_sudo_pass から読み込む (権限600にしておくこと)
# 先に sudo -v で認証を済ませておくと、同じタブ内のスクリプトの sudo はパスワードなしで通る
gnome-terminal --tab --title="1: micro-ROS OpenCR" -- bash -c "
if [ -f '$SUDO_PASS_FILE' ]; then
    sudo -S -p '' -v < '$SUDO_PASS_FILE' && echo 'sudo認証OK' || echo 'sudo認証に失敗しました'
else
    echo 'パスワードファイルがありません: $SUDO_PASS_FILE (手入力になります)'
fi
cd '$BASE_DIR/script' && bash ./startmicrorosOpenCRttyACM0.sh
echo '--- 終了しました ---'
exec bash"

sleep 2

# ---- タブ2: Wi-Fi接続 ----
gnome-terminal --tab --title="2: Wi-Fi" -- bash -c "
cd '$BASE_DIR/script'
if bash ./connect_wifi.sh; then
    touch '$READY_FLAG'
else
    touch '$FAIL_FLAG'
fi
exec bash"

sleep 1

# ---- タブ3: teleop (Wi-Fi接続完了を待ってから実行) ----
gnome-terminal --tab --title="3: teleop" -- bash -c "
echo 'Wi-Fi接続の完了を待っています... (最大 $WAIT_TIMEOUT 秒)'
for ((t = 0; t < $WAIT_TIMEOUT; t++)); do
    [ -f '$READY_FLAG' ] && break
    if [ -f '$FAIL_FLAG' ]; then
        echo 'Wi-Fi接続に失敗したため teleop の起動を中止しました。'
        exec bash
    fi
    sleep 1
done
if [ ! -f '$READY_FLAG' ]; then
    echo 'タイムアウトしました。teleop を起動しません。'
    exec bash
fi
echo 'Wi-Fi接続を確認しました。teleop を起動します。'
cd '$BASE_DIR/webXrUI' && bash ./start_teleop.sh
echo '--- 終了しました ---'
exec bash"

echo "3つのタブを起動しました。"
```

### autostart_robot.sh

```bash
#!/bin/bash
# GUIログイン後に自動で端末を開き、次の2つをタブで実行するスクリプト
#   タブ1: script/startmicrorosOpenCRttyACM0.sh  (/dev/ttyACM0 の出現を待ってから実行)
#   タブ2: script/connect_wifi.sh                (指定SSIDに接続)
#
# 使い方:
#   ./autostart_robot.sh --install    自動起動に登録
#   ./autostart_robot.sh --uninstall  自動起動を解除
#   ./autostart_robot.sh --now        待ち時間なしで今すぐ実行(動作テスト用)
#
# このスクリプトは script/ がある親ディレクトリに置いてください。

# ===== 設定 =====
BASE_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SELF="$BASE_DIR/$(basename "${BASH_SOURCE[0]}")"
SUDO_PASS_FILE="$HOME/.microros_sudo_pass"     # micro-ROS用sudoパスワード(権限600)
ASKPASS="$HOME/.microros_askpass.sh"           # sudo自動入力用ヘルパー(自動生成)
START_DELAY=10                                 # ログイン後、起動するまでの待ち時間(秒)
SERIAL_DEV=/dev/ttyACM0                        # OpenCRのデバイス
SERIAL_TIMEOUT=60                              # デバイス出現を待つ最大秒数
LOG_FILE="$HOME/.robot_autostart.log"          # 自動起動時のログ
AUTOSTART_FILE="$HOME/.config/autostart/robot-autostart.desktop"
# ================

# ---- 登録・解除 ----
case "${1:-}" in
    --install)
        mkdir -p "$(dirname "$AUTOSTART_FILE")"
        cat > "$AUTOSTART_FILE" << DESKTOP
[Desktop Entry]
Type=Application
Name=Robot Autostart
Comment=micro-ROS と Wi-Fi接続を自動起動
Exec=/bin/bash "$SELF"
Terminal=false
X-GNOME-Autostart-enabled=true
DESKTOP
        chmod +x "$SELF"
        echo "自動起動に登録しました: $AUTOSTART_FILE"
        exit 0
        ;;
    --uninstall)
        rm -f "$AUTOSTART_FILE"
        echo "自動起動を解除しました。"
        exit 0
        ;;
    --now)
        START_DELAY=0
        ;;
esac

# エラーをデスクトップ通知とログに出す
notify_error() {
    echo "[エラー] $1"
    command -v notify-send >/dev/null 2>&1 && notify-send "Robot Autostart" "$1"
}

# 自動起動時は画面に出力先がないのでログファイルに記録
[ "${1:-}" = "--now" ] || exec >> "$LOG_FILE" 2>&1
echo "==== $(date '+%Y-%m-%d %H:%M:%S') 起動 ===="

sleep "$START_DELAY"   # デスクトップの準備が整うのを待つ

# ---- 事前チェック ----
if ! command -v gnome-terminal >/dev/null 2>&1; then
    notify_error "gnome-terminal が見つかりません。"; exit 1
fi
for f in script/startmicrorosOpenCRttyACM0.sh script/connect_wifi.sh; do
    [ -f "$BASE_DIR/$f" ] || { notify_error "見つかりません: $BASE_DIR/$f"; exit 1; }
done

# ---- sudo自動認証の準備 ----
# パスワードファイルの中身を返すだけの小さなプログラム(askpass)を作り、
# micro-ROSのタブ内の sudo はすべてこれを使ってパスワードを自動入力する
if [ -f "$SUDO_PASS_FILE" ]; then
    chmod 600 "$SUDO_PASS_FILE"
    printf '#!/bin/sh\ncat "%s"\n' "$SUDO_PASS_FILE" > "$ASKPASS"
    chmod 700 "$ASKPASS"
else
    rm -f "$ASKPASS"
    notify_error "sudoパスワードファイルがありません: $SUDO_PASS_FILE (sudoは手入力になります)"
fi

# ---- タブ1: micro-ROS (新しいウィンドウを開く) ----
gnome-terminal --window --title="1: micro-ROS OpenCR" -- bash -c "
echo '$SERIAL_DEV を待っています... (最大 $SERIAL_TIMEOUT 秒)'
for ((t = 0; t < $SERIAL_TIMEOUT; t++)); do
    [ -e '$SERIAL_DEV' ] && break
    sleep 1
done
if [ ! -e '$SERIAL_DEV' ]; then
    echo '$SERIAL_DEV が見つかりません。OpenCRの接続を確認してください。'
    exec bash
fi
if [ -x '$ASKPASS' ]; then
    # このタブとmicro-ROSスクリプト内の sudo を、自動でパスワード入力するものに置き換える
    export SUDO_ASKPASS='$ASKPASS'
    sudo() { command sudo -A \"\$@\"; }
    export -f sudo
    if sudo -v; then
        echo 'sudo認証OK'
    else
        echo 'sudo認証に失敗しました。$SUDO_PASS_FILE のパスワードを確認してください。'
    fi
else
    echo 'パスワードファイルがありません: $SUDO_PASS_FILE (sudoは手入力になります)'
fi
cd '$BASE_DIR/script' && bash ./startmicrorosOpenCRttyACM0.sh
echo '--- 終了しました ---'
exec bash"

sleep 2

# ---- タブ2: Wi-Fi接続 (上のウィンドウにタブを追加) ----
gnome-terminal --tab --title="2: Wi-Fi" -- bash -c "
cd '$BASE_DIR/script' && bash ./connect_wifi.sh
echo '--- 終了しました ---'
exec bash"

echo "端末を起動しました。"
```

### script/connect_wifi.sh

```bash
#!/bin/bash
# 指定したSSIDをスキャンして見つかったら接続するスクリプト
# 対象: Ubuntu 22.04 (NetworkManager / nmcli)
#
# 使い方:
#   ./connect_wifi.sh                 # スクリプト内の既定SSIDに接続
#   ./connect_wifi.sh MySSID          # SSIDを引数で指定
#   WIFI_PASSWORD=xxxx ./connect_wifi.sh MySSID   # パスワードを環境変数で指定

set -u

# ===== 設定 =====
SSID="${1:-MyRobotAP}"                    # 接続したいSSID
PASSWORD="${WIFI_PASSWORD:-your_password}" # パスワード(初回接続時のみ使用)
IFACE="${WIFI_IFACE:-wlan0}"               # 無線インターフェース名
MAX_RETRY=10                               # 最大試行回数
INTERVAL=5                                 # 試行間隔(秒)
# ================

log() { echo "[$(date '+%H:%M:%S')] $*"; }

# nmcli の有無を確認
if ! command -v nmcli >/dev/null 2>&1; then
    log "nmcli が見つかりません。NetworkManager が必要です。"
    exit 1
fi

# 現在接続中のSSIDを取得
current_ssid() {
    nmcli -t -f ACTIVE,SSID dev wifi list ifname "$IFACE" 2>/dev/null \
        | awk -F: '$1=="yes"{print $2; exit}'
}

# 接続後の情報表示
show_status() {
    log "接続成功: SSID=$SSID"
    ip -4 addr show "$IFACE" | awk '/inet /{print "  IPアドレス: " $2}'
}

# Wi-Fi を有効化
nmcli radio wifi on

for ((i = 1; i <= MAX_RETRY; i++)); do
    # すでに目的のSSIDに接続済みなら終了
    if [ "$(current_ssid)" = "$SSID" ]; then
        log "すでに $SSID に接続済みです。"
        show_status
        exit 0
    fi

    log "スキャン中... ($i/$MAX_RETRY) 対象SSID: $SSID"
    nmcli dev wifi rescan ifname "$IFACE" >/dev/null 2>&1   # 連続実行時の失敗は無視
    sleep 3

    # スキャン結果に目的のSSIDがあるか確認
    if nmcli -t -f SSID dev wifi list ifname "$IFACE" | grep -Fxq "$SSID"; then
        log "$SSID が見つかりました。接続します。"

        # 保存済みの接続プロファイルがあればそれを使う
        if nmcli -t -f NAME con show | grep -Fxq "$SSID"; then
            nmcli con up id "$SSID" ifname "$IFACE" && { show_status; exit 0; }
        else
            nmcli dev wifi connect "$SSID" password "$PASSWORD" ifname "$IFACE" \
                && { show_status; exit 0; }
        fi
        log "接続に失敗しました。"
    else
        log "$SSID が見つかりません。"
    fi

    sleep "$INTERVAL"
done

log "$MAX_RETRY 回試行しましたが接続できませんでした。"
exit 1
```

