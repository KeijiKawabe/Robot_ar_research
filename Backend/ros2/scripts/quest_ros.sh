#!/usr/bin/env bash
# Quest の localhost を PC へ転送する (10000: ROS、8000: 操作サーバー、8001: 音声認識)。
set -u
adb=${ADB:-$(command -v adb.exe || command -v adb || true)}
if [[ -z $adb ]]; then
    echo '[Quest] adb.exe または adb が見つかりません。' >&2
    exit 1
fi

connect_quest() {
    local devices serial rules port
    devices=$(timeout 6 "$adb" devices -l) || return 1
    serial=$(awk '$2 == "device" && / model:Quest([_[:space:]]|$)/ {print $1}' <<< "$devices")
    if [[ -z $serial || $serial == *$'\n'* ]]; then
        echo 'USB デバッグを許可した Quest を 1 台接続してください。'
        return 1
    fi
    rules=$(timeout 6 "$adb" -s "$serial" reverse --list) || return 1
    for port in 10000 8000 8001; do
        if ! grep -Eq "[[:space:]]tcp:$port tcp:$port[[:space:]]*\$" <<< "$rules"; then
            timeout 6 "$adb" -s "$serial" reverse --no-rebind "tcp:$port" "tcp:$port" >/dev/null || return 1
        fi
    done
    echo 'Quest → PC (ROS 10000 / 操作 8000 / 音声 8001) 接続設定済み'
}

if [[ $# == 0 ]]; then
    connect_quest
    exit $?
fi

# 親の compose 起動コマンドが動いている間だけ、抜き差し後の転送を復旧する。
previous=''
while kill -0 "$1" 2>/dev/null; do
    message=$(connect_quest 2>&1) || message="${message:-ADB 接続失敗} 再試行します。"
    if [[ $message != "$previous" ]]; then
        echo "[Quest] $message"
        previous=$message
    fi
    sleep 5
done
