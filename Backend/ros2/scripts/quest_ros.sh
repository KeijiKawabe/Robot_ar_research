#!/usr/bin/env bash
# Quest の localhost:10000 を PC の ROS-TCP-Endpoint へ転送する。
set -u
adb=${ADB:-$(command -v adb.exe || command -v adb || true)}
if [[ -z $adb ]]; then
    echo '[Quest] adb.exe または adb が見つかりません。' >&2
    exit 1
fi

connect_quest() {
    local devices serial rules
    devices=$(timeout 6 "$adb" devices -l) || return 1
    serial=$(awk '$2 == "device" && / model:Quest([_[:space:]]|$)/ {print $1}' <<< "$devices")
    if [[ -z $serial || $serial == *$'\n'* ]]; then
        echo 'USB デバッグを許可した Quest を 1 台接続してください。'
        return 1
    fi
    rules=$(timeout 6 "$adb" -s "$serial" reverse --list) || return 1
    if ! grep -Eq '[[:space:]]tcp:10000 tcp:10000[[:space:]]*$' <<< "$rules"; then
        timeout 6 "$adb" -s "$serial" reverse --no-rebind tcp:10000 tcp:10000 >/dev/null || return 1
    fi
    echo 'Quest → ROS (tcp:10000) 接続設定済み'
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
