#!/usr/bin/env bash
set -euo pipefail
scanner_workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
scanner_user="${SUDO_USER:-$(id -un)}"
if ! getent group plugdev >/dev/null; then sudo groupadd plugdev; fi
sudo usermod -aG plugdev "$scanner_user"
sudo install -m 0644 "$scanner_workspace/config/udev/70-lidar-scanner-aoa.rules" /etc/udev/rules.d/70-lidar-scanner-aoa.rules
sudo udevadm control --reload-rules
sudo udevadm trigger --subsystem-match=usb
printf 'USB 规则已安装。id -nG 已含 plugdev 时无需注销；首次加组且尚未生效时请注销重新登录或运行 newgrp plugdev。然后拔插USB线。\n'
