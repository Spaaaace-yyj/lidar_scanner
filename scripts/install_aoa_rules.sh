#!/usr/bin/env bash
set -euo pipefail
scanner_workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
scanner_user="${SUDO_USER:-$(id -un)}"
if ! getent group plugdev >/dev/null; then sudo groupadd plugdev; fi
sudo usermod -aG plugdev "$scanner_user"
sudo install -m 0644 "$scanner_workspace/config/udev/70-lidar-scanner-aoa.rules" /etc/udev/rules.d/70-lidar-scanner-aoa.rules
sudo udevadm control --reload-rules
sudo udevadm trigger --subsystem-match=usb
printf 'USB 规则已安装。首次加入 plugdev 后请注销重新登录，再重新插线。\n'
