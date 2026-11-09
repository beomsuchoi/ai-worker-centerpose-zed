#!/bin/bash
# 호스트(노트북)에서 1회 실행: ZED udev 규칙 설치 (USB/IMU(hidraw) 권한, USB autosuspend 해제)
set -e
DIR=$(cd "$(dirname "$0")" && pwd)
sudo install -m 644 "$DIR/99-slabs.rules" /etc/udev/rules.d/99-slabs.rules
sudo udevadm control --reload-rules
sudo udevadm trigger
echo "완료. ZED M 케이블을 뽑았다가 다시 꽂으세요 (USB 3.0 포트)."
lsusb | grep -i 2b03 || echo "ZED 장치가 아직 안 보입니다 (lsusb 에 2b03 없음)."
