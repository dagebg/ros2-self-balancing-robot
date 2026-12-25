#!/usr/bin/env bash
# Sets up a Raspberry Pi with a fresh Ubuntu Server 24.04 and starts the robot software on it.
#
#   tools/setup-pi.sh user@robot-pi.local
#
# Sends the images built on this computer (see docs/source/deployment/docker.md), so nothing has to
# be published. Can be repeated at any time, for example to update the software.
set -euo pipefail

IMAGES=(ghcr.io/dagebg/ros2-self-balancing-robot/{robot,web}:latest)

on_pi() {
  local boot="${BOOT:-/boot/firmware}"
  cloud-init status --wait || true # the first start still installs packages

  # The ESP32 needs the full UART: Bluetooth off, no login console on it.
  for line in "[all]" enable_uart=1 dtoverlay=disable-bt; do
    if [ "$line" = "[all]" ] && grep -qx dtoverlay=disable-bt "$boot/config.txt"; then
      break
    fi
    echo "$line" | sudo tee -a "$boot/config.txt" >/dev/null
  done
  sudo sed -i -E 's/console=(serial0|ttyAMA0|ttyS0),[0-9]+ ?//g' "$boot/cmdline.txt"

  if ! command -v docker >/dev/null; then
    # A fresh Ubuntu installs updates in the background: wait for them, and ask no questions.
    sudo apt-get -o DPkg::Lock::Timeout=600 update
    sudo DEBIAN_FRONTEND=noninteractive NEEDRESTART_MODE=a \
      apt-get -o DPkg::Lock::Timeout=600 install -y docker.io docker-compose-v2
  fi
  sudo usermod -aG docker,dialout "$USER"
  rm -f "$HOME/.env" # an earlier version of this script selected the serial port there
}

if [ "${1:-}" = "--on-pi" ]; then
  on_pi
  exit
fi

PI="${1:?usage: tools/setup-pi.sh user@host}"
cd "$(dirname "$0")/.."
docker image inspect "${IMAGES[@]}" >/dev/null
scp tools/setup-pi.sh docker/compose.yaml "$PI:"
ssh -t "$PI" "bash setup-pi.sh --on-pi && sudo reboot" || true # the reboot ends the connection
echo "Der Pi startet neu ..."
sleep 20
until ssh -o ConnectTimeout=5 "$PI" test -c /dev/ttyAMA0; do sleep 3; done
docker save "${IMAGES[@]}" | gzip -1 | ssh "$PI" "gunzip | docker load && docker compose up -d"
echo "Fertig. Web-App: http://${PI#*@}:8080"
