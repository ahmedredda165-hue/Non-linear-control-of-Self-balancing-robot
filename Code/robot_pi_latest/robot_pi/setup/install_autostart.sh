#!/bin/sh
# install_autostart.sh - run ONCE, from inside the robot_pi folder:   sh setup/install_autostart.sh
#
# After this, every time the Pi powers on, robot_pi starts by itself in auto-arm mode (-a):
#   power on -> keep the robot still ~3 s (Uno calibrates) -> hold it upright 1 s -> it balances.
# No screen, keyboard or SSH needed.
#
# Undo:   sudo systemctl disable --now robot
set -e

DIR="$(cd "$(dirname "$0")/.." && pwd)"
USER_NAME="$(id -un)"

echo "== building robot_pi in $DIR"
make -C "$DIR" robot_pi

echo "== writing /etc/systemd/system/robot.service (user $USER_NAME)"
sudo tee /etc/systemd/system/robot.service > /dev/null <<EOF
[Unit]
Description=Team 11 self-balancing robot (auto-arm)
After=multi-user.target

[Service]
Type=simple
User=$USER_NAME
WorkingDirectory=$DIR
ExecStart=$DIR/robot_pi -a
Restart=always
RestartSec=2
StandardInput=null
LimitRTPRIO=90
LimitMEMLOCK=infinity

[Install]
WantedBy=multi-user.target
EOF

echo "== enabling it at boot and starting it now"
sudo systemctl daemon-reload
sudo systemctl enable --now robot

cat <<'EOF'

Done. robot_pi now starts by itself at every boot.

Useful commands (over SSH, optional):
  systemctl status robot          is it running?
  journalctl -u robot -f          live output (status lines, ARMED, faults)
  sudo systemctl stop robot       stop it (e.g. before running ./robot_pi by hand)
  sudo systemctl start robot      start it again
  sudo systemctl disable --now robot   turn auto-start off completely
EOF
