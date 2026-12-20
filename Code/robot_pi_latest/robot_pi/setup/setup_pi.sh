#!/bin/sh
# setup_pi.sh - one-time Raspberry Pi 4 setup for robot_pi (run from the pi/ folder)
set -e

echo "== packages"
sudo apt update
sudo apt install -y build-essential git

echo "== serial access for $USER"
sudo usermod -aG dialout "$USER"

echo "== fixed device name /dev/robot_uno"
sudo cp setup/99-robot-uno.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger

echo "== allow real-time priority and locked memory for $USER (no sudo needed to run)"
printf '%s - rtprio 90\n%s - memlock unlimited\n' "$USER" "$USER" | \
    sudo tee /etc/security/limits.d/robot.conf > /dev/null

echo "== CPU governor: performance (lasts until reboot; robot_pi runs best with it)"
echo performance | sudo tee /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor > /dev/null || true

echo "== build"
make

cat <<'EOF'

Done. Log out and back in (group + limits), then plug in the Uno and check:
    ls -l /dev/robot_uno

Recommended once (manual, see README): reserve CPU core 3 for the controller by adding
    isolcpus=3
to the single line in /boot/firmware/cmdline.txt, then reboot.
EOF
