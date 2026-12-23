#!/bin/bash
# CH340 (1a86:7523) 被 brltty 抢占后 /dev/ttyUSB* 会立刻消失。
# 本脚本禁用 brltty，并创建 /dev/CH341USB* 符号链接供 esp32_tool 使用。
set -euo pipefail

RULE_PATH=/etc/udev/rules.d/99-ch341-usb.rules

echo "[1/4] stop / mask brltty (claims CH340 as braille)"
systemctl stop brltty-udev.service 2>/dev/null || true
systemctl mask brltty-udev.service 2>/dev/null || true
systemctl stop brltty.service 2>/dev/null || true
systemctl disable brltty.service 2>/dev/null || true
systemctl mask brltty.service 2>/dev/null || true
# 若仍被 udev 拉起，可彻底卸载：
# apt-get remove -y brltty

echo "[2/4] install udev rule -> ${RULE_PATH}"
cat > "${RULE_PATH}" <<'EOF'
# QinHeng CH340 / CH341 USB-UART
SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="7523", \
  MODE="0666", GROUP="dialout", SYMLINK+="CH341USB%n", ENV{ID_MM_PORT_IGNORE}="1"
SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="7522", \
  MODE="0666", GROUP="dialout", SYMLINK+="CH341USB%n", ENV{ID_MM_PORT_IGNORE}="1"
SUBSYSTEM=="usb", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="7523", ENV{ID_MM_DEVICE_IGNORE}="1"
EOF

echo "[3/4] reload udev"
udevadm control --reload-rules
udevadm trigger

echo "[4/4] rebind ch341 if needed"
IFACE=""
# Interface path looks like .../3-2:1.0; parent device is .../3-2 (strip :N.M).
for d in /sys/bus/usb/devices/*:*; do
  [ -e "$d" ] || continue
  parent="${d%:*}"
  v=$(cat "${parent}/idVendor" 2>/dev/null || true)
  p=$(cat "${parent}/idProduct" 2>/dev/null || true)
  if [ "$v" = "1a86" ] && { [ "$p" = "7523" ] || [ "$p" = "7522" ]; }; then
    IFACE=$(basename "$d")
    break
  fi
done

if [ -n "${IFACE}" ]; then
  if [ ! -e "/sys/bus/usb/devices/${IFACE}/driver" ]; then
    echo "  binding ch341 to ${IFACE}"
    if ! echo "${IFACE}" > /sys/bus/usb/drivers/ch341/bind 2>/tmp/ch341_bind.err; then
      echo "  bind failed: $(cat /tmp/ch341_bind.err 2>/dev/null)"
      echo "  trying USB reauthorize..."
      parent_sys="/sys/bus/usb/devices/${IFACE%:*}"
      echo 0 > "${parent_sys}/authorized" 2>/dev/null || true
      sleep 0.3
      echo 1 > "${parent_sys}/authorized" 2>/dev/null || true
    fi
  else
    echo "  ${IFACE} already bound"
  fi
else
  echo "  CH340 interface not found in sysfs"
fi

sleep 1
echo
echo "USB:"
lsusb | grep -i '1a86' || true
echo "nodes:"
ls -l /dev/ttyUSB* /dev/CH341USB* 2>/dev/null || echo "  (still missing — unplug/replug the CH340, then re-run ls)"
echo
echo "Done. Re-open esp32_tool and refresh the port list."
