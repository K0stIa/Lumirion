#!/usr/bin/env bash
# Put the InnoMaker CAM-IMX296Mono-GS / Color-GS into external-trigger mode, so the
# Teensy (firmware/vlp16-head) starts every exposure through the XTR input.
#
#   sudo tools/imx296_trigger_mode.sh on   [--bus 4]   # CAM1 on Pi 5 = bus 4, CAM0 = bus 6
#   sudo tools/imx296_trigger_mode.sh off  [--bus 4]
#   sudo tools/imx296_trigger_mode.sh status [--bus 4]
#   sudo tools/imx296_trigger_mode.sh persist          # module parameter on every boot
#
# Two ways to switch, use whichever your kernel supports:
#  1. Kernel module parameter (Raspberry Pi kernels whose imx296 driver has
#     `trigger_mode`): the driver itself programs trigger mode at every stream start,
#     so nothing is lost when libcamera power-cycles the sensor. Preferred.
#  2. Direct register writes over I2C, the sequence used by InnoMaker's i2c.py /
#     imx296_trigger (https://github.com/INNO-MAKER/cam-imx296raw-trigger):
#     0x300A=1, 0x3000=1, 0x3000=0, 0x300B=1, 0x30AE=1, 0x300A=0 at address 0x1a.
#     Run it with no camera stream open (InnoMaker: "device did not ACK" or
#     "still free-runs" means a stream was running).
#
# In trigger mode the sensor delivers no frames without pulses: start the head
# controller's trigger schedule ('t30') or a keepalive ('k500') before libcamera
# times out.
set -euo pipefail

CMD="${1:-status}"
shift || true
BUS=4
ADDR=0x1a
while [[ $# -gt 0 ]]; do
  case "$1" in
    --bus) BUS="$2"; shift 2 ;;
    --addr) ADDR="$2"; shift 2 ;;
    *) echo "unknown option $1" >&2; exit 2 ;;
  esac
done

PARAM=/sys/module/imx296/parameters/trigger_mode

reg_write() {  # reg16 value
  local reg=$1 val=$2
  i2ctransfer -f -y "$BUS" w3@"$ADDR" $(( (reg >> 8) & 0xff )) $(( reg & 0xff )) "$val"
}

reg_read() {  # reg16 -> value
  local reg=$1
  i2ctransfer -f -y "$BUS" w2@"$ADDR" $(( (reg >> 8) & 0xff )) $(( reg & 0xff )) r1
}

i2c_sequence() {  # 1 = on, 0 = off
  local en=$1
  command -v i2ctransfer >/dev/null || { echo "install i2c-tools (sudo apt install i2c-tools)" >&2; exit 1; }
  if pgrep -f -a 'rpicam|libcamera|camera_ros|camera_node' >/dev/null; then
    echo "warning: a camera process seems to be running; stop it first" >&2
  fi
  reg_write 0x300A 0x01
  reg_write 0x3000 0x01
  reg_write 0x3000 0x00
  reg_write 0x300B "$en"
  reg_write 0x30AE "$en"
  reg_write 0x300A 0x00
}

show() {
  if [[ -e $PARAM ]]; then
    echo "kernel trigger_mode parameter: $(cat "$PARAM")"
  else
    echo "kernel trigger_mode parameter: not available in this kernel (use I2C writes)"
  fi
  if command -v i2ctransfer >/dev/null; then
    for r in 0x300B 0x30AE; do
      printf '%s = %s\n' "$r" "$(reg_read $r 2>/dev/null || echo 'no ACK (sensor powered down or streaming)')"
    done
  fi
}

case "$CMD" in
  on|off)
    v=$([[ $CMD == on ]] && echo 1 || echo 0)
    if [[ -w $PARAM ]]; then
      echo "$v" > "$PARAM"
      echo "kernel trigger_mode=$v (applied at the next stream start)"
    else
      i2c_sequence "$v"
      echo "I2C trigger sequence written on bus $BUS ($CMD)"
    fi
    ;;
  persist)
    echo "options imx296 trigger_mode=1" > /etc/modprobe.d/imx296-trigger.conf
    echo "wrote /etc/modprobe.d/imx296-trigger.conf; reboot (or reload imx296) to apply"
    [[ -e $PARAM ]] || echo "note: this kernel's imx296 has no trigger_mode parameter; use 'on' via I2C after each boot" >&2
    ;;
  status) show ;;
  *) echo "usage: $0 on|off|status|persist [--bus N]" >&2; exit 2 ;;
esac
