#!/usr/bin/env bash
# Install / remove lidar-ptp.service: ptp4l as the gPTP grandmaster on the lidar's wired port, so the
# Livox lidar stamps its points and IMU with this computer's clock (sensor fusion F0, 2027-01-01).
#   scripts/install_ptp.sh            install, enable at boot and start
#   scripts/install_ptp.sh --status
#   scripts/install_ptp.sh --remove   stop, disable, delete the unit (the driver stamps on arrival again)
# It sends only PTP frames (Layer 2, 01:80:C2:00:00:0E) on that port; nothing to the flight
# controller. Changes boot behaviour: install only with the owner's go-ahead.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
UNIT=/etc/systemd/system/lidar-ptp.service
CFG=/etc/linuxptp/lidar_ptp.cfg
case "${1:-}" in
  --status) systemctl status lidar-ptp --no-pager || true; exit 0 ;;
  --remove) sudo systemctl disable --now lidar-ptp 2>/dev/null || true; sudo rm -f "$UNIT" "$CFG"
            sudo systemctl daemon-reload; echo "lidar-ptp.service removed"; exit 0 ;;
  "") ;;
  *) echo "usage: $0 [--status|--remove]" >&2; exit 2 ;;
esac
command -v ptp4l >/dev/null || { echo "ptp4l missing: sudo apt-get install linuxptp" >&2; exit 1; }
# the port that holds the live map's host_ip (the lidar's subnet)
HOST_IP=$(python3 -c "import yaml,sys; c=yaml.safe_load(open(sys.argv[1]))
print(next(s['host_ip'] for s in c['sensors'] if s.get('driver')=='livox'))" "$ROOT/src/x650_live_map/config/live_map.yaml")
IFACE=$(ip -o -4 addr show | awk -v ip="$HOST_IP" '$4 ~ "^"ip"/" {print $2; exit}')
[ -n "$IFACE" ] || { echo "no interface holds $HOST_IP (the lidar's subnet)" >&2; exit 1; }
sudo install -m 0644 "$ROOT/src/x650_live_map/config/lidar_ptp.cfg" "$CFG"
sudo tee "$UNIT" >/dev/null <<UNIT_EOF
[Unit]
Description=gPTP grandmaster for the Livox lidar on $IFACE (software timestamps, system clock)
After=network-online.target
Wants=network-online.target

[Service]
ExecStart=/usr/sbin/ptp4l -f $CFG -i $IFACE
Restart=always
RestartSec=5

[Install]
WantedBy=multi-user.target
UNIT_EOF
sudo systemctl daemon-reload
sudo systemctl enable --now lidar-ptp
echo "lidar-ptp.service on $IFACE: $(systemctl is-active lidar-ptp)"
