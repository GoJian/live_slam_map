#!/usr/bin/env bash
# Install / remove live-map.service (live_map ADR 0001). The live map then starts at boot and holds
# the RealSense; flight_recorder attaches to it while recording (flight_recorder ADR 0004).
#   scripts/install_service.sh            install, enable and start
#   scripts/install_service.sh --status
#   scripts/install_service.sh --remove   stop, disable, delete the unit (recorder opens the camera itself again)
# Listen-only: the service talks to no flight controller. Install only with the owner's go-ahead.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
UNIT=/etc/systemd/system/live-map.service
USER_NAME="${SUDO_USER:-$(id -un)}"
case "${1:-}" in
  --status) systemctl status live-map --no-pager || true; cat /run/live-map/state.json 2>/dev/null; echo; exit 0 ;;
  --remove) sudo systemctl disable --now live-map 2>/dev/null || true; sudo rm -f "$UNIT"; sudo systemctl daemon-reload
            echo "live-map.service removed"; exit 0 ;;
  "") ;;
  *) echo "usage: $0 [--status|--remove]" >&2; exit 2 ;;
esac
[ -f "$ROOT/install/setup.bash" ] || { echo "build first: scripts/build.sh" >&2; exit 1; }
sudo tee "$UNIT" >/dev/null <<UNIT_EOF
[Unit]
Description=Live map onboard: RealSense + cuVSLAM + nvblox, listen-only (live_map ADR 0001)
After=network-online.target
Wants=network-online.target

[Service]
User=$USER_NAME
RuntimeDirectory=live-map
RuntimeDirectoryMode=0755
Environment=LIVE_MAP_RUN=/run/live-map
Environment=HOME=$(getent passwd "$USER_NAME" | cut -d: -f6)
ExecStart=$ROOT/scripts/run.sh
# ros2 launch leaves its container running on SIGTERM; SIGINT to the whole group stops it cleanly
KillSignal=SIGINT
KillMode=control-group
TimeoutStopSec=30
# ros2 launch exits 1 when interrupted: a stop (console Pause) is then 'inactive', not 'failed'.
# Restart=always still restarts it after any exit it did not ask for.
SuccessExitStatus=1
Restart=always
RestartSec=5
Nice=-5

[Install]
WantedBy=multi-user.target
UNIT_EOF
sudo systemctl daemon-reload
sudo systemctl enable --now live-map
echo "live-map.service installed and started; state: /run/live-map/state.json"
