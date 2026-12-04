#!/usr/bin/env bash
# Run alongside the WebXR dataflow while the Quest is connected over ADB.
set -eu
command -v turnserver >/dev/null || { echo 'Install coturn to use WebXR over USB.' >&2; exit 1; }
relay_ip=$(ip -o -4 addr show up scope global | awk 'NR == 1 {split($4,a,"/"); print a[1]}')
if [[ -z $relay_ip ]]; then
  echo 'WebRTC needs a non-loopback IPv4 address on the host.' >&2
  exit 1
fi

umask 077
state="${XDG_RUNTIME_DIR:-/run/user/$(id -u)}/openarm-usb-webrtc"
mkdir -p "$state"
exec 9>"$state/lock"
flock -n 9 || { echo 'USB relay already running. Open https://localhost:8443/ on the Quest.'; exit 0; }
token=$(openssl rand -hex 24)
port=38478
relay_pid=
quest_port=
cleanup() {
  if [[ -n $relay_pid ]]; then kill "$relay_pid" 2>/dev/null || true; wait "$relay_pid" || true; fi
  if [[ -n $quest_port ]]; then adb reverse --remove "tcp:$quest_port" >/dev/null || true; fi
  rm -f "$state/ice.json" "$state/turn.conf" "$state/turn.log" "$state/turn.pid" "$state/turn.sqlite"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

# The relay accepts clients through local ADB and forwards only to this host.
cat > "$state/turn.conf" <<CONFIG
listening-ip=127.0.0.1
listening-port=$port
relay-ip=$relay_ip
allowed-peer-ip=$relay_ip
denied-peer-ip=0.0.0.0-255.255.255.255
denied-peer-ip=::-ffff:ffff:ffff:ffff:ffff:ffff:ffff:ffff
realm=openarm-usb
lt-cred-mech
user=quest:$token
no-cli
no-tls
no-dtls
no-udp
no-tcp-relay
no-multicast-peers
relay-threads=1
pidfile=$state/turn.pid
userdb=$state/turn.sqlite
log-file=stdout
CONFIG
if ss -H -ltn "sport = :$port" | read -r _; then
  echo "TCP port $port is already in use by another process." >&2
  exit 1
fi
turnserver -c "$state/turn.conf" >"$state/turn.log" 2>&1 &
relay_pid=$!
for ((i=0; i<50; i++)); do
  if ss -H -ltnp "sport = :$port" | grep -q "pid=$relay_pid,"; then break; fi
  if ! kill -0 "$relay_pid" 2>/dev/null; then cat "$state/turn.log" >&2; exit 1; fi
  sleep 0.1
done
if ! ss -H -ltnp "sport = :$port" | grep -q "pid=$relay_pid,"; then
  echo 'TURN listener did not start.' >&2
  exit 1
fi
adb reverse tcp:8443 tcp:8443 >/dev/null
quest_port=$(adb reverse tcp:0 "tcp:$port")
printf '{"iceTransportPolicy":"relay","iceServers":[{"urls":"turn:127.0.0.1:%s?transport=tcp","username":"quest","credential":"%s"}]}\n' "$quest_port" "$token" > "$state/ice.tmp"
mv "$state/ice.tmp" "$state/ice.json"
echo 'USB relay ready. Open or refresh https://localhost:8443/ on the Quest. Keep this terminal open.'
wait "$relay_pid"
