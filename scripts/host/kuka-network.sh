#!/usr/bin/env bash
# kuka-network.sh - the dev PC side of the KR C4 link (run once with sudo, idempotent).
#
#   sudo scripts/host/kuka-network.sh          # create / update the profile and the firewall rules
#   sudo scripts/host/kuka-network.sh --check  # only show what is configured
#
# Ethernet port enp7s0 -> KR C4 KLI port. One NetworkManager profile "kuka-kli" with two addresses:
#   172.31.1.101/16  KLI subnet (controller Windows/KLI side 172.31.1.147: ping, kuka_net_check)
#   10.10.1.101/24   RSI subnet (controller RSI Ethernet 10.10.1.147, set with RSI-Network;
#                    the internal KRC network 192.168.0.253/16 rules out 192.168.1.x)
# No gateway, no DNS, never the default route: Wi-Fi keeps the internet. Autoconnect off: bring it
# up when the cable is in (nmcli con up kuka-kli). Firewall: UDP 59152 in, only from the controller.
# Nothing else on the PC is changed; other connection profiles stay.
set -euo pipefail
IF=enp7s0
CON=kuka-kli
[ "${1:-}" = --check ] && { nmcli -f NAME,DEVICE,TYPE con show | grep -E "NAME|$CON" || true;
  nmcli -g ipv4.addresses,ipv4.gateway,ipv4.never-default,connection.autoconnect con show "$CON" 2>/dev/null || echo "no $CON profile";
  ufw status numbered | grep -E '59152|Status' || true; exit 0; }
[ "$(id -u)" = 0 ] || { echo "run with sudo"; exit 1; }
ip link show "$IF" >/dev/null || { echo "no interface $IF"; exit 1; }

if nmcli -t -f NAME con show | grep -qx "$CON"; then
  echo "updating $CON"
  nmcli con mod "$CON" connection.interface-name "$IF"
else
  echo "creating $CON"
  nmcli con add type ethernet ifname "$IF" con-name "$CON"
fi
nmcli con mod "$CON" ipv4.method manual ipv4.addresses "172.31.1.101/16,10.10.1.101/24" \
  ipv4.gateway "" ipv4.dns "" ipv4.never-default yes ipv4.ignore-auto-dns yes \
  ipv6.method disabled connection.autoconnect no 802-3-ethernet.mtu 1500

# firewall: RSI replies are answers to the controller's packets, but the first packet must get in
ufw allow in on "$IF" from 10.10.1.147 to any port 59152 proto udp comment 'KUKA RSI (RSI subnet)'
ufw allow in on "$IF" from 172.31.1.147 to any port 59152 proto udp comment 'KUKA RSI (KLI address)'

echo
echo "done. With the cable in:  nmcli con up $CON"
echo "check:                    ping -c 3 172.31.1.147   (KLI)    ping -c 3 10.10.1.147   (RSI, after RSI-Network)"
"$0" --check
