# Runbook: KLI network on the Ubuntu cell PC (P0, day 1)

Dev PC Ethernet port `enp7s0` to the KR C4 KLI port. Two subnets on one cable:

| Subnet | PC | KR C4 | Used for |
|---|---|---|---|
| 172.31.0.0/16 | 172.31.1.101 | 172.31.1.147 (KLI, from the archive) | ping, `kuka_net_check`, file access |
| 10.10.1.0/24 | 10.10.1.101 | 10.10.1.147 (RSI Ethernet, set with *RSI-Network*) | RSI UDP 59152 |

RSI 3.x on the KR C4 uses its own IP, added with the *RSI-Network* tool on the controller's
Windows side (`docs/runbooks/l3_first_session.md`). The internal KRC networks include
192.168.0.253/16, so the RSI subnet must not be 192.168.x.x.

One script creates the profile `kuka-kli` (both addresses, no gateway, never the default route,
autoconnect off) and the firewall rules (UDP 59152 only from the two controller addresses):

```bash
sudo scripts/host/kuka-network.sh
```

```bash
nmcli con up kuka-kli
```

```bash
ros2 run kr3_tools kuka_net_check
```

Gate: PASS 10 times across 2 reboots. Never join the internal KRC networks (172.17/172.16/192.168.0.x).
Two machines must never use 172.31.1.101 at the same time; the RSI XML points to exactly one client IP.

Real-time readiness: start with the stock/lowlatency kernel and measure
(`sudo cyclictest -m -Sp90 -i200 -h400 -D 5m -q`). Move to PREEMPT_RT if p99 > ~1 ms.
Add yourself to a `realtime` group with `rtprio 98` and `memlock unlimited`; performance
governor; no heavy GUI, browser or training on the machine closing the 4 ms loop.
