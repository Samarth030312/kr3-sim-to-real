# Runbook: L2 protocol SIL and L3 real KR C4 over RSI (package `kr3_rsi`)

The RSI path is our own code, the same at L2 and L3:

| Part | Language | Role |
|---|---|---|
| `rsi_protocol` | C11 | Bounded, allocation-free parser/formatter for the RSI `<Rob>` state and `<Sen>` reply |
| `kr3_rsi_sim` | C | Plays the KR C4 at L2: 4/12 ms absolute-time cycle, AK correction through delay + first-order lag, datasheet axis ranges and speeds, RSI timeout stop |
| `kr3_rsi/RsiHardwareInterface` | C++ | ros2_control plugin used at L2 **and** L3: answers every packet with the echoed IPOC, clamps commands to the URDF limits and to 1 deg per cycle |

The KR C4 is the clock. `read()` blocks on the UDP socket until the next state packet
(up to 8 ms), and `controller_manager` runs with `update_rate: 1000` in rsisim/real, so its own
sleep never delays a reply. The loop runs at the RSI cycle (250 Hz).

## L2: protocol SIL (any laptop)

```bash
ros2 launch kr3_bringup cell.launch.xml mode:=rsisim
```

`hw_rsisim.launch.xml` starts `kr3_rsi_sim` (sending to 127.0.0.1:59152) and
`ros2_control_node` with our plugin. The plugin binds `0.0.0.0:59152` and answers the sender
of each packet, so the URDF's `client_ip` (172.31.1.101, the KLI address) need not exist on
the laptop. Twin knobs from P4: the `rsi_lag_ms`, `rsi_delay_cycles`, `rsi_cycle_ms` and
`rsi_max_late` arguments of `hw_rsisim.launch.xml`.

Simulator statistics (cycles, late/missing replies, reply latency p50/p99/max, send jitter)
are written on exit to `$KR3_LOG_DIR/kr3_rsi_sim_stats.txt` (default `/tmp`).

Run the simulator on its own against any RSI client:

```bash
ros2 run kr3_rsi kr3_rsi_sim --client-ip 127.0.0.1 --client-port 59152 --lag-ms 20 --delay-cycles 2
```

Tests: `kr3_rsi/test/test_rsi_protocol.cpp` (protocol robustness),
`kr3_rsi/test/test_rsi_sim_loop.cpp` (4 ms loop, limits, lag/delay, RSI timeout) and
`kr3_bringup/test/test_l2_rsisim.cpp` (full stack: arm, 250 Hz loop, trajectory through UDP,
connection loss -> FAULT).

## L3: the real KR C4

Controller side (with the lab owner; every file goes into `krc_files/` first):
1. RSI Ethernet XML: `IP_NUMBER` 172.31.1.101, `PORT` 59152, `SENTYPE` `ImFree`, send
   `AIPos` (and `RIst`, `Delay`, `IPOC` as in the default ROS-I configuration), receive `AK`
   (A1-A6) and `Stop`.
2. RSI context: `AXISCORR` in **absolute** mode with correction limits (start conservative,
   e.g. +-5 deg per axis while testing), `ETHERNET` object timeout matching your tolerance.
3. KRL program: move to a start pose, `RSI_CREATE`, `RSI_ON(#ABSOLUTE)`, `RSI_MOVECORR()`.

Cell PC side:

```bash
ros2 run kr3_tools kuka_net_check
```

```bash
ros2 launch kr3_bringup cell.launch.xml mode:=real max_speed:=0.1
```

Then start the RSI program on the smartPAD (T1, enabling switch). The plugin waits up to
30 s for the first packet, latches the start position (AK is relative to it) and accepts packets
only from 172.31.1.147. If 25 consecutive packets are missed (100 ms), `read()` returns ERROR,
the hardware component leaves ACTIVE, and the cell supervisor goes to FAULT
("hardware 'kr3' is unconfigured - joint states are frozen"). The KR C4 also stops RSI motion
on its own side. Recovery: fix the cause, restart the RSI program, restart the launch,
acknowledge, arm.

Why the supervisor watches the hardware state: when a hardware interface fails, Humble's
controller_manager keeps the joint state broadcaster running and it republishes frozen values,
so a watchdog on message age alone would never trip. The supervisor polls
`/controller_manager/list_hardware_components` every 100 ms and treats joint states as stale
while any component is not ACTIVE.

Real-time: run the cell PC on a lowlatency or PREEMPT_RT kernel. The plugin does no heap
allocation in `read()`/`write()`. Measure with the simulator first, then with the controller
(the KR C4 reports late packets in `<Delay>`).

## Measured in the cloud container (L2, shared 4-core VM, no RT kernel)

One 8 s run of `test_l2_rsisim`:
- 1999 cycles, 1974 replies, 15 late (0.75 %), max 8 consecutive
- reply latency p50 0.29 ms, p99 0.83 ms, max 3.3 ms
- worst send jitter 32 ms (a VM stall)
- driver: mean period 4.03 ms
- connection loss: declared 100 ms after the last packet, supervisor FAULT about 80 ms later

These numbers are what a non-RT, shared VM gives. Expect a much tighter tail on the cell PC
with an RT kernel. The P3 gate (p99 jitter < 1 ms over 10 min) must be measured there.
