# C06 - RSI loop vs controller clock drift: results (2026-11-09 03:09 - 03:31)

Found while analysing C05 E610 (the L3 shadow rehearsal): reply latency mean 0.90 ms but p99
3.4 ms on a 4 ms cycle, and the launch log said `controller_manager: update rate is 250 Hz`
although `hw_rsisim.launch.xml` and `hw_real.launch.xml` set 1000.

## Cause

- A plain `<param name="update_rate" value="1000"/>` on a node in a launch file is passed as a
  `/**` wildcard parameter. The node-specific `controller_manager: update_rate: 250` in
  `ros2_controllers_<mode>.yaml` wins, so controller_manager slept on a fixed 4 ms grid (the
  controllers took the wildcard 1000 and logged "should be less than or equal" warnings).
- Humble's `ros2_control_node` (2.54.0) sleeps until `next_iteration_time += period`. A state
  packet that arrives while it sleeps waits in the socket until the next tick.
- On one PC the simulator and the node share a clock, so the phase hardly moves (C04, E610 looked
  fine). The KR C4 sends by its own crystal. If it runs fast, the arrival phase sweeps through the
  whole cycle (every 20 s at 200 ppm, every 80 s at 50 ppm). The reply latency then ramps 0 -> 4 ms,
  replies go late, and two packets queue so the stale one is never answered.

Fix (`94872e8`): `kr3_bringup/config/rsi_loop.yaml`, a node-specific `update_rate: 1000` loaded after
the controllers file in `hw_rsisim` and `hw_real`. The 1 ms sleep is always shorter than the RSI
cycle, so `read()` is already waiting when the packet arrives (as in ROS-Industrial's
`kuka_rsi_hw_interface`, which has no sleep). The simulator got `--clock-ppm` (launch
`rsi_clock_ppm`) to reproduce the drift. A = before the fix (workspace with the old launch file),
B = the fix. Shadow mode (connected, never armed), the L3 controller settings of C05.

## Results

| Run | Variant | Controller clock | Duration | Late or missing | Stale-IPOC replies | Reply latency mean / p99 / max [ms] | RSI |
|---|---|---|---|---|---|---|---|
| E610 (C05) | A | same as PC | 10 min | 1 | 0 | 0.90 / 3.43 / 4.91 | kept running |
| E620 | A | +200 ppm | 3 min | **660** | 651 | 2.40 / 4.04 / 4.60 | kept running (consecutive count max 2) |
| E621 | B | +200 ppm | 3 min | 0 | 0 | 0.15 / 0.20 / 4.01 | kept running |
| E622 | B | -200 ppm | 3 min | 1 | 0 | 0.21 / 0.27 / 1.37 | kept running |
| E623 | B | +50 ppm, all late counted | 10 min | 0 | 0 | 0.18 / 0.31 / 1.53 | kept running |
| E624 | A | +50 ppm, all late counted | **30 s** | 10 | 9 | 3.15 / 4.00 / 4.05 | **stopped: RSI timeout** |

Data: `/data/kr3/runs/sil/2026-11-09/E62*` (`kr3_rsi_sim_stats.txt`, `launch.log`).

## Verdict

- The defect is real and would have hit the first L3 session: with a KR C4 crystal 50 ppm fast
  (a normal tolerance) and the strict reading of the ETHERNET Timeout (all late replies count),
  RSI stops after about 30 s. With the consecutive reading it keeps running, but answers about
  1.5 % of the cycles late or with a stale correction.
- With the fix the loop is clocked by the controller: p99 0.2-0.3 ms at +-200 ppm, no stale replies,
  no late reply in 10 min at +50 ppm with every late reply counted.
- C04's L2 results stand (fixed phase on one PC), but its loop-jitter pre-check (E550) measured the
  250 Hz grid, not the loop that will run at L3: repeat it with C05 (E610/E616 at HEAD).
- Unknowns left for the arm: the real crystal offset (measure it: the PC log's RSI stats give the
  mean packet period; 4 ms x (1 - ppm)) and which Timeout reading KSS 8.3 / RSI 3.3 uses.
