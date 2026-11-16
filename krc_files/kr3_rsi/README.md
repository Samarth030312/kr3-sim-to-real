# kr3_rsi: controller-side RSI files (KSS 8.3, RSI 3.3) for the ROS 2 driver

Derived from ROS-Industrial `kuka_experimental` (`kuka_rsi_hw_interface/krl/KR_C4`, BSD,
branch melodic-devel, fetched 2026-11-09). Byte-exact originals were compared; only these
values differ:

| File | Goes to (controller) | Change against ROS-I |
|---|---|---|
| `kr3_rsi.src` | `KRC:\R1\Program` | routine `kr3_rsi` = file name; start pose = cell HOME {0,-90,90,0,90,0}; approach at 10 % axis speed |
| `kr3_rsi.rsi.xml` | `C:\KRC\ROBOTER\Config\User\Common\SensorInterface` | AXISCORR limits +-5 deg (were +-90); AXISCORRMON 6 deg (90); ETHERNET Timeout 10 (100); config file name |
| `kr3_rsi.rsi` | same | same values in the RSI Visual model |
| `kr3_rsi.rsi.diagram` | same | unchanged |
| `kr3_rsi_ethernet.xml` | same | PC `10.10.1.101`, port `59152`; nothing else: the driver sends exactly the ROS-I elements (`Sen`, `AK`, `IPOC`) |

Why these values
- **+-5 deg / 6 deg**: first sessions move at most 5 deg per axis around the start pose; the
  controller clamps (AXISCORR) and stops RSI above 6 deg (AXISCORRMON). Widen only with a
  CHANGELOG entry after the first sessions.
- **Timeout 10** (40 ms): C03/C04 require the controller to stop faster than our 0.1 s
  watchdog. KUKA does not state whether the counter counts consecutive or all late replies;
  C04 E550 measured 1 late period in 150 000 on this PC. If RSI stops with a timeout on a
  clean link, the counter is cumulative: raise to 25 (100 ms) and log it.
- **Separate RSI subnet 10.10.1.0/24**: RSI 3.x uses its own IP, set with *RSI-Network* on the
  controller (ROS-I KR C4 guide). The internal KRC networks include 192.168.0.253/16, so the
  192.168.1.x example would collide; KLI stays 172.31.1.147/16.

The driver side must match: `ros2 launch kr3_bringup cell.launch.xml mode:=real
controller_ip:=10.10.1.147 client_ip:=10.10.1.101` (port 59152 is the default).
Rehearsed at L2 with the same limits: `mode:=rsisim rsi_corr_limit:=5 rsi_corr_mon:=6
rsi_max_late:=10`. Procedure: `docs/runbooks/l3_bringup.md`.

License: these files are derived from BSD-licensed files, Copyright (c) 2014 Norwegian University
of Science and Technology; the full license text is kept in `kr3_rsi.src`.
