# Runbook: first L3 session - the KR C4 in the loop (shadow, then first motion)

Rehearsed at L2 with the same commands and the same controller settings: campaign C05
(`experiments/campaigns/C05_l3_rehearsal.sh`). Gates before this session (`l3_bringup.md`):
mastering checked (2026-11-08, all marks aligned), P1 kinematics 0.28 mm / 0.07 deg.
People: lab owner at the smartPAD, second person at the PC and the e-stop. **T1 only.**

Everything below is recorded automatically: `mode:=real` sessions go to
`/data/kr3/runs/hil/<date>/` (session bag, experiment DB, launch log). Write every smartPAD
message you see into the session notes (code + text), no photos needed.

## A. PC (once, 10 min)

1. `sudo ~/Projects/kr3-cell-platform/scripts/host/kuka-network.sh` - creates the `kuka-kli`
   profile and the firewall rules. Prints the result at the end.
2. Cable: PC Ethernet port (`enp7s0`) to the KR C4 **KLI** port (the port the previous Windows
   laptop used).
3. `nmcli con up kuka-kli`, then `ping -c 3 172.31.1.147` - answers expected (KLI).
4. Gate B:
   ```bash
   docker run --rm --network host -v ~/.cache/kr3_ws/install:/ws/install:ro kr3:dev bash -c 'source /opt/ros/humble/setup.bash && source /ws/install/setup.bash && ros2 run kr3_tools kuka_net_check'
   ```
   PASS on link, address, route, ping. "ARP MAC unexpected" only means the controller's MAC
   differs from the old laptop's record: write the new MAC down, not a stop.

## B. Controller (smartPAD, user group Expert, 20 min)

1. **Archive first**: USB stick in, *File > Archive > USB > All*.
2. **RSI network address 10.10.1.147/24** (RSI talks on its own subnet). Two possible menus,
   depending on what this KSS 8.3 shows; take a photo of the screen you use:
   - *Windows tool*: user group Administrator, *Start-up > Service > Minimize HMI*, Windows
     Start menu > *RSI-Network* > *RSI Ethernet* > *New* > *Edit* > IP `10.10.1.147`,
     mask `255.255.255.0` > OK, close, restore the HMI.
   - *Network configuration*: *Start-up > Network configuration > Activate advanced
     configuration* > add an interface, IP `10.10.1.147`, mask `255.255.255.0`; the dialog asks
     how packets are received: choose the real-time / RSI (UDP) option.
   - If neither exists: stop and send me photos of *Start-up > Network configuration*.
3. **Copy the files** (USB stick with `krc_files/kr3_rsi/`), Navigator:
   - `kr3_rsi.src` and `krc_files/kr3_p1/kr3_p1_poses.src` -> `KRC:\R1\Program`
   - `kr3_rsi.rsi`, `kr3_rsi.rsi.diagram`, `kr3_rsi.rsi.xml`, `kr3_rsi_ethernet.xml` ->
     `KUKA_DISK (C:\) > KRC > ROBOTER > Config > User > Common > SensorInterface`
4. **Cold start with reload**: *Shutdown* > tick *Force cold start* and *Reload files* >
   *Reboot control PC*. (Mains stays on: the battery fault does not matter for a reboot.)
5. After the reboot: user group Expert again, T1, **program override 10 %** (status bar
   override field), confirm the messages, write down any new RSI message.
6. PC: `ping -c 3 10.10.1.147` - answers expected (RSI address). If not: back to step 2.

## B2. P1 poses, gate D (25 min, no PC link needed)

Yesterday's 12 poses hold the jog-table guide angles, not the displayed values, so they do not
count for the gate. `kr3_p1_poses` drives to 19 exact poses (`krc_files/kr3_p1/README.md`).

1. Jog options: **tool 0, base 0** (status bar shows them instead of T? B?).
2. Navigator > `kr3_p1_poses` > Select, hold enabling + Start. It goes HOME, then stops (HALT) at
   each pose. Poses 1-3 and 17-19 swing A1 behind the arm: look before you press Start.
3. At each stop: *Display > Actual position > Cartesian*, type X Y Z A B C into
   `krc_files/kr3_p1/p1_poses_to_fill.csv` (axis columns are already filled), then Start again.
4. PC:
   ```bash
   cd ~/Projects/kr3-cell-platform/krc_files/kr3_p1 && docker run --rm -v ~/.cache/kr3_ws/install:/ws/install:ro -v $PWD:/p kr3:dev bash -c 'source /opt/ros/humble/setup.bash && source /ws/install/setup.bash && ros2 run kr3_tools fk_validate /p/p1_poses_to_fill.csv --out /p/fk_validation.csv'
   ```
   Pass: >= 15 poses, < 1 mm, < 0.1 deg. Yesterday's guide-angle data gave 0.28 mm / 0.07 deg.

## C. Shadow: the controller in the loop, the arm does not move (30 min in short holds)

T1 programs run only while the enabling switch **and** the Start key are held. Release = stop.

1. smartPAD: Navigator > `R1\Program` > `kr3_rsi` > **Select**.
2. Hold enabling switch + **Start**: the arm drives at 10 % axis speed to HOME
   {0, -90, 90, 0, 90, 0}. Message *Programmed path reached (BCO)*: release, press again.
3. The program stops at **"!!! Attention - Sensor correction goes active !!!"**.
   **Do not confirm yet.**
4. PC (second person):
   ```bash
   cd ~/Projects/kr3-cell-platform && KR3_RT=1 scripts/sim.sh launch mode:=real controller_ip:=10.10.1.147 client_ip:=10.10.1.101 max_speed:=0.1
   ```
   then `scripts/sim.sh logs -f` until: *waiting up to 90.0 s for the first RSI packet*.
5. **Within 90 s**: confirm the warning, hold enabling + Start. The PC log shows
   **"RSI connected: start A1..A6 = 0.000 -90.000 90.000 0.000 90.000 0.000 deg"**, then the
   supervisor **LINK_OK -> SHADOW**. The arm must not move. Keep holding (minutes at a time).
   If the 90 s pass: `scripts/sim.sh stop`, reset the program on the smartPAD, start again at 1.
6. PC, while holding: `scripts/sim.sh run ros2 run kr3_tools kuka_cli status` - SHADOW,
   joint_state_age < 0.01 s. Compare A1..A6 on the smartPAD with the PC (within 0.01 deg).
7. Release Start: the program stops. Note what the PC log says (missed cycles, RSI stop) - this
   is the first real measurement of what a stop does to the link. If the controller stops
   sending while the program is stopped, our driver reports `RSI connection lost` after 25
   missed cycles (100 ms) and the supervisor goes to FAULT: expected here, not a stop criterion.
   Recover: `scripts/sim.sh stop`, reset the program on the smartPAD, start again at C1.
   Write down which one happened (link kept / link lost).
8. From the `RSI stats` line in the PC log write down the mean packet period: 4 ms x (1 - ppm)
   is the controller's clock offset against this PC (C06: the loop is immune to it now).

## D. First motion (only if C was clean)

1. Program running again (C1-C5), PC in SHADOW.
2. PC: `scripts/sim.sh run ros2 run kr3_tools kuka_cli arm --reason "T1, zone clear, <your name>"`
3. PC, while the smartPAD holds enabling + Start:
   ```bash
   scripts/sim.sh run ros2 run kr3_tools fault_inject --ros-args -p fault:=none -p travel:=0.0698 -p speed:=0.05 -p accel:=0.5 -p repeats:=2 -p report_file:=/runs/first_motion.json
   ```
   A1 turns **4 deg** and back at 0.05 rad/s (3 deg/s). Expected: `end error < 0.1 deg`.
4. Release anything = stop. The controller clamps every correction at 5 deg (AXISCORR) and
   stops RSI above 6 deg (AXISCORRMON); the PC limits commands to 5 deg as well.

## E. Faults on steel (only if D was clean)

Same tool, `-p fault:=disarm` then `-p fault:=watchdog`, `-p travel:=0.0698 -p speed:=0.05
-p accel:=0.5 -p fault_after:=0.4 -p repeats:=3`. Compare with C05 (L2): disarm stop
9-11 ms / 0.02 deg; watchdog 0.1 s at L3 (0.5 s in simulation).

## F. End

`scripts/sim.sh run ros2 run kr3_tools kuka_cli disarm --reason "session end"`, release, reset
the program on the smartPAD, `scripts/sim.sh stop`, shut the controller down via the HMI
(*Shutdown*, wait for a dark screen) before the main switch.

## Stop at once if

- the arm moves in SHADOW, or moves more than commanded;
- any RSI error on the smartPAD you cannot explain, or RSI stops on its own while you hold Start;
- the PC log shows `RSI connection lost` or `clamped` during step D;
- anything on the smartPAD differs from this page.
Write it down, `scripts/sim.sh stop`, and send me the launch log
(`/data/kr3/runs/hil/<date>/launch_*_real.log`).
