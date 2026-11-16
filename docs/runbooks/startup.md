# Runbook: start-up (simulation and real arm)

## Simulation (any laptop)
```bash
ros2 launch kr3_bringup cell.launch.xml mode:=mock rviz:=true
```
The supervisor goes OFFLINE -> LINK_OK -> SHADOW -> ARMED (auto-arm, sim only, once).
Check: `ros2 topic echo --once /cell/status` shows `motion_allowed: true`.

## Real arm (L3) - T1 only, two people for the first sessions
1. Cell clear; e-stop tested; smartPAD in **T1**; speed override at the agreed ceiling.
2. `ros2 run kr3_tools kuka_net_check` must PASS.
3. On the smartPAD: select and start the RSI program (confirm the RSI_MOVECORR / correction warning).
4. ```bash
   ros2 launch kr3_bringup cell.launch.xml mode:=real max_speed:=0.1
   ```
   Supervisor: OFFLINE -> LINK_OK (ping) -> SHADOW (joint states). **No auto-arm in real mode.**
5. Start a recording: `ros2 run kr3_tools kuka_cli record --tag <session>`.
6. Operator confirms T1, zone clear, enabling switch held, then:
   `ros2 run kr3_tools kuka_cli arm --reason "T1, zone clear, <name>"`.
7. Work. Disarm when done: `ros2 run kr3_tools kuka_cli disarm --reason "session end"`.
8. Stop launch (Ctrl-C), stop the RSI program on the smartPAD, log the session.

Launch refuses `mode:=real` with `max_speed` above 0.25.
