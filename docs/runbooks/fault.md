# Runbook: faults

| Symptom | Supervisor | What to do |
|---|---|---|
| RSI stopped on the controller (late/missing packets) | FAULT (watchdog) | Acknowledge on the smartPAD; check `jitter_from_bag` on the session bag; check CPU load and kernel |
| Cable unplugged / link lost | FAULT (link lost) | Reconnect; `ros2 run kr3_tools kuka_net_check`; restart RSI program |
| Driver killed | FAULT (watchdog) | Restart launch; supervisor returns to SHADOW once states flow |
| `could not activate joint_trajectory_controller` | FAULT | `ros2 service call /controller_manager/list_controllers ...`; check hardware interface claims |

Recovery is always explicit: fix the cause, acknowledge on the smartPAD, then
`ros2 run kr3_tools kuka_cli ack --reason "acknowledged on smartPAD, cause: ..."` (FAULT -> SHADOW, needs
fresh joint states), then arm again. Every unexpected stop goes in the incident log with its run_id.

Deliberate failure-mode tests for P3 (with the lab owner, arm stationary): unplug Ethernet,
kill the driver, overload the CPU. Expected: controller stops safely, supervisor reports FAULT.
The watchdog -> FAULT -> ack path is already covered at L0 by `test_l0_supervisor_gate.cpp`.
