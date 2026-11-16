# Lab 2 - MoveIt planning in simulation (UG, L0/L1)

1. `ros2 launch kr3_bringup cell.launch.xml mode:=mock rviz:=true`
2. In RViz (MotionPlanning panel) plan with pipeline `pilz_industrial_motion_planner`, planner
   PTP, then LIN, to the same goal. Compare paths. Which one matches a KRL `LIN`?
3. Move the goal into the table: why does planning fail? Find the collision object in `kr3_cell/config/cell.yaml`.
4. Disarm the cell (`ros2 run kr3_tools kuka_cli disarm --reason lab2`) and try to execute. What stops you, and where in the code?
5. Run `ros2 run kr3_pick_place pick_place --ros-args -p trials:=10 -p seed:=<your student id>`.
