# Lab 1 - Frames, FK and the KUKA vs ROS conventions (UG, L0)

1. `ros2 launch kr3_description display.launch.xml` - move the sliders; find base, flange, tool0.
2. Set A1..A6 = 0, -90, 90, 0, 0, 0 (KUKA HOME). Read flange position from TF:
   `ros2 run tf2_ros tf2_echo base flange`. Explain each number with the offsets in `docs/frames.md`.
3. In a small C++ program linked against `kr3_common`, convert the TF quaternion to KUKA A, B, C
   with `kr3_common::quaternion_to_abc` (`kr3_common/kuka_frames.hpp`).
   Show that passing (A,B,C) as (roll,pitch,yaw) gives a different matrix.
4. Run `ros2 run kr3_tools fk_validate kr3_tools/examples/poses_template.csv`, then change one x value
   by 2 mm and explain the result.
Deliverable: half a page explaining why tool0 and flange differ by a fixed rotation.
