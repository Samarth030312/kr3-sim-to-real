# ADR-0001: ROS 2 Humble on Ubuntu 22.04 for the cell PC

- Status: accepted (Nov 2026)
- Context: the working teleop setup and the kuka_drivers RSI path have the longest track record on Humble. Humble is EOL May 2027, after this project window.
- Decision: Ubuntu 22.04 + ROS 2 Humble + Gazebo Fortress for the cell PC and the dev image. Never mix distros on one machine.
- Alternatives: Ubuntu 24.04 + Jazzy + Gazebo Harmonic (LTS to 2029, better gz_ros2_control).
- Consequences: a Jazzy port is a planned task for P9 / the next student: build it in Docker, reach the L2 gate there, then switch the cell PC in one planned session. The only Humble-specific pieces are `ign_ros2_control` (-> `gz_ros2_control`) and the Servo parameter layout.
