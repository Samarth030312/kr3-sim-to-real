# ADR-0004: Simulator per fidelity level

- Status: accepted
- Decision: L0 ros2_control mock (logic, CI, first day); L1 Gazebo Fortress (collisions, grasp sanity); MuJoCo for grasp physics and RL on HPC; L2 RSI simulator for the protocol; Isaac only for the learning/perception track.
- Rule: simulate a position-controlled arm with the identified delay/filter from P4 - not an effort-controlled arm with invented PID gains. Log the real-time factor; results at RTF 0.3 are not timing evidence.
