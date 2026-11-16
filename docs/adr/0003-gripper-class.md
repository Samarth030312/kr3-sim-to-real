# ADR-0003: Gripper class

- Status: proposed - decide at the end of P5 (`gripper_selection.md`)
- Context: KR3 rated payload 2 kg; gripper delivery ~3 months; no new devices in this window.
- Decision (engineer's pick): if compressed air and free KR C4 digital I/O exist, a small pneumatic parallel gripper (plus a vacuum cup as a second tool) driven by KR C4 outputs; design adapter and fingers in Onshape. Otherwise a low-cost electric gripper with Modbus.
- Consequences: the virtual gripper models the same GripperCommand interface; only the backend changes in P8. Run `ros2 run kr3_gripper_sim grip_force --mass <kg>` for every candidate.
