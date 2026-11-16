# ADR-0002: RSI start path (manual RSI program first, EKI auto-start later)

- Status: proposed - decide in P0 from the options list on the smartPAD
- Context: kuka_drivers can start the RSI program automatically through EKI/mxAutomation if licensed; otherwise the operator selects and starts the RSI KRL program on the smartPAD and ROS connects.
- Decision: use the rsi-only path (operator starts the program in T1) until the inventory proves EKI is installed.
- Consequences: the start-up runbook contains smartPAD steps; the supervisor only reaches SHADOW once joint states flow.
