# I/O map (P7)

| Signal | KR C4 number | Direction | Logic | Safe state on power/air loss | ROS name |
|---|---|---|---|---|---|
| Gripper close valve | $OUT[ ] | DO | 24 V = close | hold (pneumatic) | gripper/close |
| Gripper open valve | $OUT[ ] | DO | 24 V = open | - | gripper/open |
| Jaw closed reed switch | $IN[ ] | DI | | | gripper/closed |
| Jaw open reed switch | $IN[ ] | DI | | | gripper/open |
| Vacuum OK (if vacuum tool) | $IN[ ] | DI | | release | vacuum/ok |
