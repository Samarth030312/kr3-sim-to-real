# Lab 3 - Ghost pick-and-place on the real arm (supervised, L3)

Prerequisites: Lab 2 done, SOP signed, supervisor present, T1.
1. Follow `docs/runbooks/startup.md` for the real arm (max_speed 0.1).
2. Tape marks at the virtual object positions from `cell.yaml`.
3. Run the pick-place app with `trials:=5`. Watch the TCP reach the tape marks while the
   virtual gripper attaches the virtual blocks in RViz.
4. Record the session; compute jitter with `ros2 run kr3_tools kuka_cli jitter runs/<bag>`.
Remember: a virtual object is invisible to a person walking into the cell.
