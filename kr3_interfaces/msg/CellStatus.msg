# Published by kr3_supervisor on /cell/status (latched-ish, 10 Hz + on every transition).
builtin_interfaces/Time stamp
string mode                    # OFFLINE | SIM_ONLY | LINK_OK | SHADOW | ARMED | MOVING | FAULT
string hw_mode                 # mock | gz | rsisim | real
bool motion_allowed            # true only in ARMED / MOVING
float64 max_speed_scaling      # velocity scaling every motion client must respect (0..1)
string last_transition_reason
float64 joint_state_age_s      # age of the newest /joint_states message
string gated_controller        # controller the supervisor activates/deactivates
bool gated_controller_active
