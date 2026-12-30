# Lift supervisor status (lolo_controller). NOT a safety function.
std_msgs/Header header

uint8 STATE_IDLE=0
uint8 STATE_MOVING=1
uint8 STATE_FAULT=2

uint8 state
string reason             # fault reason; empty otherwise
float64 fork_height       # tine top above floor [m] = 0.045 + 2 x stage height (PROVISIONAL)
float64 mast_position     # mast_lift_joint [m]
float64 carriage_position # fork_carriage_joint [m]
float64 stage_difference  # |mast - carriage| [m]
