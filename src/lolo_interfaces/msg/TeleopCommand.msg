# Teleoperation intent from a source node (lolo_teleop). Normalised: the mux applies limits.
# NOT a safety function. A software stop does not replace a hardware emergency stop.
std_msgs/Header header

float32 speed         # -1 (full reverse) .. +1 (full forward), 0 = stop
float32 steer         # -1 (full right) .. +1 (full left); positive = left (ROS yaw)
int8 lift             # -1 lower, 0 none, +1 raise; only honoured while enable is true
bool enable           # deadman / key alive; false means zero drive and lift cancel
bool stop_request     # latched stop request; cleared only by a new claim
bool slow             # true = slow speed mode
