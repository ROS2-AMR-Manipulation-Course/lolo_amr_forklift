# Safety state published by lolo_safety. NOT a certified safety function.
# The emergency stop is a hardware function: software only READS it and never clears it.
std_msgs/Header header

uint8 SOURCE_UNKNOWN=0
uint8 SOURCE_MOCK=1       # mock hardware value, no real signal
uint8 SOURCE_SIM=2        # simulated signal for Gazebo tests, no real signal
uint8 SOURCE_HARDWARE=3   # real signal (not available: hardware unknown)

uint8 source
bool estop_active         # last reading; true also means "treat as active"
bool state_valid          # false: never received or stale (counts as active)
bool reset_required       # stop was active or lost; a deliberate reset is needed
bool motion_allowed       # true only when valid, released and no reset is required
string reason             # why motion is not allowed; empty when allowed
