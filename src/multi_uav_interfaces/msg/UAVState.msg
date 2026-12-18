# Connection and basic flight flags
bool connected
bool armed
bool flying
string flight_mode

# UAVController FSM status (e.g. DISCONNECTED, STANDBY, ARMED, FLYING, LANDING, LANDED, RTL, ERROR)
string status

# True when an emergency override (RTL / emergency LAND) is active
bool emergency_active

# Local ENU position in meters
geometry_msgs/Point position
