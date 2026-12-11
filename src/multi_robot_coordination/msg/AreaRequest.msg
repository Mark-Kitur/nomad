# Peer-to-peer coordination actions
uint8 REQUEST=0
uint8 ACK=1
uint8 GRANT=2
uint8 RELEASE=3
uint8 DENY=4
uint8 CONFIRM=5
uint8 STATE_SYNC=6

# Travel direction
uint8 ENTERING=0
uint8 EXITING=1

string robot_id
string target_robot_id
string area_id

uint8 action
uint8 direction

uint32 request_id
uint32 epoch

# Distance from the robot to the requested entrance when it requested access
float64 priority_distance

# ROS time when the request was created
builtin_interfaces/Time request_time

# Identifies the robot that currently owns or is requesting the reservation
string reservation_owner

string message