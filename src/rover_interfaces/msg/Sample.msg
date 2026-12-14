# Sample of the registry (rover_mission sample_registry_node): one message per new sample or
# status change
uint8 DETECTED=0
uint8 EXTRACTED=1                       # deposited in the container
uint8 NOT_EXTRACTED=2                   # approach or pick failed: excluded for a cooldown

uint32 id
string color                            # red | green | blue | yellow
geometry_msgs/PoseStamped pose          # mean of the estimates (odom)
uint8 status
