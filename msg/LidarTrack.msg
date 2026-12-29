# One robot-sized lidar cluster tracked by lidar_tracker (README.md, lidar_tracker).
std_msgs/Header header            # stamp = when position is true (end of the scan sweep); frame_id = map
uint32 id                         # changes when a track expires and is found again
geometry_msgs/Point position      # centroid of the visible surface, m; z = lidar height
geometry_msgs/Vector3 velocity    # m/s
float32 width                     # widest extent of the latest cluster, m
uint32 hits                       # sweeps that supported this track
builtin_interfaces/Time last_return  # capture time of the latest supporting sweep
uint8 UNCHECKED=0                 # the camera has not looked, or that look has expired
uint8 ENEMY=1                     # matched an assigned camera target
uint8 CHECKED_EMPTY=2             # the camera looked and no target was assigned
uint8 label
