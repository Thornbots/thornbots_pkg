# Every live lidar track after one scan, empty when there are none.
std_msgs/Header header  # stamp = end of the scan sweep; frame_id = map
LidarTrack[] tracks
