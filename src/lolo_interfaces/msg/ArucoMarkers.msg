# ArUco markers seen in one image. header: stamp of the image, frame of the camera optical frame.
# marker_ids[i] belongs to poses[i].
std_msgs/Header header
int64[] marker_ids
geometry_msgs/Pose[] poses
