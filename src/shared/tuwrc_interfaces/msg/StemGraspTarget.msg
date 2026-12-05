# Metres, quaternion XYZW, capture time in header (not replay publication time).
std_msgs/Header header
string target_id
string source_id
bool replay
bool registration_verified
string selection_mode
geometry_msgs/Pose node_pose
geometry_msgs/Vector3 stem_tangent
float64 stem_diameter_m
float64 confidence
# Joint 6 is travel PER JAW, not total opening and not radians.
float64 jaw_opening_m
# Matching arrays of alternative orientations at the same cutting/grasp point.
geometry_msgs/Pose[] grasp_poses
geometry_msgs/Pose[] pregrasp_poses
# Observed occupied voxel centres in header.frame_id; target contact region is
# represented separately as a cylinder so only jaws may touch that region.
geometry_msgs/Point[] obstacle_centers
float64 obstacle_size_m
