# One camera exposure: owned pixels, native identifiers and exposure-end TTL.
# Header time is a live estimate, not a key (it can repeat). Use topic / camera
# name and native IDs for identity; do not equate frame IDs between cameras.
std_msgs/Header header
uint64 camera_frame_id
# Native camera-clock nanoseconds, not a global time shared by other cameras.
uint64 camera_time
# Host system clock at the SDK callback, nanoseconds since Unix epoch.
uint64 host_arrival_time
# Exposure-end raw line-status mask; Line3 (bit 3) is the rig's jittered TTL.
int64 line_status
# A zero value is not a missing-data sentinel; check each field's validity.
bool camera_frame_id_valid
bool camera_time_valid
bool line_status_valid
bool synchronized_timestamp_valid
# Decoded encoding and JPEG payload. Same encoder for matched and unmatched.
string format
uint8[] data
int16 brightness
uint32 exposure_time
uint32 max_exposure_time
float32 gain
