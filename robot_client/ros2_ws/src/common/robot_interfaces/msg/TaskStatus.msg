string task_id
string state
# Negative until Nav2 sends feedback.
float32 distance_remaining
uint16 nav_error_code
string detail

# state remains the legacy summary for existing ROS and MQTT consumers.
string lifecycle
string step
string error_code
uint8 severity
