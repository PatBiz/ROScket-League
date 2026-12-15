# Command sent by the behavior tree to the force field controller. The controller sums the
# enabled motor schemas and turns the result into a velocity on /cmd_vel.

# Frame of the target point. An empty frame_id disables the attraction schema.
std_msgs/Header header
geometry_msgs/Point target

# Weight of each motor schema, in m/s. Zero disables the schema.
float64 attraction_gain
float64 repulsion_gain
float64 wander_gain

# When true, the controller publishes override_cmd as is and ignores the schemas. The tree
# uses it to stop the robot or to free it from a local minimum.
bool override
geometry_msgs/Twist override_cmd
