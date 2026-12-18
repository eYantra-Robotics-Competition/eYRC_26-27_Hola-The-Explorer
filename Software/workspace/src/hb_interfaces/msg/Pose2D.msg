# The pose of one robot on the arena, from the overhead camera.
# Arena frame: origin at the top-left corner, x to the right, y down, in centimetres.

int32 id      # the robot's marker ID: 11 = r1, 12 = r2, 13 = r3
float32 x     # the robot's centre, cm
float32 y     # the robot's centre, cm
float32 w     # heading, rad, -pi to pi: 0 = facing +x (right), -pi/2 = facing up, grows clockwise
