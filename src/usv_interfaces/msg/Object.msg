# Object msg
#
# Padding: some nodes fill the list with entries that are not objects.
# Discard an entry if color is -1 or 5, or if type is "ignore" or "NaN".

# Position [m]. The frame depends on the topic:
#   /obj_list_global                  NED (x north, y east)
#   /obj_list, /bebblebrox/objects/*  body (x forward, y starboard)
float64 x
float64 y

# Velocity [m/s]. 0 for buoys, only simulated moving obstacles fill it
float64 v_x
float64 v_y

int8 color # -1)ignore, 0)red, 1)green, 2)blue, 3)yellow, 4)black, 5)padding, 6)white, 7)light off

# Buoys:      round, marker
# Shapes:     circle, plus, square, triangle, duck
# Simulation: boat, picture
# Padding:    ignore, NaN
string type

string uuid # stable over time only after global_obstacle_register_node
float32 confidence # detector score [0,1]
builtin_interfaces/Time last_seen