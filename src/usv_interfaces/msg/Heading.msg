std_msgs/Header header

# Modo de solucion de la SBG (0-4, ver SbgEkfStatus)
uint8 status

bool heading_valid   # Error de heading < 1 grado
bool mag_ref_used    # Magnetometro usado y valido en la solucion (ultimos 3 s)

float64 yaw          # Heading en radianes, NED, [-pi, pi]