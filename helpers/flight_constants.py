# Normal takeoff altitude above home, in metres; flying_mav hovers at this altitude
HOVER_ALTITUDE_M = 10

# Allowed difference from the target altitude, in metres
ALTITUDE_TOLERANCE_M = 0.5

# Max time to wait until the takeoff altitude is reached (measured ~8 s; margin for CI)
TAKEOFF_TIMEOUT_S = 30

# Max time to wait until the vehicle lands and disarms (measured ~25 s; margin for CI)
LANDING_TIMEOUT_S = 60

# Allowed altitude drift of a vehicle that stays on the ground, in metres
GROUND_TOLERANCE_M = 0.3

# How long to watch that the altitude does not change (on the ground it must end before the 10 s auto-disarm)
ALTITUDE_WATCH_S = 4

# Compass direction of the move, in degrees
NORTH_DEG = 0

# Distance of the move, in metres
MOVE_DISTANCE_M = 20

# Allowed horizontal distance from the expected point, in metres
POSITION_TOLERANCE_M = 1

# Max time to wait until the vehicle reaches the point (measured ~5 s; margin for CI)
MOVE_TIMEOUT_S = 20
