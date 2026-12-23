# Normal takeoff altitude above home, in metres; flying_mav hovers at this altitude
HOVER_ALTITUDE_M = 10

# Allowed difference from the target altitude, in metres
ALTITUDE_TOLERANCE_M = 0.5

# Max time to wait until the takeoff altitude is reached (measured ~8 s; margin for CI)
TAKEOFF_TIMEOUT_S = 30

# Max time to wait until the vehicle lands and disarms (measured ~25 s; margin for CI)
LANDING_TIMEOUT_S = 60
