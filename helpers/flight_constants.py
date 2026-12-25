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

# Throttle stick in the middle, in microseconds; too high to enter STABILIZE on the ground, holds the altitude in flight
MID_THROTTLE_PWM = 1500

# Values of SIM_GPS1_ENABLE: the simulated GPS
GPS_OFF, GPS_ON = 0, 1

# Delay before the battery failsafe starts in the failsafe tests, in seconds (BATT_LOW_TIMER; the default is 10 s)
BATTERY_DELAY_S = 3

# Allowed difference between the set and the measured battery voltage, in volts (less than the 0.1 V steps of the tests)
VOLTAGE_TOLERANCE_V = 0.05

# Max time until SYS_STATUS shows a new battery voltage (measured under 0.5 s; margin for CI)
VOLTAGE_TIMEOUT_S = 10
