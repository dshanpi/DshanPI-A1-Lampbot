"""Thermal trip for the commissioned five-axis desk demo, in degrees C."""

# A stop threshold on reported servo temperatures, not an ambient rating.
# Never modify the hardware alarm registers or the maintenance profiles.
DESK_TRIP_C = 60


def valid_desk_temperatures(temps):
    return (isinstance(temps, (list, tuple)) and len(temps) == 5 and
            all(type(t) in (int, float) and 0 < t < DESK_TRIP_C for t in temps))
