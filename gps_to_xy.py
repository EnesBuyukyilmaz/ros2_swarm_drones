#!/usr/bin/env python3
"""GPS waypoint'lerini datum'a gore yerel ENU (x, y) koordinatlarina cevirir."""

import math
import yaml

WAYPOINTS_FILE = "/home/enes/gps_waypoints.yaml"

# Robotun Gazebo'da spawn oldugu nokta. wait_for_datum: false oldugu icin
# navsat_transform ilk GPS fix'ini datum alir; buraya o degeri yazin.
DATUM_LAT = 37.412173071650805
DATUM_LON = -121.998878727967

# WGS-84
A = 6378137.0
F = 1.0 / 298.257223563
E2 = F * (2.0 - F)


def ll_to_enu(lat, lon, lat0, lon0):
    """Kucuk mesafeler icin duzlemsel yaklasim (birkac km'ye kadar cm hassasiyet)."""
    lat0_rad = math.radians(lat0)
    sin_lat0 = math.sin(lat0_rad)
    denom = 1.0 - E2 * sin_lat0 * sin_lat0

    # Meridyen ve normal egrilik yaricaplari
    r_meridian = A * (1.0 - E2) / (denom ** 1.5)
    r_normal = A / math.sqrt(denom)

    north = math.radians(lat - lat0) * r_meridian
    east = math.radians(lon - lon0) * r_normal * math.cos(lat0_rad)
    return east, north


def main():
    if DATUM_LAT is None or DATUM_LON is None:
        raise SystemExit("DATUM_LAT / DATUM_LON degerlerini doldurun.")

    with open(WAYPOINTS_FILE) as f:
        waypoints = yaml.safe_load(f)["waypoints"]

    print(f"datum: {DATUM_LAT}, {DATUM_LON}\n")
    print(f"{'#':>2}  {'x (m)':>10}  {'y (m)':>10}  {'mesafe':>8}  {'yaw':>6}")

    prev = (0.0, 0.0)
    for i, wp in enumerate(waypoints):
        x, y = ll_to_enu(wp["latitude"], wp["longitude"], DATUM_LAT, DATUM_LON)
        step = math.hypot(x - prev[0], y - prev[1])
        print(f"{i:>2}  {x:>10.3f}  {y:>10.3f}  {step:>8.3f}  {wp['yaw']:>6.2f}")
        prev = (x, y)


if __name__ == "__main__":
    main()
