from gps_to_ned import gps_to_ned
import numpy as np

origin_lat = 51.516701
origin_lon = -3.247509
origin_alt = 19.0

print("Bridge centre:")
print(gps_to_ned(origin_lat, origin_lon, origin_alt,
                 origin_lat, origin_lon, origin_alt))

lat_10m_north = origin_lat + (10 / 6378137.0) * (180 / np.pi)

print("10 m north:")
print(gps_to_ned(lat_10m_north, origin_lon, origin_alt,
                 origin_lat, origin_lon, origin_alt))