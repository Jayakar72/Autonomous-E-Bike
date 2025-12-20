import numpy as np

# Haversine formula to calculate distance between two GPS coordinates
def haversine(coord1, coord2):
    R = 6371e3  # Radius of the Earth in meters
    lat1, lon1 = np.radians(coord1)
    lat2, lon2 = np.radians(coord2)

    delta_lat = lat2 - lat1
    delta_lon = lon2 - lon1

    a = np.sin(delta_lat / 2)**2 + np.cos(lat1) * np.cos(lat2) * np.sin(delta_lon / 2)**2
    c = 2 * np.arctan2(np.sqrt(a), np.sqrt(1 - a))

    distance = R * c  # Distance in meters
    return distance

# Waypoints coordinates
waypoints_coordinates =[[17.601918, 78.126816],
[17.601948, 78.126816],
[17.601977, 78.126815],
[17.602010, 78.126815],
[17.602031, 78.126803],
[17.602036, 78.126784],
[17.602034, 78.126752],
[17.602034, 78.126723]
]






# Calculate distances between each pair of consecutive waypoints
distances_meters = []
for i in range(len(waypoints_coordinates) - 1):
    distance = haversine(waypoints_coordinates[i], waypoints_coordinates[i + 1])
    distances_meters.append(distance)
    # Print the distance between each pair of waypoints
    print(f"Distance from waypoint {i} to waypoint {i + 1} ({waypoints_coordinates[i]} to {waypoints_coordinates[i + 1]}): {distance:.2f} meters")

# Alternatively, you can also print all distances at once
# print("Distances (meters):", distances_meters)