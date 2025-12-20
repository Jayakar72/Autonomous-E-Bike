import pyrebase
import numpy as np
from geopy import distance
import json
from subprocess import call
import math
import heapq

# mats = None
# 
# with open('fetched_waypoints_to_astar.json', 'r') as json_file:
#     mats = json.load(json_file)


class Waypoint:
    def __init__(self, x, y):
        self.x = x
        self.y = y

    def __str__(self):
        return f"({self.x}, {self.y})"

    def __eq__(self, other):
        return self.x == other.x and self.y == other.y

    def __hash__(self):
        return hash((self.x, self.y))


def rtk():
    call(["python", "nav_rtk.py"])
    return "rtkcode triggered successfully"


def haversine_distance(lat1, lon1, lat2, lon2):
    R = 6371  # Earth radius in kilometers
    dLat = math.radians(lat2 - lat1)
    dLon = math.radians(lon2 - lon1)
    lat1 = math.radians(lat1)
    lat2 = math.radians(lat2)
    a = math.sin(dLat / 2) ** 2 + math.sin(dLon / 2) ** 2 * math.cos(lat1) * math.cos(lat2)
    c = 2 * math.atan2(math.sqrt(a), math.sqrt(1 - a))
    return R * c * 1000  # Convert to meters

def astar(start_coords, goal_coords, waypoints_coordinates):
    start = Waypoint(*start_coords)
    goal = Waypoint(*goal_coords)

    waypoints = [Waypoint(coord[0], coord[1]) for coord in waypoints_coordinates]

    open_set = []   # Priority queue to keep track of nodes to visit
    came_from = {}  # Dictionary to keep track of the optimal path

    g_score = {waypoint: float('inf') for waypoint in waypoints}
    g_score[start] = 0

    f_score = {waypoint: float('inf') for waypoint in waypoints}
    f_score[start] = haversine_distance(start.x, start.y, goal.x, goal.y)

    heapq.heappush(open_set, (f_score[start], start))

    while open_set:
        _, current = heapq.heappop(open_set)

        if current == goal:
            return reconstruct_path(came_from, current, start)
        for neighbor in get_neighbors(current, waypoints, min_distance=2.0, max_distance=6.0):
            tentative_g_score = g_score[current] + haversine_distance(current.x, current.y, neighbor.x, neighbor.y)

            if tentative_g_score < g_score[neighbor]:
                came_from[neighbor] = current
                g_score[neighbor] = tentative_g_score
                f_score[neighbor] = g_score[neighbor] + haversine_distance(neighbor.x, neighbor.y, goal.x, goal.y)
                heapq.heappush(open_set, (f_score[neighbor], neighbor))

    return None

def reconstruct_path(came_from, current, start):
    total_path = [current]
    while current != start:
        current = came_from[current]
        total_path.insert(0, current)
    return total_path

def get_neighbors(waypoint, waypoints, min_distance, max_distance):
    neighbors = [neighbor for neighbor in waypoints if min_distance <= haversine_distance(waypoint.x, waypoint.y, neighbor.x, neighbor.y) <= max_distance]
    return neighbors

# Function to read waypoints from a file
def read_waypoints_from_file(file_path):
    waypoints = []
    with open(file_path, 'r') as file:
        for line in file:
            lat, lon = map(float, line.strip().split())
            waypoints.append([lat, lon])
    return waypoints


if __name__ == "__main__":
    # Read waypoints from the file
    waypoints_coordinates = read_waypoints_from_file('waypoints.txt')

    print(len(waypoints_coordinates))

    start_coords = [17.6018678 , 78.1268210]
    print("start coordinates",start_coords)# Define the start coordinates
    goal_coords = waypoints_coordinates[-1]
    print("goal coordinates",goal_coords)# Define the goal coordinates from the fetched JSON

    shortest_path = astar(start_coords, goal_coords, waypoints_coordinates)

    if shortest_path:
        print("Shortest Path:")
        waypoints_list = [(waypoint.x, waypoint.y) for waypoint in shortest_path]
        for waypoint in shortest_path:
            print(waypoint)

    else:
        print("No path found.")

    if waypoints_list:
        D = [list(b) for b in waypoints_list]
        print(D)
        with open('return_waypoints.json', 'w') as json_file:
            json.dump(D, json_file)
        rtk()

