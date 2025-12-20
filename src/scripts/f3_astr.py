import pyrebase
import numpy as np
from geopy import distance
from decimal import Decimal
import numpy as np
import json
from subprocess import call

import geopy.distance
import numpy as np
from geopy import distance

import json
import math
import heapq

mats = None

with open('fetched_waypoints_to_astar.json', 'r') as json_file:
    mats = json.load(json_file)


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
    call(["python", "rtkcode.py"])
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
        for neighbor in get_neighbors(current, waypoints, min_distance= 2.0, max_distance= 3.7):

#        for neighbor in get_neighbors(current, waypoints, min_distance=2.20, max_distance= 9.9 ):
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




if __name__ == "__main__":

#    waypoints_coordinates = [[17.5847496, 78.1221545],[17.5847475, 78.1221764],[17.5847488, 78.122219],[17.5847498, 78.1222607],[17.5847496, 78.1223022],[17.5847518, 78.1223421],[17.5847536, 78.1223865],[17.5847572, 78.1224239],[17.5847565, 78.1224684],[17.5847575, 78.1225124],[17.5847599, 78.1225547],[17.5847617, 78.1225995],[17.5847621, 78.1226415],[17.5847641, 78.1226841],[17.5847637, 78.1227267],[17.5847648, 78.1227682],[17.5847633, 78.122814],[17.5847638, 78.1228621],[17.5847636, 78.1229059],[17.5847385, 78.1229461],[17.5847016, 78.1229616],[17.5846597, 78.1229751],[17.5846183, 78.1229788]]
#    waypoints_coordinates = [[17.6021717, 78.1266258],[17.6021158, 78.1266265],[17.6020276, 78.1266288],[17.6020151, 78.1266429],[17.6020132, 78.1266643],[17.6020138, 78.1267066],[17.6020148, 78.1267659],[17.6020151, 78.1268236],[17.6020164, 78.1268833],[17.602017, 78.1269436],[17.6020186, 78.1270033],[17.6020196, 78.1270697]]

    waypoints_coordinates =[[17.601918, 78.126816],
[17.601948, 78.126816],
[17.601977, 78.126815],
[17.602010, 78.126815],
[17.602031, 78.126803],
[17.602036, 78.126784],
[17.602034, 78.126752],
[17.602034, 78.126723]
]




#     waypoints_coordinates = [[17.6022267, 78.1266268], [17.6021982, 78.1266268],
# [17.6021717, 78.1266271], [17.6021426, 78.1266268], [17.6021148, 78.1266278],
# [17.6020845, 78.1266278], [17.602057, 78.1266278], [17.6020365, 78.1266301],
# [17.602025, 78.1266466], [17.6020202, 78.1266711], [17.6020206, 78.1267059],
# [17.6020215, 78.1267301], [17.6020202, 78.1267663], [17.6020206, 78.1267961],
# [17.6020199, 78.1268249], [17.6020209, 78.1268548], [17.6020202, 78.1268853],
# [17.6020209, 78.1269165], [17.6020212, 78.1269473], [17.6020209, 78.1269768],
# [17.6020209, 78.1270047], [17.6020202, 78.1270338], [17.6020212, 78.1270657],
# [17.6020250, 78.1270952], [17.6020439, 78.1271106], [17.6020698, 78.1271129],
# [17.6021011, 78.1271156], [17.6021324, 78.1271173], [17.6021634, 78.1271193],
# [17.6021973, 78.1271210], [17.6022296, 78.1271227], [17.6022580, 78.1271260],
# [17.6022874, 78.1271280], [17.6023203, 78.1271311], [17.6023523, 78.1271327],
# [17.6023826, 78.1271344], [17.6024069, 78.1271317], [17.6024175, 78.1271083],
# [17.6024207, 78.1270727], [17.6024194, 78.1270261], [17.6024188, 78.1269993],
# [17.6024194, 78.1269664], [17.6024197, 78.1269413], [17.6024191, 78.1269081],
# [17.6024188, 78.1268806], [17.6024184, 78.1268491], [17.6024184, 78.1268229],
# [17.6024181, 78.1267884], [17.6024188, 78.1267589], [17.6024188, 78.1267291],
# [17.6024197, 78.1267049], [17.6024207, 78.1266697], [17.6024149, 78.1266439],
# [17.6024012, 78.1266298]
# ]

#    waypoints_coordinates = [[17.6024721 ,78.1265912],[17.6024128 ,78.1265932],[17.6023545 ,78.1265941],[17.6022983 ,78.1265944],[17.6022405 ,78.1265951],[17.6021835 ,78.126596],[17.6021255 ,78.1265951],[17.6020686, 78.1265988],[17.6020416, 78.1266014],[17.6020219 ,78.1266169],[17.6020116 ,78.1266401],[17.6020089 ,78.1266686],[17.6020109 ,78.1267269],[17.6020132 ,78.1267917],[17.6020125 ,78.12685],[17.6020116 ,78.1269117],[17.6020114 ,78.1269704],[17.6020097 ,78.1270398],[17.6020142 ,78.127059],[17.6020247 ,78.1270781],[17.6020459 ,78.1270973],[17.6020756 ,78.1271083],[17.6021144 ,78.127112],[17.6021715 ,78.1271183],[17.6022286 ,78.1271246],[17.6022849 ,78.1271293],[17.6023315 ,78.1271325],[17.6023712 ,78.1271363],[17.6023986 ,78.1271383],[17.6024542 ,78.1271425],[17.6024749 ,78.1271407],[17.6024925 ,78.1271303],[17.602509 ,78.1271145],[17.6025151 ,78.1270858],[17.6025144 ,78.1270388],[17.6025139 ,78.1269988],[17.6025138 ,78.1269593],[17.6025146 ,78.1269235],[17.6025146 ,78.1268852],[17.6025134 ,78.1268475],[17.6025115 ,78.1268103],[17.6025114 ,78.1267722],[17.6025107 ,78.1267332],[17.6025108 ,78.1266963],[17.6025103 ,78.1266594],[17.6025059 ,78.1266344],[17.6024975 ,78.1266227],[17.6024884 ,78.1266092],[17.6024761 ,78.1265951],[17.6024562 ,78.1265947]]
    print(len(waypoints_coordinates))


#    start_coords = [17.5847496, 78.1221545]

    start_coords = [17.601948, 78.126816]
#    start_coords = [17.6022405, 78.1265951]
    goal_coords = mats

    shortest_path = astar(start_coords, goal_coords, waypoints_coordinates)
    
    if shortest_path:
        print("Shortest Path:")
        waypoints_list = [(waypoint.x, waypoint.y) for waypoint in shortest_path]
        for waypoint in shortest_path:
            print(waypoint)
            
            
    else:
        print("No path found.")
    
    
    if waypoints_list != 0:
        D = [list(b) for b in waypoints_list]
        print(D)
        with open('return_waypoints.json', 'w') as json_file:
            json.dump(D, json_file)
        rtk()
    
        
        


    
    

