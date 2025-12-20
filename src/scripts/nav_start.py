import pyrebase
import numpy as np
from geopy import distance
import json
from subprocess import call

# Firebase configuration (keep this private in production)
config = {
    "apiKey": "AIzaSyALvxFN28QTwscJtvbzXoOk-gGeYnefw7I",
    "authDomain": "reverse-ebike-1.firebaseapp.com",
    "databaseURL": "https://reverse-ebike-1-default-rtdb.firebaseio.com",
    "projectId": "reverse-ebike-1",
    "storageBucket": "reverse-ebike-1.appspot.com",
    "messagingSenderId": "248227402070",
    "appId": "1:248227402070:web:122e541f01bbb2ad84c6f7",
    "measurementId": "G-RHVFKVY9ZX"
}

firebase = pyrebase.initialize_app(config)
db = firebase.database()

# Function to fetch a value from the database and convert to float
def get_float_value_from_database(path):
    value = db.child(path).get().val()
    try:
        return float(value)
    except (ValueError, TypeError):
        return value

def astr():
    call(["python", "nav_pathfollow.py"])
    return "astr triggered successfully"

# Function to read waypoints from a file
def read_waypoints_from_file(file_path):
    waypoints = []
    with open(file_path, 'r') as file:
        for line in file:
            lat, lon = map(float, line.strip().split())
            waypoints.append([lat, lon])
    return waypoints

# Example usage
if __name__ == "__main__":
    value1 = get_float_value_from_database('location/latitude')
    value2 = get_float_value_from_database('location/longitude')
    print("Fetched firebase value:", value1, value2)

    lat = np.float64(value1)
    lon = np.float64(value2)
    cord1 = [lat, lon]
    print("Current coordinates:", cord1)

    # Read waypoints from the file
    x = read_waypoints_from_file('waypoints.txt')

    p = []
    for r in range(len(x)):
        pst = distance.distance(cord1, x[r]).m
        p.append(pst)

    p.sort()

    for t in range(len(x)):
        gt = distance.distance(cord1, x[t]).m
        if (gt == p[0]):
            print("The nearest waypoint is ", x[t])
            with open('fetched_waypoints_to_astar.json', 'w') as json_file:
                json.dump(x[t], json_file)
            astr()
            break