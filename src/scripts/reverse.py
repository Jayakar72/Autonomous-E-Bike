import json
from subprocess import call
import numpy as np




# Read the original JSON file
with open('return_waypoints.json', 'r') as json_file:
    waypoints = json.load(json_file)

# Reverse the waypoints list
reversed_waypoints = waypoints[::-1]

# Write the reversed list to a new JSON file
with open('reverse_waypoints.json', 'w') as json_file:
    json.dump(reversed_waypoints, json_file)

# Call any additional function if needed (e.g., rtk_reverse)


call(["python", "rtk_reverse.py"])
