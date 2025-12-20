from __future__ import print_function

import argparse
import io
import logging
import socketserver
import sys    
from http import server
from threading import Condition

import numpy as np
import RPi.GPIO as GPIO
import math
from dronekit import connect
import time
from smbus import SMBus
import picamera
from pymavlink import mavutil
import serial
import json
from threading import Thread
from subprocess import call

# Function to read waypoints from a file
def read_waypoints_from_file(file_path):
    waypoints = []
    with open(file_path, 'r') as file:
        for line in file:
            lat, lon = map(float, line.strip().split())
            waypoints.append([lat, lon])
    return waypoints

# Read waypoints from the waypoints.txt file
waypoints = read_waypoints_from_file('waypoints.txt')

print("Waypoints:", waypoints)

# Global variables to store current GNSS data and heading
current_latitude = None
current_longitude = None
current_altitude = None
vehicle = None

bus = SMBus(1)
steer_pwm_pin = 11  # this is rpi pwm pin

# Function to give speed input to the hub motor
def set_speed(speed):
    global bus
    bus.write_byte_data(0x48, 0x40, speed)

# Function to generate PWM signal at 11th pin of Raspberry pi for servo motor
global pwm
GPIO.setmode(GPIO.BOARD)
GPIO.setup(11, GPIO.OUT)
pwm = GPIO.PWM(11, 50)
pwm.start(0)

# Servo motor function
def setAngle(Required_angle):
    duty = Required_angle / 18 + 2
    GPIO.output(11, True)
    pwm.ChangeDutyCycle(duty)
    time.sleep(0.1)
    GPIO.output(11, False)
    pwm.ChangeDutyCycle(duty)

# Function to bring the vehicle to stop mode when it reaches the destination or initialization
def reset():
    set_speed(0)
    setAngle(80)

reset()

# Parse NMEA sentence function (from your gps_reader code)
def parse_nmea_sentence(nmea_sentence):
    data = nmea_sentence.split(',')

    if data[0] == "$GNGGA":
        try:
            # Check if essential fields are non-empty
            if data[2] and data[4] and data[9]:
                lat_deg = float(data[2][:2])
                lat_min = float(data[2][2:])
                latitude = lat_deg + (lat_min / 60.0)
                if data[3] == 'S':
                    latitude = -latitude

                lon_deg = float(data[4][:3])
                lon_min = float(data[4][3:])
                longitude = lon_deg + (lon_min / 60.0)
                if data[5] == 'W':
                    longitude = -longitude

                altitude = float(data[9])

                return latitude, longitude, altitude
            else:
                return None, None, None
        except (ValueError, IndexError) as e:
            print(f"Failed to parse NMEA sentence: {e}")
            return None, None, None
    else:
        return None, None, None

# Function to read GNSS data from Top608bt (runs as a thread)
def gps_reader(port="/dev/ttyACM0", baudrate=38400):
    global current_latitude, current_longitude, current_altitude
    try:
        ser = serial.Serial(port, baudrate, timeout=1)
        print(f"Connected to GPS module on {port} at {baudrate} bps.")

        while True:
            line = ser.readline().decode('ascii', errors='replace').strip()
            if line.startswith("$GNGGA"):
                lat, lon, alt = parse_nmea_sentence(line)
                if lat is not None and lon is not None and alt is not None:
                    current_latitude = lat
                    current_longitude = lon
                    current_altitude = alt
    except serial.SerialException as e:
        print(f"Serial Exception: {e}")

# Start the GPS reader in a background thread
gps_thread = Thread(target=gps_reader)
gps_thread.daemon = True
gps_thread.start()

# Connect to Pixhawk to get heading and location
def connect_pixhawk():
    global vehicle
    try:
        connection_string = "/dev/ttyACM1"  # Pixhawk serial port
        vehicle = connect(connection_string, wait_ready=True)
        print("Connected to Pixhawk for heading data.")
    except Exception as e:
        print(f"Failed to connect to Pixhawk: {e}")

# Function to get the current heading from Pixhawk
def get_heading():
    if vehicle:
        return vehicle.heading
    else:
        return 0  # Default to 0 if no heading is available

# Function to calculate bearing difference
def get_difference(current_heading, destination_heading, offset=0):
    if offset != 0:
        current_heading -= offset
        if current_heading < 0:
            current_heading += 360
        elif current_heading >= 360:
            current_heading -= 360
    diff = current_heading - destination_heading
    if diff > 180:
        diff -= 360
    elif diff < -180:
        diff += 360
    return diff

# Function to get the current location from the GNSS data
def get_current_location():
    return round(current_latitude, 6), round(current_longitude, 6)

# Function to calculate bearing angle and distance between two waypoints
def get_heading_distance(lat2, lon2):
    lat1, lon1 = get_current_location()
    print(f"Current Location: Lat: {lat1}, Lon: {lon1}")
    dLon = round(lon2 - lon1, 6)
    dlat = round(lat2 - lat1, 6)
    y = math.sin(dLon) * math.cos(lat2)
    x = math.cos(lat1) * math.sin(lat2) - math.sin(lat1) * math.cos(lat2) * math.cos(dLon)
    brng = np.rad2deg(math.atan2(y, x))
    if brng < 0:
        brng += 360
    t = math.sqrt(dlat * dlat + dLon * dLon) * 1.111395e5
    return brng, t

# Function to calculate the angle required to turn the steering with servo motor
def heading_nav(destination_heading, distance, base_speed=100, offset=0):
    current_heading = get_heading()
    diff = get_difference(current_heading, destination_heading, offset)
    delta = np.rad2deg(math.atan2(2 * 1.1 * math.sin(np.deg2rad(diff)), distance))
    Required_angle = 80 + delta
    if Required_angle > 110:
        Required_angle = 110
    if Required_angle < 50:
        Required_angle = 50
    return Required_angle, abs(delta)

# Function to navigate through waypoints
def start(speed):
    set_speed(speed)
    for way in range(len(waypoints)):
        head, distance = get_heading_distance(waypoints[way][0], waypoints[way][1])
        current_heading = get_heading()
        if abs(get_difference(current_heading, head)) < 100:  # Condition for direction adjustment
            if goto(waypoints[way], speed):
                continue
        else:
            continue
    return

def goto(waypoint, speed):
    distance_to_waypoint = 99999
    set_speed(speed)  # Ensure speed is set during movement
    while distance_to_waypoint > 3:
        dest_heading, distance = get_heading_distance(waypoint[0], waypoint[1])
        angle, delta = heading_nav(dest_heading, distance)
        setAngle(angle)
        distance_to_waypoint = distance
        time.sleep(0.1)
    return True

# Main program starts here
connect_pixhawk()  # Connect to Pixhawk to retrieve heading
start(75)
print("Destination reached")
reset()

GPIO.cleanup()