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
#from geopy.distance import geodesic
import time

from smbus import SMBus
#from waypoints_5 import waypoints_new as waypoints
# from firebase_fetch import shortest_path as waypoints
import picamera
from pymavlink import mavutil
import json
from subprocess import call


with open('reverse_waypoints.json', 'r') as json_file:
    waypoints = json.load(json_file)



print("rtkcode:", waypoints)


bus = SMBus(1)
steer_pwm_pin = 11 #this is rpi pwm pin 

# function to give speed input to the hub motor
#print(waypoints)

def set_speed(speed):
    global bus
    bus.write_byte_data(0x48,0x40,speed)

# function to generate PWM signal at 11th pin of Raspberry pi for servo motor
global pwm 
GPIO.setmode(GPIO.BOARD)
GPIO.setup(11,GPIO.OUT)
pwm=GPIO.PWM(11,50)
pwm.start(0)
    
# servo motor function 

def setAngle(Required_angle):
    duty = Required_angle / 18 + 2
    GPIO.output(11, True)
    pwm.ChangeDutyCycle(duty)
    time.sleep(0.1)
    GPIO.output(11, False)
    pwm.ChangeDutyCycle(duty)


# function to bring the bicycle to stop mode when it reaches the destination or intialization

def reset():
    set_speed(0)
    setAngle(80)
reset()
# Connecting gps

def connect_gps():
    global vehicle
    
    connection_string = "/dev/ttyACM0" 
    vehicle = connect(connection_string, wait_ready=True)
    #print(vehicle.heading)
    return True
    #except:
     #   sys.stdout.write("Issue With GPS")
      #  return False

# Calculating the bearing difference

def get_difference(current_heading,destination_heading,offset=0):
    if offset!=0:
        current_heading -= offset
        if current_heading < 0:
            current_heading += 360
        elif current_heading >= 360:
            current_heading -= 360
    diff = current_heading  - destination_heading
    if diff > 180:
        diff -= 360
    elif diff < -180:
        diff += 360
    return diff

# function to get current location

def get_current_location():
    return round(vehicle.location.global_frame.lat,6),round(vehicle.location.global_frame.lon,6)

# function to calulate bearing angle and distance between two waypoints

def get_heading_distance(lat2,lon2):
    lat1,lon1 = get_current_location()
    print(round(vehicle.location.global_frame.lat,6),round(vehicle.location.global_frame.lon,6))
    dLon = round(lon2 - lon1,6)
    dlat=round(lat2-lat1,6)
    y = math.sin(dLon) * math.cos(lat2)
    x = math.cos(lat1)*math.sin(lat2) - math.sin(lat1)*math.cos(lat2)*math.cos(dLon)
    brng = np.rad2deg(math.atan2(y, x))
    if brng < 0:
        brng+= 360
    t=math.sqrt(dlat*dlat+dLon*dLon)*1.111395e5
    return brng , t

# function to get the next waypoint which is two meters away from the current waypoint



# function that calculates the angle required to turn the steering with servo motor



def heading_nav(destination_heading,distance,base_speed = 100,offset=0):
    #global left,right
    global vehicle
    current_heading = vehicle.heading
    diff = get_difference(current_heading,destination_heading,offset)
    delta=np.rad2deg(math.atan2(2*1.1*math.sin(np.deg2rad(diff)),distance))
    Required_angle=80+delta
    if Required_angle>110:
        Required_angle=110
    if Required_angle<50:
        Required_angle=50
    return Required_angle,abs(delta)

# function that navigates the bicycle through waypoints
                       
def start(speed):
#def start(speed=0):
    set_speed(speed)
    #print(speed)
    for way in range (len(waypoints)):
        head , distance = get_heading_distance(waypoints[way][0],waypoints[way][1])
        current_heading =vehicle.heading
        if abs(get_difference(current_heading,head))<100:
            if(goto(waypoints[way],speed)):
                continue
        else:
            continue
    return
'''
def slow_turn(delta):
    for i in range(delta):
        set_Angle(90+i)
        time.sleep(1)
    
        '''



def goto(waypoint,speed):
    #set_speed(speed)
    distance_to_waypoint = 99999
    while distance_to_waypoint > 3:
        dest_heading,distance = get_heading_distance(waypoint[0],waypoint[1])
        angle,delta=heading_nav(dest_heading,distance)#get the required steering angle
        '''
        if delta>10:
           
        
'''
        setAngle(angle)
        time.sleep(0.1)
        distance_to_waypoint =distance
    return True
    
# Main program starts here
global vehicle
connecting = True
while connecting:
    print("Connecting")
    #print(vehicle.heading)
    if connect_gps():
        connecting = False
        break
    time.sleep(1)
    print("Connecting....")
'''
while True:
    print(get_current_location())
    time.sleep(0.2)
'''
#pins_setup()
start(75)
print("destination reached")
reset()

GPIO.cleanup()
