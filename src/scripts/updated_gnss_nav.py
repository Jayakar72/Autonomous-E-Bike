import serial
import time
import numpy as np
import math
from smbus import SMBus
from geopy import distance
import RPi.GPIO as GPIO

# Initialize the I2C bus and PWM
bus = SMBus(1)
GPIO.setmode(GPIO.BOARD)
SERVO_PIN = 11
global pwm
GPIO.setmode(GPIO.BOARD)
GPIO.setup(11, GPIO.OUT)
pwm = GPIO.PWM(11, 50)
pwm.start(0)

# Set steering and speed controls
def set_speed(speed):
    """Control the speed of the vehicle via I2C."""
    global bus
    bus.write_byte_data(0x48, 0x40, speed)

def set_angle(required_angle):
    """Control the steering angle."""
    duty = required_angle / 18 + 2
    GPIO.output(SERVO_PIN, True)
    pwm.ChangeDutyCycle(duty)
    time.sleep(0.1)
    GPIO.output(SERVO_PIN, False)
    pwm.ChangeDutyCycle(duty)

# GPS Reader and NMEA Parsing
def parse_nmea_sentence(nmea_sentence):
    """Parse NMEA sentence and extract GPS data (latitude, longitude)."""
    data = nmea_sentence.split(',')
    if data[0] == "$GNGGA" and data[2] and data[4]:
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

        return latitude, longitude
    return None, None

def set_gps_rate_10hz(ser):
    """Send command to GPS module to set update rate to 10 Hz."""
    ubx_command = bytes([0xB5, 0x62, 0x06, 0x08, 0x06, 0x00,
                         0x64, 0x00, 0x01, 0x00, 0x01, 0x00,
                         0x7A, 0x12])
    ser.write(ubx_command)
    time.sleep(1)

def gps_reader(port="/dev/ttyACM0", baudrate=38400):
    """Read GPS data and return latitude, longitude."""
    try:
        ser = serial.Serial(port, baudrate, timeout=1)
        set_gps_rate_10hz(ser)
        line = ser.readline().decode('ascii', errors='replace').strip()
        if line.startswith("$GNGGA"):
            lat, lon = parse_nmea_sentence(line)
            return lat, lon
    except serial.SerialException as e:
        print(f"Serial Exception: {e}")
    return None, None

# Pure Pursuit Algorithm
def pure_pursuit_control(current_pos, target_waypoint, lookahead_distance=3.0, wheel_base=1.1):
    """Compute the steering angle using the Pure Pursuit algorithm."""
    dx = target_waypoint[1] - current_pos[1]
    dy = target_waypoint[0] - current_pos[0]
    distance_to_wp = math.sqrt(dx**2 + dy**2)
    if distance_to_wp < lookahead_distance:
        lookahead_distance = distance_to_wp
    
    alpha = math.atan2(dy, dx)
    steering_angle = math.atan2(2 * wheel_base * math.sin(alpha), lookahead_distance)
    return math.degrees(steering_angle)

# Load waypoints from file
def get_coordinates(file_path):
    """Parse and retrieve waypoints from the file."""
    coordinates_list = []
    try:
        with open(file_path, "r") as file:
            for line in file:
                line = line.strip().strip("[],")
                lat, lon = map(float, line.split(','))
                coordinates_list.append([lat, lon])
    except Exception as e:
        print(f"Error reading waypoints: {e}")
    return coordinates_list

# Navigation Logic
def navigation(current_lat, current_lon, waypoints):
    """Main navigation function using Pure Pursuit."""
    global wp
    if wp >= len(waypoints):
        print("Reached the final waypoint.")
        set_speed(0)
        return
    
    target_wp = waypoints[wp]
    distance_to_wp = distance.distance((current_lat, current_lon), target_wp).m
    if distance_to_wp < 3:  # Move to next waypoint if close enough
        wp += 1
        if wp >= len(waypoints):
            print("Reached final waypoint. Stopping.")
            set_speed(0)
            return

    # Calculate steering angle using Pure Pursuit
    steering_angle = pure_pursuit_control((current_lat, current_lon), target_wp)
    set_angle(steering_angle)
    set_speed(70)  # Adjust speed as necessary
    print(f"Steering angle: {steering_angle:.2f}, Moving to waypoint {wp}")

# Main Loop
def main_loop(waypoints):
    global wp
    wp = 0
    try:
        while wp < len(waypoints):
            lat, lon = gps_reader()
            if lat is not None and lon is not None:
                print(f"Current GPS: {lat:.6f}, {lon:.6f}")
                navigation(lat, lon, waypoints)
            time.sleep(0.1)
    except KeyboardInterrupt:
        set_speed(0)
        print("Terminating navigation.")
    finally:
        set_speed(0)
        GPIO.cleanup()

# Main Function
if __name__ == "__main__":
    # Load waypoints from the waypoints.txt file
    waypoints = get_coordinates("waypoints.txt")
    main_loop(waypoints)