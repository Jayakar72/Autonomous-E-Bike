import serial
import time
import numpy as np
from smbus import SMBus

# Initialize the I2C bus
bus = SMBus(1)  # Use the appropriate bus number

# GPS Reader and NMEA Parsing
def parse_nmea_sentence(nmea_sentence):
    """Parse NMEA sentence and extract GPS data (latitude, longitude)."""
    data = nmea_sentence.split(',')

    if data[0] == "$GNGGA":
        try:
            # Check if essential fields are non-empty
            if data[2] and data[4]:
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
            else:
                print("Incomplete data in NMEA sentence.")
                return None, None
        except (ValueError, IndexError) as e:
            print(f"Failed to parse NMEA sentence: {e}")
            return None, None
    else:
        return None, None

def set_gps_rate_10hz(ser):
    """Send command to GPS module to set update rate to 10 Hz."""
    ubx_command = bytes([0xB5, 0x62, 0x06, 0x08, 0x06, 0x00,
                         0x64, 0x00, 0x01, 0x00, 0x01, 0x00,
                         0x7A, 0x12])  # Command to set rate to 10 Hz

    print("Sending command to set GPS update rate to 10 Hz...")
    ser.write(ubx_command)
    time.sleep(1)  # Give time for the GPS module to process the command

def gps_reader(port="/dev/ttyACM0", baudrate=38400):
    """Read GPS data and invoke navigation logic with the parsed latitude and longitude."""
    try:
        ser = serial.Serial(port, baudrate, timeout=1)
        print(f"Connected to GPS module on {port} at {baudrate} bps.")

        # Set GPS update rate to 10 Hz
        set_gps_rate_10hz(ser)

        while True:
            line = ser.readline().decode('ascii', errors='replace').strip()
            if line.startswith("$GNGGA"):
                lat, lon = parse_nmea_sentence(line)
                if lat is not None and lon is not None:
                    print(f"GPS data: Lat: {lat:.6f}, Lon: {lon:.6f}")
                    gps_reader_callback(lat, lon)  # Pass data to navigation logic
                else:
                    print("Parsed NMEA sentence had incomplete or invalid data.")
    except serial.SerialException as e:
        print(f"Serial Exception: {e}")
    except KeyboardInterrupt:
        ser.close()
        print("Terminating GPS data reader.")
    finally:
        ser.close()
        print("Serial connection closed.")

# Navigation Logic
def set_speed(speed):
    """Control the speed of the vehicle via I2C."""
    global bus
    # Validate speed range (example: 0-255 for 8-bit resolution)
    if not (70 <= speed <= 190):
        print("Speed must be between 70 and 190.")
        return
    
    try:
        # Control byte for DAC (0x40) and write speed value
        bus.write_byte_data(0x48, 0x40, speed)
    except IOError as e:
        print(f"I2C communication error: {e}")

def get_coordinates(file_path):
    """Parse and retrieve waypoints from a file."""
    coordinates_list = []
    try:
        with open(file_path, "r") as file:
            for line in file:
                try:
                    coordinates = [float(coord) for coord in line.strip().strip("[],").split(",")]
                    coordinates_list.append(coordinates)
                except ValueError:
                    print(f"Error: Unable to convert coordinates in line '{line}' to float.")
    except FileNotFoundError:
        print(f"Error: The file '{file_path}' could not be found.")
    return coordinates_list

def gps_reader_callback(latitude, longitude):
    """Callback function to handle GPS data and trigger navigation logic."""
    navigation_output(latitude, longitude)

def navigation_output(latitude, longitude):
    """Main navigation output function."""
    global wp, waypoints, wp_len

    currentLocation = [latitude, longitude]
    distance_to_final_waypoint = np.linalg.norm(np.array(currentLocation) - waypoints[-1])

    if distance_to_final_waypoint > 1 and wp < wp_len:
        # Move towards the next waypoint
        print(f"Moving to waypoint {wp}: {waypoints[wp]}")
        set_speed(100)  # Set desired speed
        wp += 1  # Increment to next waypoint
    else:
        print("Reached final waypoint. Stopping.")
        set_speed(0)  # Stop the vehicle

def mainLoop():
    """Main loop for navigation."""
    global wp, waypoints, wp_len

    try:
        gps_reader()  # Replace Novatel subscription with GPS reader
    except KeyboardInterrupt:
        print("Manual interruption detected.")
        set_speed(0)  # Set speed to 0 on interrupt

# Main Function
if __name__ == "__main__":
    # Load waypoints from a file or define them directly
    waypoints = get_coordinates("/home/pi02/Desktop/ebike_new/waypoints.txt")  # Specify your waypoints file path here
    wp_len = len(waypoints)
    wp = 0

    mainLoop()