import serial
import time

def parse_nmea_sentence(nmea_sentence):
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
    # UBX command to set update rate to 10 Hz (100 ms)
    ubx_command = bytes([0xB5, 0x62, 0x06, 0x08, 0x06, 0x00,
                         0x64, 0x00, 0x01, 0x00, 0x01, 0x00,
                         0x7A, 0x12])  # Command to set rate to 10 Hz

    print("Sending command to set GPS update rate to 10 Hz...")
    ser.write(ubx_command)
    time.sleep(1.0)  # Give time for the GPS module to process the command

def gps_reader(port="/dev/ttyACM0", baudrate=9600, filename="waypoints.txt"):
    try:
        ser = serial.Serial(port, baudrate, timeout=1)
        print(f"Connected to GPS module on {port} at {baudrate} bps.")

        # Set GPS update rate to 10 Hz
        set_gps_rate_10hz(ser)

        with open(filename, 'w') as file:
            print("Collecting waypoints. Press Ctrl+C to stop.")

            waypoints = []  # Store all waypoints in a list before writing to file
            while True:
            
                line = ser.readline().decode('ascii', errors='replace').strip()
                if line.startswith("$GNGGA"):
                    lat, lon = parse_nmea_sentence(line)
                    
                    if lat is not None and lon is not None:
                        waypoints.append([lat, lon])
                        print(f"Collected waypoint: [{lat:.7f}, {lon:.7f}]")
                        
                    else:
                        print("Parsed NMEA sentence had incomplete or invalid data.")
                time.sleep(0.1)
                # Time step of 0.1 seconds between waypoints
                
    except serial.SerialException as e:
        print(f"Serial Exception: {e}")
    except KeyboardInterrupt:
        # On keyboard interrupt, save waypoints to file
        with open(filename, 'w') as file:
            for i, waypoint in enumerate(waypoints):
                lat, lon = waypoint
                if i == len(waypoints) - 1:  # Last waypoint, no trailing comma
                    file.write(f"[{lat:.7f} , {lon:.7f}]")
                else:
                    file.write(f"[{lat:.7f} , {lon:.7f}],\n")
        ser.close()
        print("Terminating GPS data reader.")
        print(f"Waypoints saved to file: {filename}")
    finally:
        ser.close()
        print("Serial connection closed.")

if __name__ == "__main__":
    gps_reader()
