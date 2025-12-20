# AutoBike
<i> a fully autonomous E-bike navigation integrated with navigation-aided sensors and control logic </i>
<p float="center">
  <img src="assets/demo.gif" width="98%" />
</p>

<h4>This project was made as research for implementing quad-based autonomous bikes in the campus at IIT Hyderabad (TiHAN). This research is part of a smart autonomous campus.</h4>

## Introduction
This project implements a GNSS-based autonomous navigation stack for an E-Bike using:
- **RTK-enhanced GNSS** (NTRIP corrections) for centimeter-level localization
- **A\*** for waypoint graph path planning
- **Pure Pursuit–style steering** for waypoint following
- A practical workflow to **manually collect waypoints**, adjust spacing, and run fully autonomous waypoint navigation.

> ⚠️ Safety: This repo controls a real vehicle (steering + throttle). Test only in controlled environments, at low speed, with an emergency stop.

---

## Key capabilities
- Manual waypoint collection & validation
- A* shortest path generation across a waypoint graph
- Vehicle control:
  - Steering via PWM (servo)
  - Speed via I2C DAC / motor controller
- RTK correction workflow (RTKLIB + NTRIP) to reach ~10 cm accuracy (lab setup)

---

## System overview

### Pipeline (main autonomous run)
1. **`src/f2_fetch.py`**  
   Fetches target location from Firebase, finds the nearest mapped waypoint, saves it as the goal.
2. **`src/f3_astr.py`**  
   Runs A* over the waypoint graph, writes the computed route to `data/return_waypoints.json`.
3. **`src/rtkcode.py`**  
   Reads GNSS + heading, then follows the generated path and actuates steering + speed.

### Waypoints workflow
- **`src/gnss_nav.py`**: reads GNSS at high update rate (10 Hz) and supports collecting waypoints manually
- **`src/new_distance.py`**: computes distances between consecutive waypoints to tune spacing / smoothness

---

## Repository structure
```text
src/       -> main scripts (fetch, plan, follow, waypoint tools)
docs/      -> setup + architecture + RTK guide
data/      -> waypoints and intermediate JSON files
scripts/   -> convenience run scripts
```

## Hardware stack
<div align="center">
<image src="assets/ebike.png" width="400">
</div>

- Need an E-Bike ;) or any buggy 
- Raspberry Pi (vehicle controller) / Jetson Orin (optional)
- Pixhawk (heading via DroneKit) & Cube compass
- GNSS receiver (TOP608BT rtk) / GNSS hexagon
- RTK corrections pipeline (RTKLIB / NTRIP)
- Servo for steering, hub motor(inbuilt) for drive

## GNSS & RTK corrections (how i reached ~10 cm positioning)
<div align="center">
<image src="assets/rtk.png" width="400">
</div>
I used a high precision GNSS called TOP608T for localizing the bike and used a base station which is set up in the campus and passed the corrections via a server using ntrip configuration, as shown in the above processflow.

You can look at how to set up a base station and RTK caster & client using Bluetooth/ wifi/ serial I/O & TOP609BT GNSS receiver - [here](https://gpswebshop.com/products/top608bt-high-precision-usb-bluetooth-gnss-receiver-centimeter-level-accuracy-multi-band-rtk?srsltid=AfmBOooN-4NEvdc06ASYRIHDbp0puUwijFn9zSwfjZY06WSDWUgqX99_)

This is the topology of setting up the RTK caster and client using NTRIP.
<div align="center">
<image src="assets/top.png" width="400">
</div>
  
<i> By this setup i got 3D/GNSS/RTK Fixed position and under 10cm accuracy while the bike's position is dynamic. Below is the result of GNSS accuracy using an open-source GPS client called PyGPSClient.</i>
<div align="center">
<image src="assets/rtkfixed.png" width="300">
</div>
  
GNSS Accuracy with and without RTK Corrections
| Mode | Positional Error (m) |
| --- | --- |
| without RTK | 1.5 |
| with RTK | 0.1 ~ 10cm |

we use ntrip client to connect to the nearest rtk base station(525km) from the gnss - RTK fix

### Setting up the environment

Requirements:
- 2 systems - 1 compatable with windows and another with VNC in it
- RTK telemetry radio - [here](https://www.satel.com/support-and-services/discontinued-products/satel-compact-proof/)
- GNSS receiver - TOP608BT as we saw in the above section

Step wise Integration and Implementation :
1. Installation of RTK lib in Windows system from the following link - [https://www.rtklib.com/](https://www.rtklib.com/)
2. follow the connections and setting up the casters and clients connections as per the processflow given above.
3. Setting up the rtk radio - Long press the power button on rtk radio till u get a sattellite address - connecting the usb to the windows system ( This connection is default to base station).
4. Open the application RTK Lib and open the strsvr application, which will look like this - make sure to configure the serial input (0) and output (1) as shown in the images.
<div align="center">
<image src="assets/rtkstart.png" width="400">
</div>
  
Configure the serial port first - Keep the baudrate 384000bps and byte size 8 and press ok to save the configuration

<div align="center">
<image src="assets/rtkfinal.png" width="400">
</div>

Configure the Output port now, make sure to select the NTRIP server - becase we are passing the corrections through a server. Keep the Ntrip caster address. first you need to register and then create the server address through rtk2go website - [rtk2go](http://rtk2go.com/).

**Click on ok and then make sure that the system is connected to a mobile network hotspot - Usually the corrections from RTK base are sent via mobile networks like 1G/2G/3G/4G and 5G .**

5. After configuration, make sure to press start to stream the data or corrections from the base station, and the following 2 inputs and outputs should turn green.

<div align="center">
<image src="assets/rtk6.png" width="400">
</div> 
Setting up the RTK radio and receiving the corrections to  a server ip is done (caster side)

Now to receive the corrections to the GNSS which is mounted on the ebike, please refer to the following link - [NTRIP Mobile app](https://gpswebshop.com/blogs/tech-support-by-platform-android/bluetooth-rtk-gnss-receiver-ntrip-setup-android?srsltid=AfmBOooE9L5b33Dvaf0Wy1y86ZYxPQspm8wlEr-8if6LrVue2IxIRdp3).

Our TOP608BT GNSS receiver is equipped with bluetooth, you can receive or communicate data with the GNSS via a phone too!!.

## E-Bike Navigation
### A Algorithm (path planner) *
A* is a graph-based pathfinding algorithm used for computing the optimal route from the start to the destination. It combines Dijkstra's algorithm (which ensures the shortest path) with heuristics for faster computations.

How it Works:
-	A* evaluates paths by considering two values for each node:
-	g(n): The actual cost from the start to the current node.
-	h(n): The heuristic estimate of the cost from the current node to the goal.
-	The total cost, f(n) = g(n) + h(n), determines the priority of exploration.

You can understand more about how I implemented A* in the following file `src\f3_astr.py`.

### Pure Pursuit control (Path follower)
so for the PPC, it's a geometric algorithm that calculated a steering angleo to follow a path by considering a "lookahead point" on the trajectory.

For us, the steering angle is a servo motor where 0° tends to left and 180° tends to right and 90° is where the steering is straight. This is a simple steering parameters.

You can understand more about how I implemented PPC in the following file `src\rtkcode.py`.

### Key functions implemented

| function | purpose | formulation |
| --- | --- | --- |
| `get_heading_distance()` | Calculates the heading and distance between the current position (GNSS data) and the next waypoint.| - Heading: Uses the inverse tangent of the relative coordinates. - Distance: Calculated using the Haversine formula for geodesic distances. |
| `heading_nav()` | Computes the required steering angle based on the vehicle’s current heading and the target waypoint. | Steering adjustments to align the bike with the desired trajectory |
| `goto()` |Manages movement between waypoints by adjusting steering and speed based on Pure Pursuit principles.| Combines A* for path planning and Pure Pursuit for real-time path-following |

## Ready to use simulation of ppc

This is a simulation code before testing on the ebike/ vehicle to test the logic of the pure pursuit controller. Follow the steps to see a visual ppc simulation of your desired path.

### Requirements 
Install the requirements using `pip`:
```
pip install -r requirements.txt
```

### Waypoints
You can modify the waypoints or collect new waypoints using this command 
```
python data\gnss_waypoints.py 
```
This collects your waypoints as [latitudes, Longitudes] in a .txt file.

### Simulation
Now you can run a simple PPC simulation using the command (Make sure to place the collected waypoints in the file): 
```
python ebikeppc.py
```
Sample simulation to understand the PPC control. You can experiment with this, develop your own steering logic to ur desired vehicle.
<div align = "center">
<p float="center">
  <img src="assets/PPC1.gif" width="90%" />
</p>
</div>

