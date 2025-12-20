from pyproj import Proj, transform
import numpy as np
import math
import matplotlib.pyplot as plt

# Parameters
k = 0.1  # Look-ahead gain
Lfc = 2.0  # [m] Look-ahead distance
Kp = 1.0  # Speed proportional gain
dt = 0.1  # [s] Time step
WB = 0.2  # [m] Wheelbase of the vehicle

show_animation = True

# Waypoints (latitude, longitude)
waypoints =[
[17.601897, 78.126849],
[17.601911, 78.126849],
[17.601925, 78.126850],
[17.601937, 78.126853],
[17.601949, 78.126859],
[17.601959, 78.126864],
[17.601972, 78.126872],
[17.601981, 78.126878],
[17.601992, 78.126883],
[17.602004, 78.126891],
[17.602014, 78.126897],
[17.602027, 78.126903],
[17.602038, 78.126912],
[17.602051, 78.126923],
[17.602063, 78.126931],
[17.602076, 78.126940],
[17.602087, 78.126947],
[17.602100, 78.126956],
[17.602110, 78.126961],
[17.602122, 78.126967],
[17.602135, 78.126970],
[17.602151, 78.126974],
[17.602165, 78.126973],
[17.602179, 78.126970],
[17.602180, 78.126972],
[17.602192, 78.126966],
[17.602202, 78.126959],
[17.602215, 78.126948],
[17.602222, 78.126936],
[17.602228, 78.126923],
[17.602233, 78.126909],
[17.602237, 78.126896],
[17.602238, 78.126881],
[17.602239, 78.126868],
[17.602238, 78.126854],
[17.602235, 78.126839],
[17.602232, 78.126825],
[17.602228, 78.126809],
[17.602225, 78.126792],
[17.602225, 78.126777],
[17.602227, 78.126760],
[17.602232, 78.126748],
[17.602240, 78.126736],
[17.602250, 78.126725],
[17.602259, 78.126716],
[17.602271, 78.126708],
[17.602283, 78.126699],
[17.602295, 78.126692],
[17.602309, 78.126686],
[17.602322, 78.126680],
[17.602334, 78.126675],
[17.602347, 78.126672],
[17.602362, 78.126665],
[17.602369, 78.126650],
[17.602367, 78.126633],
[17.602370, 78.126626],
[17.602369, 78.126615],
[17.602364, 78.126601],
[17.602356, 78.126592],
[17.602345, 78.126587],
[17.602330, 78.126588],
[17.602316, 78.126588],
[17.602302, 78.126588],
[17.602288, 78.126589],
[17.602276, 78.126588],
[17.602262, 78.126588],
[17.602248, 78.126589],
[17.602236, 78.126590],
[17.602222, 78.126590],
[17.602208, 78.126590],
[17.602195, 78.126590],
[17.602180, 78.126590],
[17.602166, 78.126590],
[17.602152, 78.126590],
[17.602137, 78.126590],
[17.602123, 78.126591],
[17.602107, 78.126591],
[17.602092, 78.126591],
[17.602078, 78.126591],
[17.602063, 78.126591],
[17.602048, 78.126592],
[17.602032, 78.126592],
[17.602015, 78.126593],
[17.602000, 78.126597],
[17.601988, 78.126604],
[17.601979, 78.126618],
[17.601975, 78.126632],
[17.601972, 78.126649],
[17.601973, 78.126666],
[17.601972, 78.126682],
[17.601973, 78.126696],
[17.601973, 78.126712],
[17.601973, 78.126728],
[17.601973, 78.126745],
[17.601974, 78.126756],
[17.601974, 78.126773],
[17.601974, 78.126788]
]



# Convert waypoints to local Cartesian coordinates
def convert_to_cartesian(waypoints):
    origin_lat, origin_lon = waypoints[0]
    proj_utm = Proj(proj="utm", zone=44, ellps="WGS84", datum="WGS84")
    proj_latlon = Proj(proj="latlong", ellps="WGS84", datum="WGS84")

    cx, cy = [], []
    for lat, lon in waypoints:
        x, y = transform(proj_latlon, proj_utm, lon, lat)
        cx.append(x)
        cy.append(y)

    cx = np.array(cx) - cx[0]
    cy = np.array(cy) - cy[0]

    return cx, cy

class State:
    def __init__(self, x=0.0, y=0.0, yaw=0.0, v=0.0):
        self.x = x
        self.y = y
        self.yaw = yaw
        self.v = v

    def update(self, a, delta):
        delta = np.clip(delta, -math.radians(30.0), math.radians(30.0))

        self.x += self.v * math.cos(self.yaw) * dt
        self.y += self.v * math.sin(self.yaw) * dt
        self.yaw += self.v / WB * math.tan(delta) * dt
        self.v += a * dt

class States:
    def __init__(self):
        self.x = []
        self.y = []
        self.yaw = []
        self.v = []
        self.t = []

    def append(self, t, state):
        self.x.append(state.x)
        self.y.append(state.y)
        self.yaw.append(state.yaw)
        self.v.append(state.v)
        self.t.append(t)

def proportional_control(target, current):
    return Kp * (target - current)

class TargetCourse:
    def __init__(self, cx, cy):
        self.cx = cx
        self.cy = cy
        self.old_nearest_point_index = None

    def search_target_index(self, state):
        if self.old_nearest_point_index is None:
            d = np.hypot(state.x - self.cx, state.y - self.cy)
            ind = np.argmin(d)
            self.old_nearest_point_index = ind
        else:
            ind = self.old_nearest_point_index
            while ind + 1 < len(self.cx) and self.calc_distance(state, ind) > self.calc_distance(state, ind + 1):
                ind += 1
            self.old_nearest_point_index = ind

        Lf = k * state.v + Lfc
        while Lf > self.calc_distance(state, ind) and (ind + 1) < len(self.cx):
            ind += 1

        return ind, Lf

    def calc_distance(self, state, ind):
        dx = self.cx[ind] - state.x
        dy = self.cy[ind] - state.y
        return math.hypot(dx, dy)

def pure_pursuit_steer_control(state, trajectory, pind):
    ind, Lf = trajectory.search_target_index(state)

    if pind >= ind:
        ind = pind

    if ind < len(trajectory.cx):
        tx = trajectory.cx[ind]
        ty = trajectory.cy[ind]
    else:
        tx = trajectory.cx[-1]
        ty = trajectory.cy[-1]
        ind = len(trajectory.cx) - 1

    alpha = math.atan2(ty - state.y, tx - state.x) - state.yaw

    return math.atan2(2.0 * WB * math.sin(alpha) / Lf, 1.0), ind

def plot_arrow(x, y, yaw, length=1.0, width=0.5, fc="r", ec="k"):
    if not show_animation:
        return
    plt.arrow(x, y, length * math.cos(yaw), length * math.sin(yaw),
              fc=fc, ec=ec, head_width=width, head_length=width)
    
def plot_buggy(x, y, yaw, length=1.0, wheel_radius=5.0):
    """
    Plot a simple buggy or bike representation.
    
    Parameters:
    - x: x-coordinate of the center of the buggy
    - y: y-coordinate of the center of the buggy
    - yaw: orientation angle in radians
    - length: length of the buggy body
    - wheel_radius: radius of the wheels
    """
    
    # Calculate positions for the body and wheels
    front_wheel_x = x + length * np.cos(yaw)
    front_wheel_y = y + length * np.sin(yaw)
    
    rear_wheel_x = x - length * np.cos(yaw)
    rear_wheel_y = y - length * np.sin(yaw)
    
    # Wheel positions
    left_front_wheel = (front_wheel_x - wheel_radius * np.sin(yaw), front_wheel_y + wheel_radius * np.cos(yaw))
    right_front_wheel = (front_wheel_x + wheel_radius * np.sin(yaw), front_wheel_y - wheel_radius * np.cos(yaw))
    
    left_rear_wheel = (rear_wheel_x - wheel_radius * np.sin(yaw), rear_wheel_y + wheel_radius * np.cos(yaw))
    right_rear_wheel = (rear_wheel_x + wheel_radius * np.sin(yaw), rear_wheel_y - wheel_radius * np.cos(yaw))
    
    # Draw the body
    plt.plot([rear_wheel_x, front_wheel_x], [rear_wheel_y, front_wheel_y+1.0], 'b')  # Body line
    
    # Draw the connecting lines
    plt.plot([rear_wheel_x, rear_wheel_x], [rear_wheel_y, rear_wheel_y + 1.0], 'b')  # Vertical line for rear
    plt.plot([front_wheel_x, front_wheel_x], [front_wheel_y, front_wheel_y + 1.0], 'b')  # Vertical line for front
    
    # Draw wheels
    circle1 = plt.Circle(left_front_wheel, wheel_radius, color='r')
    circle2 = plt.Circle(right_front_wheel, wheel_radius, color='r')
    circle3 = plt.Circle(left_rear_wheel, wheel_radius, color='k')
    circle4 = plt.Circle(right_rear_wheel, wheel_radius, color='k')

    plt.gca().add_artist(circle1)
    plt.gca().add_artist(circle2)
    plt.gca().add_artist(circle3)
    plt.gca().add_artist(circle4)


# def main():
#     cx, cy = convert_to_cartesian(waypoints)

#     target_speed = 10.0 / 3.6  # [m/s]
#     T = 100.0  # Simulation time

#     state = State(x=0.0, y=0.0, yaw=0.0, v=0.0)

#     states = States()
#     states.append(0.0, state)
#     target_course = TargetCourse(cx, cy)
#     target_ind, _ = target_course.search_target_index(state)

#     time = 0.0
#     lastIndex = len(cx) - 1

#     while time <= T and target_ind < lastIndex:
#         ai = proportional_control(target_speed, state.v)
#         di, target_ind = pure_pursuit_steer_control(state, target_course, target_ind)

#         state.update(ai, di)
#         time += dt
#         states.append(time, state)

#         if show_animation:
#             plt.cla()
#             #plot_arrow(state.x, state.y, state.yaw)
#             #plot_buggy(state.x, state.y, state.yaw, length=0.5, width=0.)
#             plot_buggy(state.x, state.y, state.yaw, length=1.0, wheel_radius=0.3)
#             plt.plot(cx, cy, "-r", label="course")
#             plt.plot(states.x, states.y, "-k", label="trajectory")
#             plt.plot(cx[target_ind], cy[target_ind], "xg", label="target")
#             plt.axis("equal")
#             plt.grid(True)
#             plt.title(f"Speed [km/h]: {state.v * 3.6:.2f}")
#             plt.pause(0.001)

#     if show_animation:
#         plt.cla()
#         plt.plot(cx, cy, ".r", label="course")
#         plt.plot(states.x, states.y, "-k", label="trajectory")
#         plt.legend()
#         plt.xlabel("x [m]")
#         plt.ylabel("y [m]")
#         plt.axis("equal")
#         plt.grid(True)

#         plt.figure()
#         plt.plot(states.t, [v * 3.6 for v in states.v], "-r")
#         plt.xlabel("Time [s]")
#         plt.ylabel("Speed [km/h]")
#         plt.grid(True)
#         plt.show()

def main():
    cx, cy = convert_to_cartesian(waypoints)

    target_speed = 10.0 / 3.6  # [m/s]
    T = 100.0  # Simulation time

    state = State(x=0.0, y=0.0, yaw=0.0, v=0.0)

    states = States()
    states.append(0.0, state)
    target_course = TargetCourse(cx, cy)
    target_ind, _ = target_course.search_target_index(state)

    time = 0.0
    lastIndex = len(cx) - 1

    while time <= T and target_ind < lastIndex:
        ai = proportional_control(target_speed, state.v)
        di, target_ind = pure_pursuit_steer_control(state, target_course, target_ind)

        state.update(ai, di)
        time += dt
        states.append(time, state)

        if show_animation:
            plt.cla()
            plot_buggy(state.x, state.y, state.yaw, length=1.0, wheel_radius=0.3)
            plt.plot(cx, cy, "-r", label="course")
            plt.plot(states.x, states.y, "-k", label="trajectory")
            plt.plot(cx[target_ind], cy[target_ind], "xg", label="target")
            plt.axis("equal")
            plt.grid(True)
            plt.title("E-Bike Navigation Pure Pursuit Control")  # Updated title
            plt.xlabel("x [m]")
            plt.ylabel("y [m]")
            plt.pause(0.001)

    if show_animation:
        plt.cla()
        plt.plot(cx, cy, ".r", label="course")
        plt.plot(states.x, states.y, "-k", label="trajectory")
        plt.legend()
        plt.xlabel("x [m]")
        plt.ylabel("y [m]")
        plt.title("E-Bike Navigation Pure Pursuit Control")  # Updated title
        plt.axis("equal")
        plt.grid(True)

        plt.figure()
        plt.plot(states.t, [v * 3.6 for v in states.v], "-r")
        plt.xlabel("Time [s]")
        plt.ylabel("Speed [km/h]")
        plt.grid(True)
        plt.title("E-Bike Speed Over Time")  # Optional: Add a title for speed plot
        plt.show()

if __name__ == '__main__':
    print("Pure pursuit path tracking simulation start")
    main()
