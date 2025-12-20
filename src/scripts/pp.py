from pyproj import Proj, transform
import numpy as np
import math
import matplotlib.pyplot as plt

# Parameters
k = 0.1  # look forward gain
Lfc = 2.0  # [m] look-ahead distance
Kp = 1.0  # speed proportional gain
dt = 0.1  # [s] time tick
WB = 0.2  # [m] wheel base of vehicle

show_animation = True

# Waypoints (latitude, longitude)
waypoints = [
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
 [17.602361, 78.126621],
 [17.602352, 78.126610],
 [17.602342, 78.126604],
 [17.602329, 78.126601],
 [17.602314, 78.126601],
 [17.602301, 78.126602],
 [17.602287, 78.126602],
 [17.602273, 78.126603],
 [17.602260, 78.126604],
 [17.602245, 78.126606],
 [17.602231, 78.126607],
 [17.602216, 78.126608],
 [17.602202, 78.126608],
 [17.602190, 78.126609],
 [17.602179, 78.126608],
 [17.602166, 78.126588],
[17.602155, 78.126588],
[17.602142, 78.126589],
[17.602129, 78.126589],
[17.602116, 78.126590],
[17.602100, 78.126591],
[17.602086, 78.126592],
[17.602072, 78.126592],
[17.602057, 78.126593],
[17.602042, 78.126594],
[17.602021, 78.126598],
[17.602005, 78.126602],
[17.601992, 78.126612],
[17.601983, 78.126627],
[17.601980, 78.126643],
[17.601977, 78.126659],
[17.601977, 78.126678]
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

    # Shift coordinates to the origin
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
    a = Kp * (target - current)
    return a

class TargetCourse:
    def __init__(self, cx, cy):
        self.cx = cx
        self.cy = cy
        self.old_nearest_point_index = None

    def search_target_index(self, state):
        if self.old_nearest_point_index is None:
            dx = [state.x - icx for icx in self.cx]
            dy = [state.y - icy for icy in self.cy]
            d = np.hypot(dx, dy)
            ind = np.argmin(d)
            self.old_nearest_point_index = ind
        else:
            ind = self.old_nearest_point_index
            distance_this_index = self.calc_distance(state, ind)
            while True:
                distance_next_index = self.calc_distance(state, ind + 1)
                if distance_this_index < distance_next_index:
                    break
                ind += 1
                distance_this_index = distance_next_index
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

    delta = math.atan2(2.0 * WB * math.sin(alpha) / Lf, 1.0)

    return delta, ind

def plot_arrow(x, y, yaw, length=1.0, width=0.5, fc="r", ec="k"):
    if not show_animation:
        return
    plt.arrow(x, y, length * math.cos(yaw), length * math.sin(yaw),
              fc=fc, ec=ec, head_width=width, head_length=width)

def main():
    cx, cy = convert_to_cartesian(waypoints)

    target_speed = 10.0 / 3.6  # [m/s]
    T = 100.0  # max simulation time

    state = State(x=0.0, y=0.0, yaw=0.0, v=0.0)

    lastIndex = len(cx) - 1
    time = 0.0
    states = States()
    states.append(time, state)
    target_course = TargetCourse(cx, cy)
    target_ind, _ = target_course.search_target_index(state)

    while T >= time and lastIndex > target_ind:

        ai = proportional_control(target_speed, state.v)
        di, target_ind = pure_pursuit_steer_control(state, target_course, target_ind)

        state.update(ai, di)

        time += dt
        states.append(time, state)

        if show_animation:
            plt.cla()
            plt.gcf().canvas.mpl_connect(
                'key_release_event',
                lambda event: [exit(0) if event.key == 'escape' else None])
            plot_arrow(state.x, state.y, state.yaw)
            plt.plot(cx, cy, "-r", label="course")
            plt.plot(states.x, states.y, "-b", label="trajectory")
            plt.plot(cx[target_ind], cy[target_ind], "xg", label="target")
            plt.axis("equal")
            plt.grid(True)
            plt.title("Speed[km/h]:" + str(state.v * 3.6)[:4])
            plt.pause(0.001)

    if show_animation:
        plt.cla()
        plt.plot(cx, cy, ".r", label="course")
        plt.plot(states.x, states.y, "-b", label="trajectory")
        plt.legend()
        plt.xlabel("x[m]")
        plt.ylabel("y[m]")
        plt.axis("equal")
        plt.grid(True)

        plt.subplots(1)
        plt.plot(states.t, [iv * 3.6 for iv in states.v], "-r")
        plt.xlabel("Time[s]")
        plt.ylabel("Speed[km/h]")
        plt.grid(True)
        plt.show()

if __name__ == '__main__':
    print("Pure pursuit path tracking simulation start")
    main()
