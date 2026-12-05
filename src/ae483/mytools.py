"""Functions that you write.

Add your own code here, not in tools.py. Keeping them separate means you can
`git pull` our updates all semester without conflicts.
"""

from time import time, perf_counter

import numpy as np
from scipy.spatial.transform import Rotation
from itertools import permutations

# Makes everything in tools.py available here, just as if your code were at the
# bottom of that file.
from ae483.myclients import MyCrazyflieClient
from ae483.tools import *


def transform_data_mocap(raw_data):
    # Copy raw data
    data = {}
    for key, val in raw_data.items():
        data[key] = val.copy()

    # ZYX (yaw-pitch-roll) Euler angles <-> rotation matrix
    def R_from_ypr(psi, theta, phi):
        Rz = np.array([[np.cos(psi), -np.sin(psi), 0.],
                       [np.sin(psi),  np.cos(psi), 0.],
                       [0.,           0.,          1.]])
        Ry = np.array([[ np.cos(theta), 0., np.sin(theta)],
                       [ 0.,            1., 0.],
                       [-np.sin(theta), 0., np.cos(theta)]])
        Rx = np.array([[1., 0.,           0.],
                       [0., np.cos(phi), -np.sin(phi)],
                       [0., np.sin(phi),  np.cos(phi)]])
        return Rz @ Ry @ Rx

    def ypr_from_R(R):
        theta = np.arcsin(np.clip(-R[2, 0], -1., 1.))
        phi = np.arctan2(R[2, 1], R[2, 2])
        psi = np.arctan2(R[1, 0], R[0, 0])
        return psi, theta, phi

    # Define parameters
    d_1 = 0.016
    d_2 = 0.009
    
    # Pose of drone body frame in active marker frame
    R_inA_ofB = np.eye(3)
    p_inA_ofB = np.array([0., 0., -d_1])

    ####################################
    # START OF ANALYSIS AT TIME STEP 0
    #
    
    # Pose of drone world frame in active marker frame
    R_inA_ofW = np.eye(3)
    p_inA_ofW = np.array([0., 0., -(d_1 + d_2)])

    # Get measurements of (x, y, z) and (psi, theta, phi) from mocap
    x, y, z = data['x'][0], data['y'][0], data['z'][0]
    psi, theta, phi = data['yaw'][0], data['pitch'][0], data['roll'][0]

    # Pose of active marker frame in mocap world frame
    R_inQ_ofA = R_from_ypr(psi, theta, phi)
    p_inQ_ofA = np.array([x, y, z])
    
    # Pose of drone world frame in mocap world frame
    R_inQ_ofW = R_inQ_ofA @ R_inA_ofW
    p_inQ_ofW = p_inQ_ofA + R_inQ_ofA @ p_inA_ofW
    
    # Pose of mocap world frame in drone world frame
    R_inW_ofQ = R_inQ_ofW.T
    p_inW_ofQ = -R_inQ_ofW.T @ p_inQ_ofW

    #
    # END OF ANALYSIS AT TIME STEP 0
    ####################################

    for i in range(len(data['time'])):

        ####################################
        # START OF ANALYSIS AT TIME STEP i
        #

        # Get measurements of (x, y, z) and (psi, theta, phi) from mocap
        x, y, z = data['x'][i], data['y'][i], data['z'][i]
        psi, theta, phi = data['yaw'][i], data['pitch'][i], data['roll'][i]

        # Pose of active marker deck in mocap world frame
        R_inQ_ofA = R_from_ypr(psi, theta, phi)
        p_inQ_ofA = np.array([x, y, z])

        # Pose of drone body frame in mocap world frame
        R_inQ_ofB = R_inQ_ofA @ R_inA_ofB
        p_inQ_ofB = p_inQ_ofA + R_inQ_ofA @ p_inA_ofB

        # Pose of drone body frame in drone world frame
        R_inW_ofB = R_inW_ofQ @ R_inQ_ofB
        p_inW_ofB = p_inW_ofQ + R_inW_ofQ @ p_inQ_ofB

        # Replace measurements of (x, y, z) and (phi, theta, psi) from mocap
        data['x'][i], data['y'][i], data['z'][i] = p_inW_ofB
        data['yaw'][i], data['pitch'][i], data['roll'][i] = ypr_from_R(R_inW_ofB)

        #
        # END OF ANALYSIS AT TIME STEP i
        ####################################
    
    # Return the result
    return data


def precise_time_shift(raw_data_mocap, t, z_drone, t_shift_guess,
                       do_transform=True, t_min_offset=0.,
                       t_shift_rng=1., t_shift_res=0.05):
    """
    Find a value of t_shift that precisely aligns mocap data with
    drone data by sampling candidate values in the interval

        [t_shift_guess - t_shift_rng, t_shift_guess + t_shift_rng]
    
    at the resolution t_shift_res and returning the value that
    produces the minimum RMSE between z_drone and z_mocap.
    """

    # Create an array of time shifts over which to search
    t_shifts = np.linspace(
        t_shift_guess - t_shift_rng,
        t_shift_guess + t_shift_rng,
        int(1 + np.ceil((2 * t_shift_rng) / t_shift_res)),
    )

    # Print a warning if computation time is likely to be long
    if len(t_shifts) > 50:
        print(f'========================================================================')
        print(f'WARNING (precise_time_shift)\n')
        print(f'Searching the interval\n')
        print(f'  t_shift_bnds=[{min(t_shifts):4.2f}, {max(t_shifts):4.2f}]\n')
        print(f'with the resolution\n')
        print(f'  t_shift_res={t_shift_res:4.2f}\n')
        print(f'means computing RMSE for {len(t_shifts)} possible time shifts, which is likely')
        print(f'to be slow. You may want to decrease the size of the search interval')
        print(f'or increase the resolution.')
        print(f'========================================================================\n')

    # Create an array to hold the RMSE for each time shift
    RMSEs = np.empty_like(t_shifts)

    # Find the RMSE for each time shift
    for i, t_shift in enumerate(t_shifts):
        # Resample mocap data with time shift
        resampled_data_mocap = resample_data_mocap(
            raw_data_mocap,
            t,
            t_shift=t_shift,
            t_min_offset=t_min_offset,
        )

        # Transform mocap data
        if do_transform:
            transformed_data_mocap = transform_data_mocap(resampled_data_mocap)
        else:
            transformed_data_mocap = resampled_data_mocap

        # Get z estimate from mocap data
        z_mocap = transformed_data_mocap['z']

        # Find RMSE between z_mocap and z_drone
        RMSEs[i] = np.sqrt(np.mean((z_mocap - z_drone)**2))

    # Find the index of the minimum RMSE
    i_min = np.argmin(RMSEs)

    # Find the minimum RMSE
    RMSE_min = RMSEs[i_min]

    # Find the time shift that gives the minimum RMSE
    t_shift_min = t_shifts[i_min]
    
    # Return the result
    return t_shift_min


def sync_data_mocap(raw_data_mocap, t, z_drone,
                    do_transform=True, t_min_offset=0.,
                    t_shift_rng=1., t_shift_res=0.05):

    # Get rough guess at time shift
    t_shift_guess = rough_time_shift(
        raw_data_mocap,
        t,
        z_drone,
        t_min_offset=t_min_offset,
    )

    # Refine the rough guess to get the time shift that
    # minimizes RMSE between z_drone and z_mocap
    t_shift_min = precise_time_shift(
        raw_data_mocap,
        t,
        z_drone,
        t_shift_guess=t_shift_guess,
        do_transform=do_transform,
        t_min_offset=t_min_offset,
        t_shift_rng=t_shift_rng,
        t_shift_res=t_shift_res,
    )

    # Resample mocap data with this time shift
    resampled_data_mocap = resample_data_mocap(
        raw_data_mocap,
        t,
        t_shift=t_shift_min,
        t_min_offset=t_min_offset,
    )
    
    # Transform mocap data
    if do_transform:
        transformed_data_mocap = transform_data_mocap(resampled_data_mocap)
    else:
        transformed_data_mocap = resampled_data_mocap

    # Return the result
    return transformed_data_mocap


################################################
# Project Functions
################################################
def sample_locations(n: int, x_range: tuple, y_range: tuple, min_distance: float, start_location: np.ndarray, seed: int = None) -> np.ndarray:
    """Sample random locations within the specified x and y ranges.

    Args:
        n (int): Number of random locations to sample.
        x_range (tuple): A tuple specifying the range of x values (min_x, max_x).
        y_range (tuple): A tuple specifying the range of y values (min_y, max_y).
        min_distance (float): Minimum distance between sampled locations.
        start_location (np.ndarray): A tuple specifying the starting location (x0, y0).
        seed (int, optional): Random seed for reproducibility. Defaults to None.

    Returns:
        np.ndarray: An array of shape (n, 2) containing the sampled locations.
    """
    if seed is not None:
        np.random.seed(seed)
    locations = []
    while len(locations) < n:
        # Sample a random location within the specified ranges
        x = np.random.uniform(x_range[0], x_range[1])
        y = np.random.uniform(y_range[0], y_range[1])
        new_location = np.array([x, y])
        
        # Check if the new location is at least min_distance away from existing locations and the start location
        if all(np.linalg.norm(new_location - loc) >= min_distance for loc in locations) and np.linalg.norm(new_location - start_location) >= min_distance:
            locations.append(new_location)
    
    return np.array(locations)

def optimal_path(start_location: np.ndarray, locations: np.ndarray) -> np.ndarray:
    """Optimize the path through the given locations. Always starts and ends at the start location. TSP problem solved using the Held-Karp dynamic programming formulation (Held & Karp, 1962, Sec. 1.2).

    Args:   
        start_location (np.ndarray): The starting location.
        locations (np.ndarray): An array of shape (n, 2) containing the locations to visit.

    Returns:
        tuple: A tuple containing the optimized path (np.ndarray) and the computation time (float).
    """
    # City 1 (index 0) is the start; cities 2..n (indices 1..n-1) are the locations
    t0 = perf_counter()
    P = np.vstack([np.asarray(start_location, float), np.asarray(locations, float).reshape(-1, 2)])
    n = len(P)
    if n == 1:
        return P[[0, 0]], perf_counter() - t0
    a = np.linalg.norm(P[:, None] - P[None], axis=2) # cost matrix a_ij
    A = a[1:, 1:] # costs among cities 2..n

    # S is a subset of {2, ..., n} as a bitmask; bit b corresponds to city index b+1
    m = n - 1
    N = 1 << m
    C = np.full((N, m), np.inf) # C[S, l]: min cost from city 1 through all of S, ending at l

    # ---- Phase 1: compute C(S, l) recursively ----
    # (5a) n(S) = 1: C({l}, l) = a_1l
    for l in range(m):
        C[1 << l, l] = a[0, l + 1]

    masks = np.arange(N)
    size = np.zeros(N, dtype=int) # n(S)
    for b in range(m):
        size += (masks >> b) & 1

    # (5b) n(S) > 1: C(S, l) = min_{m in S-l} [C(S-l, m) + a_ml], in increasing n(S)
    for s in range(2, m + 1):
        S_s = masks[size == s]
        for l in range(m):
            S = S_s[((S_s >> l) & 1) == 1]
            C[S, l] = np.min(C[S ^ (1 << l)] + A[:, l], axis=1) # inf where m not in S-l

    # (6) optimum cost: min_l [C({2..n}, l) + a_l1]
    full = N - 1
    opt = np.min(C[full] + a[1:, 0])

    # ---- Phase 2: recover optimum permutation (i_n first, then i_{n-1}, ..., i_2) ----
    # (7) i_n satisfies opt = C({2..n}, i_n) + a_{i_n 1}
    l = int(np.flatnonzero(np.isclose(C[full] + a[1:, 0], opt))[0])
    tour, S = [l], full
    # (8) i_p satisfies C(S, i_{p+1}) = C(S - i_{p+1}, i_p) + a_{i_p i_{p+1}}
    for _ in range(m - 1):
        S_prev = S ^ (1 << l)
        l = int(np.flatnonzero(np.isclose(C[S_prev] + A[:, l], C[S, l]))[0])
        S = S_prev
        tour.append(l)

    order = [0] + [i + 1 for i in reversed(tour)] + [0]
    compute_time = perf_counter() - t0
    return P[order], compute_time

def naive_path(start_location: np.ndarray, locations: np.ndarray) -> np.ndarray:
    """Greedy path: from the current point, always go to the closest unvisited point, then return to start.

    Args:
        start_location (np.ndarray): The starting location.
        locations (np.ndarray): An array of shape (n, 2) containing the locations to visit.

    Returns:
        tuple: A tuple containing the optimized path (np.ndarray) and the computation time (float).
    """
    t0 = perf_counter()
    current = np.asarray(start_location, float)
    unvisited = list(np.asarray(locations, float))
    path = [current]

    while unvisited:
        # find the closest unvisited point
        dists = [np.linalg.norm(p - current) for p in unvisited]
        closest = unvisited.pop(int(np.argmin(dists)))
        path.append(closest)
        current = closest

    path.append(np.asarray(start_location, float))  # return home
    compute_time = perf_counter() - t0
    return np.array(path), compute_time

def brute_path(locations: np.ndarray, start_location: np.ndarray) -> np.ndarray:
    """Compute a naive path through the given locations by checking every possible ordering of the
    locations and returning the one with the minimum total distance. Always starts and ends at the
    start location.

    Args:
        locations (np.ndarray): An array of shape (n, 2) containing the locations to visit.
        start_location (np.ndarray): The starting location.

    Returns:
        tuple: A tuple containing the optimized path (np.ndarray) and the computation time (float).
    """
    t0 = perf_counter()
    perms = np.array(list(permutations(locations)))  # every ordering of the locations
    perms = [np.vstack([start_location, perm, start_location]) for perm in perms]
    best_cost, best_order = np.inf, None

    for i in range(len(perms)):
        cost = np.sum(np.linalg.norm(np.diff(perms[i], axis=0), axis=1))
        if cost < best_cost:
            best_cost, best_order = cost, i

    brute_path = perms[best_order]
    compute_time = perf_counter() - t0
    return brute_path, compute_time

def plot_path(locations: np.ndarray, start_location: np.ndarray, path: np.ndarray, x_range: tuple, y_range: tuple):
    """Plot the optimized path through the given locations.

    Args:
        locations (np.ndarray): An array of shape (n, 2) containing the locations to visit.
        start_location (np.ndarray): The starting location.
        path (np.ndarray): The optimized path.
        x_range (tuple): The range of x-coordinates to display.
        y_range (tuple): The range of y-coordinates to display.
    """
    plt.figure()
    plt.plot(*locations.T, 'o', label='Locations')
    plt.plot(*start_location, 's', label='Start')
    plt.quiver(
        path[:-1, 0], path[:-1, 1],
        np.diff(path[:, 0]), np.diff(path[:, 1]),
        angles='xy', scale_units='xy', scale=1,
        color='purple', width=0.005
    )
    plt.xlim(x_range)
    plt.ylim(y_range)
    plt.legend(loc='upper left', bbox_to_anchor=(1.02, 1))
    plt.title(f'Optimized path through {len(locations)} locations')
    plt.grid()
    plt.show()
    
def fly_path_milestone1(drone_client: MyCrazyflieClient, path: np.ndarray, t_hover: float, t_dropoff: float, t_hold_start: float = 0.,
                        v_lateral: float = 0.3, v_vertical: float = 0.1):
    """Fly the drone through the given path by calling drone_client.move(). Called in flight.py.

    Args:
        drone_client (MyCrazyflieClient): The drone client object.
        path (np.ndarray): An array of shape (n, 2) containing the locations to visit in optimal order. (actually is shapen (n+2, 2) because it includes the start and end locations)
        t_hover (float): The time to hover at each location (in seconds).
        t_dropoff (float): The time to hover at delivery height at each location (in seconds).
        t_hold_start (float): Time to hold at safe height above the start after takeoff, before
            the path (in seconds). 0 (the default) flies exactly as in Milestone 1.
        v_lateral (float): Speed of the moves between locations at safe height (in meters / second).
        v_vertical (float): Speed of takeoff, landing, and the descents and climbs at each location
            (in meters / second). The defaults (0.3, 0.1) fly exactly as in Milestones 1 and 2.
    """
                    # TODO: implement this function as required by Task 3 of Milestone #1
                    # Drone sequence:
                        # Take off to a safe height (e.g., 0.5 m)
                        # for each location in the path:
                            # Fly to the location at safe height (e.g., 0.5 m)
                            # Hover at the location for t_hover seconds
                            # Descend to delivery height (e.g., 0.2 m)
                            # Hover at delivery height for t_dropoff seconds
                            # Ascend back to safe height (e.g., 0.5 m)
                        # Return to the starting location at safe height (e.g., 0.5 m)
                        # Land at the starting location

    z_safe = 0.5  # Safe height for flying between locations
    z_dropoff = 0.2  # Delivery height for dropping off packages

    start_location = path[0]  # Starting location
    x0 = start_location[0]
    y0 = start_location[1]
    p = [x0, y0, z_safe] # current position
    print(p)

    # Take off to safe height
    drone_client.move_smooth([x0, y0, 0], p, 0, v_vertical)

    # Optional hold above the start (Milestone 2 Task 5: hold within 5 cm for 10 s)
    if t_hold_start > 0:
        drone_client.move(x0, y0, z_safe, 0, t_hold_start)

    for pos in path[1:-1]:
        x, y = pos[0], pos[1]
        #fly to the next location at safe height
        drone_client.move_smooth(p, [x, y, z_safe], 0, v_lateral)
        p = [x, y, z_safe]
        # hover at the location for t_hover sec
        drone_client.move(x, y, z_safe, 0, t_hover)
        # descend to delivery height
        drone_client.move_smooth(p, [x, y, z_dropoff], 0, v_vertical)
        # hover at delivery height for t_dropoff sec
        drone_client.move(x,y,z_dropoff, 0, t_dropoff)
        # ascend back to safe height
        drone_client.move_smooth([x, y, z_dropoff], p, 0 , v_vertical)

    # Return to the starting location at safe height
    drone_client.move_smooth(p, [x0, y0, z_safe], 0, v_lateral)
    # Land at the starting location
    drone_client.move_smooth([x0, y0, z_safe], [x0, y0, 0.1], 0, v_vertical) #added in small 0.1 m height to avoid crashing into the ground
    drone_client.stop(1.0)



def build_trajectory(path: np.ndarray, t_hover: float, t_dropoff: float, z_safe: float = 0.5, z_dropoff: float = 0.2, v: float = 0.3, z_land: float = 0.1, dt: float = 0.02):
    """Build the desired position over time for the same flight sequence as fly_path_milestone1, using
    the same constant-speed linear interpolation as drone_client.move_smooth.

    Args:
        path (np.ndarray): An array of shape (n+2, 2) containing the start, the locations in visit order, and the start again.
        t_hover (float): The time to hover at safe height above each location (in seconds).
        t_dropoff (float): The time to hover at delivery height at each location (in seconds).
        z_safe (float): Safe height for flying between locations (in meters).
        z_dropoff (float): Delivery height (in meters).
        v (float): Speed of every move (in meters / second).
        z_land (float): Height at which the landing move ends (in meters).
        dt (float): Sample time of the trajectory (in seconds).

    Returns:
        tuple: A tuple containing the times (np.ndarray of shape (N,)) and desired positions (np.ndarray of shape (N, 3)).
    """
    x0, y0 = path[0]

    # Waypoints to visit in order, each with the time to hold there
    waypoints = [([x0, y0, z_safe], 0.)]
    for x, y in path[1:-1]:
        waypoints += [([x, y, z_safe], t_hover), ([x, y, z_dropoff], t_dropoff), ([x, y, z_safe], 0.)]
    waypoints += [([x0, y0, z_safe], 0.), ([x0, y0, z_land], 0.)]

    # Times at which each waypoint is reached (and left, if holding)
    p = np.array([x0, y0, 0.])
    points, times = [p], [0.]
    for waypoint, hold in waypoints:
        waypoint = np.array(waypoint)
        points.append(waypoint)
        times.append(times[-1] + np.linalg.norm(waypoint - p) / v)
        if hold > 0:
            points.append(waypoint)
            times.append(times[-1] + hold)
        p = waypoint
    points = np.array(points)

    # Sample by linear interpolation between waypoints
    t = np.append(np.arange(0., times[-1], dt), times[-1])
    x_des = np.column_stack([np.interp(t, times, points[:, i]) for i in range(3)])
    return t, x_des

def check_trajectory(path: np.ndarray, t: np.ndarray, x_des: np.ndarray, v_max: float = 0.3, z_safe: float = 0.5, z_dropoff: float = 0.2, tol: float = 1e-6):
    """Check that a trajectory from build_trajectory visits the locations in order, never exceeds v_max,
    and stays at or above z_safe whenever it moves horizontally.

    Returns:
        dict: Pass/fail flags ('order', 'speed', 'altitude'), the numbers behind them ('max_target_error', 'max_speed', 'min_z_moving'), and 'passed'.
    """
    # Closest approach to each location at delivery height: how close, and when
    targets = np.hstack([path[1:-1], np.full((len(path) - 2, 1), z_dropoff)])
    dists = np.linalg.norm(x_des[:, None] - targets[None], axis=2)
    visit_times = t[np.argmin(dists, axis=0)]

    # Speed and horizontal speed of the setpoints
    velocity = np.diff(x_des, axis=0) / np.diff(t)[:, None]
    moving = np.linalg.norm(velocity[:, :2], axis=1) > tol

    result = {
        'max_target_error': np.max(np.min(dists, axis=0)),
        'max_speed': np.max(np.linalg.norm(velocity, axis=1)),
        'min_z_moving': np.min(np.maximum(x_des[:-1, 2], x_des[1:, 2])[moving]), # max handles the sample at a corner
    }
    result['order'] = bool(result['max_target_error'] < 1e-3 and np.all(np.diff(visit_times) > 0))
    result['speed'] = bool(result['max_speed'] <= v_max + tol)
    result['altitude'] = bool(result['min_z_moving'] >= z_safe - tol)
    result['passed'] = result['order'] and result['speed'] and result['altitude']
    return result

def plot_trajectory(path: np.ndarray, t: np.ndarray, x_des: np.ndarray, v_max: float = 0.3, z_safe: float = 0.5, z_dropoff: float = 0.2):
    """Plot the x-y path, z over time, and speed over time of a trajectory from build_trajectory."""
    speed = np.linalg.norm(np.diff(x_des, axis=0), axis=1) / np.diff(t)

    fig, (ax_xy, ax_z, ax_v) = plt.subplots(1, 3, figsize=(15, 4), tight_layout=True)

    ax_xy.plot(*x_des[:, :2].T, color='purple')
    ax_xy.plot(*path[0], 's', label='Start')
    ax_xy.plot(*path[1:-1].T, 'o', label='Locations')
    for i, loc in enumerate(path[1:-1]):
        ax_xy.annotate(str(i + 1), loc, textcoords='offset points', xytext=(6, 6))
    ax_xy.set_aspect('equal')
    ax_xy.set_title('Path in x-y')
    ax_xy.legend(loc='upper left', bbox_to_anchor=(1.02, 1))

    ax_z.plot(t, x_des[:, 2], color='purple')
    ax_z.axhline(z_safe, color='r', ls='--', label='z_safe')
    ax_z.axhline(z_dropoff, color='g', ls='--', label='z_dropoff')
    ax_z.set_title('Height')
    ax_z.legend()

    ax_v.plot(t[1:], speed, color='purple')
    ax_v.axhline(v_max, color='r', ls='--', label='v_max')
    ax_v.set_title('Speed')
    ax_v.legend()

    for ax in (ax_xy, ax_z, ax_v):
        ax.grid()
    plt.show()
