import numpy as np
import matplotlib.pyplot as plt

from rrt import rrt
from collision import check_collision


def quintic_interpolation(q0, qf, duration, dt=0.02):

    time = np.arange(0, duration, dt)
    s = time / duration

    blend = (
        10 * s**3
        - 15 * s**4
        + 6 * s**5
    )

    trajectory = q0 + (qf - q0) * blend[:, None]

    return time, trajectory


def generate_trajectory(path, duration_per_segment=1.0, dt=0.02):

    all_trajectory = []
    all_time = []

    current_time = 0

    for i in range(len(path) - 1):

        q0 = path[i]
        qf = path[i + 1]

        time, segment = quintic_interpolation(
            q0,
            qf,
            duration_per_segment,
            dt
        )

        all_trajectory.append(segment)
        all_time.append(time + current_time)

        current_time += duration_per_segment

    trajectory = np.vstack(all_trajectory)
    time = np.concatenate(all_time)

    trajectory = np.vstack([trajectory, path[-1]])
    time = np.append(time, current_time)

    return time, trajectory


def validate_trajectory(trajectory):

    for q in trajectory:

        if check_collision(q[0], q[1]):
            return False

    return True


def plot_trajectory(time, trajectory):

    plt.figure(figsize=(10, 5))

    plt.plot(
        time,
        np.degrees(trajectory[:, 0]),
        label="Theta 1"
    )

    plt.plot(
        time,
        np.degrees(trajectory[:, 1]),
        label="Theta 2"
    )

    plt.xlabel("Time (seconds)")
    plt.ylabel("Joint angle (degrees)")
    plt.title("Quintic Trajectory")

    plt.grid()
    plt.legend()
    plt.show()


if __name__ == "__main__":

    start = np.radians([-120, 0])
    goal = np.radians([-60, -90])

    path = rrt(start, goal)

    if path is None:
        print("No path found!")
    else:

        print("Path found!")

        time, trajectory = generate_trajectory(path)

        print("Trajectory points:", len(trajectory))

        if validate_trajectory(trajectory):
            print("Trajectory is collision-free!")
        else:
            print("Trajectory collision detected!")

        plot_trajectory(time, trajectory)