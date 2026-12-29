import numpy as np
import matplotlib.pyplot as plt

from collision import check_collision


# RRT parameters
MAX_ITERATIONS = 20000
STEP_SIZE = 0.12
GOAL_BIAS = 0.15
EDGE_RESOLUTION = 0.02


def angle_difference(q1, q2):
    return (q2 - q1 + np.pi) % (2 * np.pi) - np.pi


def distance(q1, q2):
    delta = angle_difference(q1, q2)
    return np.linalg.norm(delta)


def is_edge_collision_free(q1, q2):

    delta = angle_difference(q1, q2)
    d = np.linalg.norm(delta)

    steps = max(2, int(np.ceil(d / EDGE_RESOLUTION)))

    for i in range(steps + 1):

        alpha = i / steps
        q = q1 + alpha * delta

        if check_collision(q[0], q[1]):
            return False

    return True

def rrt(start, goal):

    start = np.array(start, dtype=float)
    goal = np.array(goal, dtype=float)

    if check_collision(start[0], start[1]):
        raise ValueError("Start configuration is in collision!")

    if check_collision(goal[0], goal[1]):
        raise ValueError("Goal configuration is in collision!")

    nodes = [start]
    parents = [-1]

    for iteration in range(MAX_ITERATIONS):

        # 1. Random sampling
        if np.random.random() < GOAL_BIAS:
            q_rand = goal
        else:
            q_rand = np.random.uniform(
                -np.pi,
                np.pi,
                size=2
            )

        # 2. Find nearest node
        nearest_index = min(
            range(len(nodes)),
            key=lambda i: distance(nodes[i], q_rand)
        )

        q_near = nodes[nearest_index]

        # 3. Move toward random point
        direction = angle_difference(q_near, q_rand)
        d = np.linalg.norm(direction)

        if d == 0:
            continue

        q_new = q_near + direction / d * min(STEP_SIZE, d)

        q_new = (q_new + np.pi) % (2 * np.pi) - np.pi

        # 4. Check the entire new edge
        if not is_edge_collision_free(q_near, q_new):
            continue

        # 5. Add new node
        nodes.append(q_new)
        parents.append(nearest_index)

        new_index = len(nodes) - 1

        # 6. Check connection to goal
        if distance(q_new, goal) <= STEP_SIZE:

            if is_edge_collision_free(q_new, goal):

                nodes.append(goal)
                parents.append(new_index)

                # 7. Extract path
                path = []
                current = len(nodes) - 1

                while current != -1:
                    path.append(nodes[current])
                    current = parents[current]

                path.reverse()

                return np.array(path)

    return None


def plot_path(path):

    if path is None:
        print("No path found!")
        return

    plt.figure(figsize=(8, 7))

    plt.plot(
        np.degrees(path[:, 0]),
        np.degrees(path[:, 1]),
        "b-o",
        markersize=3,
        label="RRT Path"
    )

    plt.scatter(
        np.degrees(path[0, 0]),
        np.degrees(path[0, 1]),
        color="green",
        s=100,
        label="Start"
    )

    plt.scatter(
        np.degrees(path[-1, 0]),
        np.degrees(path[-1, 1]),
        color="red",
        s=100,
        label="Goal"
    )

    plt.xlim(-180, 180)
    plt.ylim(-180, 180)

    plt.xlabel("Theta 1 (degrees)")
    plt.ylabel("Theta 2 (degrees)")

    plt.title("RRT Path Planning")
    plt.grid()
    plt.legend()
    plt.show()


if __name__ == "__main__":

    start = np.radians([-120, 0])
    goal = np.radians([-60, -90])

    path = rrt(start, goal)

    if path is not None:
        print("Path found!")
        print("Number of waypoints:", len(path))
        print("Path in degrees:")
        print(np.round(np.degrees(path), 2))

    plot_path(path)