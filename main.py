import time
import numpy as np
import pybullet as p

from simulation import start_simulation, set_joint_angles
from trajectory import generate_trajectory
from rrt import rrt


def main():
    start = np.radians([-120, 0])
    goal = np.radians([-60, -90])

    print("Planning path...")
    path = rrt(start, goal)

    if path is None:
        print("No path found!")
        return

    print("Path found!")

    # فاصله‌ی زمانی نقاط مسیر را با شبیه‌سازی هماهنگ می‌کنیم
    time_values, trajectory = generate_trajectory(path, dt=0.02)

    print("Trajectory generated!")

    physics_client, robot = start_simulation()

    try:
        for i, q in enumerate(trajectory):

            if not p.isConnected(physics_client):
                print("PyBullet connection lost!")
                break

            set_joint_angles(robot, q[0], q[1])

            for _ in range(5):

                if not p.isConnected(physics_client):
                    break

                p.stepSimulation()
                time.sleep(1 / 240)

            if i % 100 == 0:
                print(f"Executing point {i}/{len(trajectory)}")

        print("Trajectory execution completed!")

        while p.isConnected(physics_client):
            p.stepSimulation()
            time.sleep(1 / 240)

    finally:
        if p.isConnected(physics_client):
            p.disconnect(physics_client)


if __name__ == "__main__":
    main()