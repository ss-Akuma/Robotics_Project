
import pybullet as p
import pybullet_data
import time
import numpy as np
from environment import create_environment


def start_simulation():

    # Connect to PyBullet GUI
    physics_client = p.connect(p.GUI)

    # Load PyBullet default assets
    p.setAdditionalSearchPath(pybullet_data.getDataPath())

    # Configure physics
    p.setGravity(0, 0, -9.81)
    p.setTimeStep(1 / 240)

    # Load ground plane
    p.loadURDF("plane.urdf")

    # Load our robot
    robot = p.loadURDF(
        "robot.urdf",
        basePosition=[0, 0, 0.5],
        useFixedBase=True
    )

    obstacle_ids = create_environment(physics_client)

    # Configure camera
    p.resetDebugVisualizerCamera(
        cameraDistance=3.5,
        cameraYaw=45,
        cameraPitch=-30,
        cameraTargetPosition=[0.8, 0, 0.5]
    )

    # Get robot joint information
    num_joints = p.getNumJoints(robot)

    print("Robot loaded successfully!")
    print("Number of joints:", num_joints)

    return physics_client, robot


def set_joint_angles(robot, theta1, theta2):

    # Control both revolute joints
    p.setJointMotorControlArray(
        bodyUniqueId=robot,
        jointIndices=[0, 1],
        controlMode=p.POSITION_CONTROL,
        targetPositions=[theta1, theta2]
    )


def run_simulation():

    physics_client, robot = start_simulation()

    try:

        # Initial joint angles
        theta1 = np.radians(45)
        theta2 = np.radians(30)

        # Set target angles
        set_joint_angles(robot, theta1, theta2)

        # Simulation loop
        while p.isConnected(physics_client):

            p.stepSimulation()
            time.sleep(1 / 240)

    finally:

        if p.isConnected(physics_client):
            p.disconnect(physics_client)


if __name__ == "__main__":
    run_simulation()
