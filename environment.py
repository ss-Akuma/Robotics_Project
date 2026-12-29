
import pybullet as p


# All obstacles are defined in the robot's XY plane.
# Each obstacle is represented by its center and dimensions.

OBSTACLES = [
    {
        "x": 1.2,
        "y": -0.2,
        "width": 0.35,
        "height": 0.5
    },
    {
        "x": -0.4,
        "y": 0.8,
        "width": 0.4,
        "height": 0.35
    },
    {
        "x": 1.35,
        "y": 1.25,
        "width": 0.35,
        "height": 0.35
    }
]


def create_environment(physics_client):

    obstacle_ids = []

    for obstacle in OBSTACLES:

        # Read obstacle dimensions
        width = obstacle["width"]
        height = obstacle["height"]

        # Create collision geometry
        collision_shape = p.createCollisionShape(
            shapeType=p.GEOM_BOX,
            halfExtents=[
                width / 2,
                height / 2,
                0.15
            ],
            physicsClientId=physics_client
        )

        # Create visual geometry
        visual_shape = p.createVisualShape(
            shapeType=p.GEOM_BOX,
            halfExtents=[
                width / 2,
                height / 2,
                0.15
            ],
            rgbaColor=[0.8, 0.2, 0.2, 1],
            physicsClientId=physics_client
        )

        # Place obstacle in the simulation
        obstacle_id = p.createMultiBody(
            baseMass=0,
            baseCollisionShapeIndex=collision_shape,
            baseVisualShapeIndex=visual_shape,
            basePosition=[
                obstacle["x"],
                obstacle["y"],
                0.5
            ],
            physicsClientId=physics_client
        )

        obstacle_ids.append(obstacle_id)

    return obstacle_ids
