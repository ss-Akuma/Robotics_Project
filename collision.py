from shapely.geometry import LineString, box

from robot import forward_kinematics
from environment import OBSTACLES

LINK_RADIUS = 0.04
SAFETY_MARGIN = 0.02


def check_collision(theta1, theta2):

    p0, p1, p2 = forward_kinematics(theta1, theta2)

    link1 = LineString([p0, p1]).buffer(
        LINK_RADIUS + SAFETY_MARGIN
    )

    link2 = LineString([p1, p2]).buffer(
        LINK_RADIUS + SAFETY_MARGIN
    )

    for obstacle in OBSTACLES:

        obstacle_shape = box(
            obstacle["x"] - obstacle["width"] / 2,
            obstacle["y"] - obstacle["height"] / 2,
            obstacle["x"] + obstacle["width"] / 2,
            obstacle["y"] + obstacle["height"] / 2
        )

        if link1.intersects(obstacle_shape):
            return True

        if link2.intersects(obstacle_shape):
            return True

    return False