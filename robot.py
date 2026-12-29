
import numpy as np

# Robot link lengths (meters)
L1 = 1.0
L2 = 0.8


def forward_kinematics(theta1, theta2):

    # Base position
    x0 = 0.0
    y0 = 0.0

    # End position of link 1
    x1 = L1 * np.cos(theta1)
    y1 = L1 * np.sin(theta1)

    # End position of link 2
    x2 = x1 + L2 * np.cos(theta1 + theta2)
    y2 = y1 + L2 * np.sin(theta1 + theta2)

    # Return all three points
    return (x0, y0), (x1, y1), (x2, y2)
