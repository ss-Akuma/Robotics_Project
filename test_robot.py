
import numpy as np
from robot import forward_kinematics

# Joint angles
theta1 = np.radians(45)
theta2 = np.radians(30)

# Calculate robot position
p0, p1, p2 = forward_kinematics(theta1, theta2)

print("Base:", p0)
print("Joint 2:", p1)
print("End Effector:", p2)
