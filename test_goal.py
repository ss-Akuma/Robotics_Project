import numpy as np
from collision import check_collision

start = np.radians([-120, 0])
goal = np.radians([60, -90])

steps = 100
collision_found = False

for i in range(steps + 1):

    alpha = i / steps
    q = start + alpha * (goal - start)

    if check_collision(q[0], q[1]):
        collision_found = True
        print("Collision detected at:", np.round(np.degrees(q), 2))
        break

if collision_found:
    print("Direct path is blocked!")
else:
    print("Direct path is collision-free!")