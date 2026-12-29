import numpy as np
from collision import check_collision

# حالت اول: ربات در وضعیت بدون برخورد
result1 = check_collision(
    np.radians(45),
    np.radians(30)
)

print("Test 1:", result1)

# حالت دوم: ربات در وضعیت برخورد
result2 = check_collision(0, 0)

print("Test 2:", result2)