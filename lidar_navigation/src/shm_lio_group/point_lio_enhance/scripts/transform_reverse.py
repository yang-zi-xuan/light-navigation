import numpy as np


def rpy2R(roll, pitch, yaw):
    R_yaw = np.array([[np.cos(yaw), -np.sin(yaw), 0], [np.sin(yaw), np.cos(yaw), 0], [0, 0, 1]])
    R_pitch = np.array(
        [[np.cos(pitch), 0, np.sin(pitch)], [0, 1, 0], [-np.sin(pitch), 0, np.cos(pitch)]]
    )
    R_roll = np.array(
        [[1, 0, 0], [0, np.cos(roll), -np.sin(roll)], [0, np.sin(roll), np.cos(roll)]]
    )
    R = R_yaw.dot(R_pitch).dot(R_roll)
    return R


# T R
T = np.array([0.12, 0, 0.125])

# 从欧拉角变成旋转矩阵
yaw = 0
pitch = 0.348
roll = 0

R = rpy2R(roll, pitch, yaw)

# R = np.array([[1,0,0],
#               [0,1,0],
#               [0,0,1]])

R_Reversed = R.T
T_Reversed = -R_Reversed.dot(T)

print("Before Reversing")
print("T: ")
print(f"[ {T[0]}, {T[1]}, {T[2]} ]")
print("R: ")
print(
    f"[ {R[0,0]}, {R[0,1]}, {R[0,2]},\n  {R[1,0]}, {R[1,1]}, {R[1,2]},\n  {R[2,0]}, {R[2,1]}, {R[2,2]} ]"
)

print("After Reversing")
print("T_Reversed: ")
print(f"[ {T_Reversed[0]}, {T_Reversed[1]}, {T_Reversed[2]} ]")
print("R_Reversed: ")
print(
    f"[ {R_Reversed[0,0]}, {R_Reversed[0,1]}, {R_Reversed[0,2]},\n  {R_Reversed[1,0]}, {R_Reversed[1,1]}, {R_Reversed[1,2]},\n  {R_Reversed[2,0]}, {R_Reversed[2,1]}, {R_Reversed[2,2]} ]"
)
