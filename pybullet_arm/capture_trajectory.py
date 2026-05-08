import pybullet as p
import pybullet_data
import time
import numpy as np

# --- Initialize PyBullet ---
p.connect(p.GUI)
p.setAdditionalSearchPath(pybullet_data.getDataPath())
p.setGravity(0, 0, -9.81)

plane_id = p.loadURDF("plane.urdf")
robot_id = p.loadURDF("kuka_iiwa/model.urdf", useFixedBase=True)
ee_link_index = 6  # End effector link index for KUKA iiwa

# --- Zig-zag grid parameters ---
x_min, x_max = 0.3, 0.7
y_min, y_max = -0.4, 0.4
x_points = 3
y_points = 3
fixed_z = 0.5

pause_duration = 1.0  # seconds to pause at each point

# --- Generate zig-zag path ---
def generate_zigzag_path(x_min, x_max, y_min, y_max, x_points, y_points, z):
    xs = np.linspace(x_min, x_max, x_points)
    ys = np.linspace(y_min, y_max, y_points)
    path = []
    for i, y in enumerate(ys):
        if i % 2 == 0:
            # Left to right
            for x in xs:
                path.append([x, y, z])
        else:
            # Right to left
            for x in reversed(xs):
                path.append([x, y, z])
    return path

# Create zig-zag path
path_points = generate_zigzag_path(x_min, x_max, y_min, y_max, x_points, y_points, fixed_z)

# --- Move through each point and pause ---
while True:
    for point in path_points:
        joint_positions = p.calculateInverseKinematics(robot_id, ee_link_index, point)

        # Move to target joint positions
        for _ in range(100):  # give it time to reach the position smoothly
            for joint_index in range(p.getNumJoints(robot_id)):
                p.setJointMotorControl2(robot_id, joint_index, p.POSITION_CONTROL,
                                        targetPosition=joint_positions[joint_index], force=200)
            p.stepSimulation()
            time.sleep(1./240.)

        # Pause at the point
        pause_steps = int(pause_duration / (1./240.))
        for _ in range(pause_steps):
            p.stepSimulation()
            time.sleep(1./240.)

