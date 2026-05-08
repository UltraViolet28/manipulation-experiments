import pybullet as p
import pybullet_data
import time
import numpy as np

# Setup PyBullet
p.connect(p.GUI)
p.setAdditionalSearchPath(pybullet_data.getDataPath())
p.setGravity(0, 0, -9.81)

plane_id = p.loadURDF("plane.urdf")
robot_id = p.loadURDF("kuka_iiwa/model.urdf", useFixedBase=True)

ee_link_index = 6  # KUKA iiwa end effector

# Parameters for sweeping motion
fixed_z = 0.5        # height of the horizontal plane
x_min, x_max = 0.3, 0.7  # sweep limits along X
y_min, y_max = -0.3, 0.3 # sweep limits along Y
y_step = 0.05        # step size for moving Y
x_steps = 50        # number of interpolation steps in one sweep line
step_time = 0.02

# Generate one sweep line of points (X from min to max at fixed Y)
def generate_sweep_line(y, reverse=False):
    if reverse:
        xs = np.linspace(x_max, x_min, x_steps)
    else:
        xs = np.linspace(x_min, x_max, x_steps)
    return [[x, y, fixed_z] for x in xs]

# Main loop variables
current_y = y_min
y_direction = 1   # +1 to go up in Y, -1 to go down
reverse_x = False

while True:
    # Generate sweep line at current Y
    sweep_line = generate_sweep_line(current_y, reverse=reverse_x)
    
    # Move through sweep line points
    for target_pos in sweep_line:
        joint_positions = p.calculateInverseKinematics(
            robot_id, ee_link_index, target_pos
        )
        for joint_index in range(p.getNumJoints(robot_id)):
            p.setJointMotorControl2(
                robot_id, joint_index, p.POSITION_CONTROL,
                joint_positions[joint_index], force=200
            )
        p.stepSimulation()
        time.sleep(step_time)
    
    # Update Y position for next sweep line
    current_y += y_direction * y_step
    
    # Check if Y crossed bounds, reverse direction or reset
    if current_y > y_max:
        current_y = y_max
        y_direction = -1
        reverse_x = not reverse_x
    elif current_y < y_min:
        current_y = y_min
        y_direction = 1
        reverse_x = not reverse_x

