import pybullet as p
import pybullet_data
import time
import numpy as np

# --- Setup PyBullet ---
p.connect(p.GUI)
p.setAdditionalSearchPath(pybullet_data.getDataPath())
p.setGravity(0, 0, -9.81)

plane_id = p.loadURDF("plane.urdf")
robot_id = p.loadURDF("kuka_iiwa/model.urdf", useFixedBase=True)

ee_link_index = 6  # KUKA iiwa end effector link index

# --- Waypoints for the end effector to visit ---
waypoints = [
    [0.5, 0.0, 0.6],
    [0.45, 0.2, 0.55],
    [0.4, 0.3, 0.5],
    [0.35, 0.2, 0.45],
    [0.4, 0.0, 0.4],
    [0.45, -0.2, 0.45],
    [0.5, -0.3, 0.5],
    [0.55, -0.2, 0.55],
    [0.6, 0.0, 0.6],
    [0.55, 0.2, 0.65],
    [0.5, 0.3, 0.6],
    [0.45, 0.2, 0.55],
    [0.5, 0.0, 0.6],  # back to start
]

# --- Parameters ---
interpolation_steps = 100  # number of intermediate points between waypoints
step_time = 1.0 / 240.0    # simulation step time

# --- Function to interpolate between waypoints for smooth path ---
def interpolate_path(points, steps_per_segment):
    path = []
    for i in range(len(points) - 1):
        start = np.array(points[i])
        end = np.array(points[i + 1])
        for t in np.linspace(0, 1, steps_per_segment):
            pos = (1 - t) * start + t * end
            path.append(pos)
    return path

# Create the full trajectory by interpolating between waypoints
trajectory = interpolate_path(waypoints, interpolation_steps)

# --- Continuous loop to move the arm through the trajectory ---
while True:
    for target_pos in trajectory:
        # Calculate inverse kinematics for the target end effector position
        joint_positions = p.calculateInverseKinematics(
            bodyUniqueId=robot_id,
            endEffectorLinkIndex=ee_link_index,
            targetPosition=target_pos
        )

        # Apply the joint position commands to all robot joints
        for joint_index in range(p.getNumJoints(robot_id)):
            p.setJointMotorControl2(
                bodyUniqueId=robot_id,
                jointIndex=joint_index,
                controlMode=p.POSITION_CONTROL,
                targetPosition=joint_positions[joint_index],
                force=200
            )

        # Step simulation and wait a bit to slow down the motion for visibility
        p.stepSimulation()
        time.sleep(step_time)

