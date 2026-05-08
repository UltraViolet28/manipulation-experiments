import pybullet as p
import pybullet_data
import time
import numpy as np
import cv2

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
            for x in xs:
                path.append([x, y, z])
        else:
            for x in reversed(xs):
                path.append([x, y, z])
    return path

path_points = generate_zigzag_path(x_min, x_max, y_min, y_max, x_points, y_points, fixed_z)

# --- Movement loop ---
while True:
    for point in path_points:
        joint_positions = p.calculateInverseKinematics(robot_id, ee_link_index, point)

        # Move to joint positions smoothly
        for _ in range(100):
            for joint_index in range(p.getNumJoints(robot_id)):
                p.setJointMotorControl2(robot_id, joint_index, p.POSITION_CONTROL,
                                        targetPosition=joint_positions[joint_index], force=200)
            p.stepSimulation()
            time.sleep(1. / 240.)

        # --- Get end effector pose ---
        link_state = p.getLinkState(robot_id, ee_link_index, computeForwardKinematics=True)
        ee_pos = np.array(link_state[4])     # world position
        ee_ori = link_state[5]               # world orientation (quaternion)
        rot_matrix = np.array(p.getMatrixFromQuaternion(ee_ori)).reshape(3, 3)

        # --- Camera configuration aligned with EE ---
        cam_eye = ee_pos
        cam_forward = rot_matrix[:, 2]  # EE -Z axis
        cam_up = rot_matrix[:, 1]        # EE +Y axis
        cam_target = cam_eye + 0.1 * cam_forward

        view_matrix = p.computeViewMatrix(cam_eye, cam_target, cam_up)
        proj_matrix = p.computeProjectionMatrixFOV(fov=60, aspect=1.0, nearVal=0.01, farVal=10)

        # Capture image
        width, height, rgb_img, depth_img, seg_img = p.getCameraImage(
            width=320,
            height=240,
            viewMatrix=view_matrix,
            projectionMatrix=proj_matrix,
            renderer=p.ER_BULLET_HARDWARE_OPENGL
        )

        # Convert and show RGB
        rgb_array = np.reshape(rgb_img, (height, width, 4))[:, :, :3].astype(np.uint8)
        cv2.imshow("EE Tip Camera (Aligned)", rgb_array)
        cv2.waitKey(1)

        # Pause at the point
        pause_steps = int(pause_duration / (1. / 240.))
        for _ in range(pause_steps):
            p.stepSimulation()
            time.sleep(1. / 240.)
