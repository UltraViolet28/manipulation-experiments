import pybullet as p
import pybullet_data
import time
import numpy as np
import cv2
import os

# --- Initialize PyBullet ---
p.connect(p.GUI)
p.setAdditionalSearchPath(pybullet_data.getDataPath())
p.setGravity(0, 0, -9.81)

# --- Add ground and ceiling ---
plane_id = p.loadURDF("plane.urdf")

# Ceiling (flat box above robot)
ceiling_visual = p.createVisualShape(p.GEOM_BOX, halfExtents=[1, 1, 0.01], rgbaColor=[0.7, 0.7, 0.7, 1])
ceiling_collision = p.createCollisionShape(p.GEOM_BOX, halfExtents=[1, 1, 0.01])
ceiling_body = p.createMultiBody(baseMass=0,
                                 baseCollisionShapeIndex=ceiling_collision,
                                 baseVisualShapeIndex=ceiling_visual,
                                 basePosition=[0, 0, 2.01])  # just above robot


# --- Add a table (box) below the robot ---
table_length = 1.7
table_width = 0.9
table_height = 0.05
table_z = 0.75  # height of top surface of the table

# White base color to avoid tinting the texture
table_visual = p.createVisualShape(
    shapeType=p.GEOM_BOX,
    halfExtents=[table_length/2, table_width/2, table_height/2],
    rgbaColor=[1, 1, 1, 1]
)

table_collision = p.createCollisionShape(
    shapeType=p.GEOM_BOX,
    halfExtents=[table_length/2, table_width/2, table_height/2]
)

table_body = p.createMultiBody(
    baseMass=0,
    baseCollisionShapeIndex=table_collision,
    baseVisualShapeIndex=table_visual,
    basePosition=[0.0, 0.0, table_z - table_height/2]
)

# --- Load and apply custom texture ---
texture_path = "one_piece.png"  # Make sure this file exists in the same directory
if os.path.exists(texture_path):
    texture_id = p.loadTexture(texture_path)
    p.changeVisualShape(table_body, -1, textureUniqueId=texture_id)
else:
    print(f"[ERROR] Texture file not found: {texture_path}")



# -----------------------------------------------------------------------------------------
# --- Load robot upside down, mounted to ceiling at z=1.0 ---
flip_quat = p.getQuaternionFromEuler([np.pi, 0, 0])
robot_id = p.loadURDF("kuka_iiwa/model.urdf", basePosition=[0, 0, 2.0], baseOrientation=flip_quat, useFixedBase=True)
ee_link_index = 6

# --- Grid Parameters ---

# x_min, x_max = -0.3, 0.3
# y_min, y_max = -0.3, 0.3
# x_points, y_points = 3, 3
# fixed_z = 1.0  # path height above the table

# --- Grid Parameters to fully cover the table ---
x_min, x_max = -0.85, 0.85
y_min, y_max = -0.45, 0.45
x_points, y_points = 5, 5   # Increase resolution if needed
fixed_z = 1.0  # Optional: allow this to vary via IK
pause_duration = 1.0

# --- Camera Parameters ---
img_width, img_height = 320, 240
fps = 20
output_file = "ee_camera_output.avi"

# --- Set up video writer ---
fourcc = cv2.VideoWriter_fourcc(*'XVID')
video_writer = cv2.VideoWriter(output_file, fourcc, fps, (img_width, img_height))

# --- Generate Zigzag Path ---
def generate_zigzag_path(x_min, x_max, y_min, y_max, x_points, y_points, z):
    xs = np.linspace(x_min, x_max, x_points)
    ys = np.linspace(y_min, y_max, y_points)
    path = []
    for i, y in enumerate(ys):
        row = xs if i % 2 == 0 else reversed(xs)
        for x in row:
            path.append([x, y, z])
    return path

path_points = generate_zigzag_path(x_min, x_max, y_min, y_max, x_points, y_points, fixed_z)

# --- Main Loop ---
try:
    while True:
        for point in path_points:
            # joint_positions = p.calculateInverseKinematics(robot_id, ee_link_index, point)
            
            # Keep EE pointing straight down in world coordinates
            down_orientation = p.getQuaternionFromEuler([0, np.pi, 0])  # flip pitch 180°
            joint_positions = p.calculateInverseKinematics(
                robot_id,
                ee_link_index,
                targetPosition=point,
                targetOrientation=down_orientation
            )

            for _ in range(100):
                for j in range(p.getNumJoints(robot_id)):
                    p.setJointMotorControl2(robot_id, j, p.POSITION_CONTROL,
                                            targetPosition=joint_positions[j], force=200)
                p.stepSimulation()

                # --- EE Pose and Camera Aligned with EE ---
                link_state = p.getLinkState(robot_id, ee_link_index, computeForwardKinematics=True)
                ee_pos = np.array(link_state[4])
                ee_ori = link_state[5]
                rot_matrix = np.array(p.getMatrixFromQuaternion(ee_ori)).reshape(3, 3)

                cam_eye = ee_pos
                cam_forward = rot_matrix[:, 2]         # EE -Z
                cam_up = rot_matrix[:, 1]              # EE Y
                cam_target = cam_eye + 0.1 * cam_forward

                view_matrix = p.computeViewMatrix(cam_eye, cam_target, cam_up)
                proj_matrix = p.computeProjectionMatrixFOV(fov=60, aspect=1.0, nearVal=0.01, farVal=10)

                width, height, rgb_img, _, _ = p.getCameraImage(
                    width=img_width, height=img_height,
                    viewMatrix=view_matrix,
                    projectionMatrix=proj_matrix,
                    renderer=p.ER_BULLET_HARDWARE_OPENGL
                )

                rgb_array = np.reshape(rgb_img, (height, width, 4))[:, :, :3].astype(np.uint8)
                bgr_array = cv2.cvtColor(rgb_array, cv2.COLOR_RGB2BGR)


                # Show Live Stream
                cv2.imshow("Live End-Effector Camera", bgr_array)

                # Write to video file
                video_writer.write(bgr_array)

                if cv2.waitKey(1) == 27:
                    raise KeyboardInterrupt

                time.sleep(1. / 240.)

            for _ in range(int(pause_duration / (1. / 240.))):
                p.stepSimulation()
                time.sleep(1. / 240.)

except KeyboardInterrupt:
    print(f"\nRecording saved to: {os.path.abspath(output_file)}")
    video_writer.release()
    cv2.destroyAllWindows()
    p.disconnect()
