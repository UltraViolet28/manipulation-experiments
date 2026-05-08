import pybullet as p
import pybullet_data
import numpy as np
import imageio
import os
import time

# Setup simulation
p.connect(p.GUI)
p.setAdditionalSearchPath(pybullet_data.getDataPath())
p.setGravity(0, 0, -9.81)

# Load ground and robot
p.loadURDF("plane.urdf")
robot_id = p.loadURDF("kuka_iiwa/model.urdf", useFixedBase=True)
ee_link_index = 6

# Zig-zag path
x_min, x_max = 0.3, 0.7
y_min, y_max = -0.3, 0.3
x_points = 10
y_points = 6
z_height = 0.5
pause_duration = 1.0

def generate_zigzag_path(x_min, x_max, y_min, y_max, x_points, y_points, z):
    xs = np.linspace(x_min, x_max, x_points)
    ys = np.linspace(y_min, y_max, y_points)
    path = []
    for i, y in enumerate(ys):
        row = xs if i % 2 == 0 else reversed(xs)
        for x in row:
            path.append([x, y, z])
    return path

path_points = generate_zigzag_path(x_min, x_max, y_min, y_max, x_points, y_points, z_height)

# Frame capture
frame_dir = "frames"
os.makedirs(frame_dir, exist_ok=True)
frame_paths = []
frame_count = 0

def get_camera():
    cam_target = [0.5, 0.0, 0.4]
    cam_distance = 1.2
    cam_yaw = 45
    cam_pitch = -30
    view_matrix = p.computeViewMatrixFromYawPitchRoll(cam_target, cam_distance, cam_yaw, cam_pitch, 0, 2)
    proj_matrix = p.computeProjectionMatrixFOV(fov=60, aspect=1.0, nearVal=0.1, farVal=100.0)
    return view_matrix, proj_matrix

def capture_frame():
    global frame_count
    view_matrix, proj_matrix = get_camera()
    img = p.getCameraImage(640, 480, viewMatrix=view_matrix, projectionMatrix=proj_matrix)
    rgb_array = img[2]
    frame_path = os.path.join(frame_dir, f"frame_{frame_count:04d}.png")
    imageio.imwrite(frame_path, rgb_array)
    frame_paths.append(frame_path)
    frame_count += 1

# Joint damping for better IK stability
num_joints = p.getNumJoints(robot_id)
damping = [0.1] * num_joints

# Main loop
try:
    for idx, point in enumerate(path_points):
        # Compute IK with damping
        joint_positions = p.calculateInverseKinematics(robot_id, ee_link_index, point, jointDamping=damping)

        # Smooth move: 200 steps
        for _ in range(200):
            for j in range(num_joints):
                p.setJointMotorControl2(robot_id, j, p.POSITION_CONTROL,
                                        targetPosition=joint_positions[j], force=200)
            p.stepSimulation()
            time.sleep(1. / 240.)
            capture_frame()

        # Pause
        for _ in range(int(pause_duration / (1. / 240.))):
            p.stepSimulation()
            time.sleep(1. / 240.)
            capture_frame()

except KeyboardInterrupt:
    print("Simulation interrupted.")

# Save GIF
gif_path = "arm_motion.gif"
with imageio.get_writer(gif_path, mode='I', duration=1./30) as writer:
    for fpath in frame_paths:
        image = imageio.imread(fpath)
        writer.append_data(image)

print(f"\n✅ GIF saved as {gif_path}")

