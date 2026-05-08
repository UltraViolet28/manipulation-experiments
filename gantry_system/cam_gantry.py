import pybullet as p
import pybullet_data
import time
import math
import os


# Connect to PyBullet GUI
physicsClient = p.connect(p.GUI)

# Set additional search path for URDF files
p.setAdditionalSearchPath(pybullet_data.getDataPath())

# Set gravity
p.setGravity(0, 0, -10)

# Load a plane as ground
planeId = p.loadURDF("plane.urdf")

# Load your URDF model
robotId = p.loadURDF("gantry.urdf", [0, 0, 0])

# Set camera position for better view
p.resetDebugVisualizerCamera(
    cameraDistance=4,
    cameraYaw=45,
    cameraPitch=-30,
    cameraTargetPosition=[0, 0, 0.5]
)

# --- Add a table (box) below the robot ---
table_length = 1.7
table_width = 0.9
table_height = 0.05
table_z = 0.15  # height of top surface of the table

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


# Find both joint indices
num_joints = p.getNumJoints(robotId)
x_rail_joint_index = None
cam_base_joint_index = None

print("Joint Information:")
for i in range(num_joints):
    joint_info = p.getJointInfo(robotId, i)
    joint_name = joint_info[1].decode('utf-8')
    joint_type = joint_info[2]
    print(f"Joint {i}: {joint_name}, Type: {joint_type}")
    
    if joint_name == "x_rail_joint":
        x_rail_joint_index = i
        print(f"Found X-rail joint at index: {i}")
    elif joint_name == "cam_base_joint":
        cam_base_joint_index = i
        print(f"Found cam_base joint at index: {i}")

# Check if joints were found
if x_rail_joint_index is None:
    print("Warning: x_rail_joint not found!")
if cam_base_joint_index is None:
    print("Warning: cam_base_joint not found!")

# Add debug parameter sliders for both axes
x_pos_slider = p.addUserDebugParameter("X-Rail Position", -2.5, 0.0, -1.25)
y_pos_slider = p.addUserDebugParameter("Y-Axis Position", -1.5, 0.0, 0.0)

# Run simulation loop with both axes movement
while True:
    # Get user input from debug sliders
    x_manual_pos = p.readUserDebugParameter(x_pos_slider)
    y_manual_pos = p.readUserDebugParameter(y_pos_slider)
    
    # Calculate target positions based on mode
    # Manual mode: use slider values
    x_target = x_manual_pos
    y_target = y_manual_pos
    
    # Control the X-rail joint (X-axis movement)
    if x_rail_joint_index is not None:
        p.setJointMotorControl2(
            bodyIndex=robotId,
            jointIndex=x_rail_joint_index,
            controlMode=p.POSITION_CONTROL,
            targetPosition=x_target,
            force=100,
            maxVelocity=1.6
        )
    
    # Control the cam_base joint (Y-axis movement)
    if cam_base_joint_index is not None:
        p.setJointMotorControl2(
            bodyIndex=robotId,
            jointIndex=cam_base_joint_index,
            controlMode=p.POSITION_CONTROL,
            targetPosition=y_target,
            force=50,
            maxVelocity=1.0
        )
        
    # Get platform pose
    link_state = p.getLinkState(robotId, 5)
    platform_pos = link_state[0]

    # Camera setup - increased height offset to avoid seeing the camera_link
    camera_height_offset = 0.0 
    view = p.computeViewMatrix(
        cameraEyePosition=[platform_pos[0], platform_pos[1], platform_pos[2] + camera_height_offset],
        cameraTargetPosition=[platform_pos[0], platform_pos[1], platform_pos[2] - 0.5],
        cameraUpVector=[1, 0, 0]
    )
    proj = p.computeProjectionMatrixFOV(fov=60, aspect=1, nearVal=0.1, farVal=10)
    p.getCameraImage(320, 240, view, proj)

    # Step simulation
    p.stepSimulation()
    time.sleep(1./240.)  # 240 Hz


# Disconnect
p.disconnect()
