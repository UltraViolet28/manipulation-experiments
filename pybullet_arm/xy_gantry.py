import pybullet as p
import pybullet_data
import time
import os


p.connect(p.GUI)
p.setGravity(0, 0, -9.81)

# Improved physics settings for stability
p.setPhysicsEngineParameter(
    fixedTimeStep=1./240.,
    numSubSteps=1,
    enableConeFriction=False
)

p.setAdditionalSearchPath(pybullet_data.getDataPath())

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
    basePosition=[0.0, 0.0, 0.2]
)

# --- Load and apply custom texture ---
texture_path = "one_piece.png"  # Make sure this file exists in the same directory
if os.path.exists(texture_path):
    texture_id = p.loadTexture(texture_path)
    p.changeVisualShape(table_body, -1, textureUniqueId=texture_id)
else:
    print(f"[ERROR] Texture file not found: {texture_path}")

# Add ground plane
p.loadURDF("plane.urdf")

# Load gantry with FIXED BASE - this is the key fix!
gantry_id = p.loadURDF("gantry.urdf", [0, 0, 0], useFixedBase=True)


# Debug info
num_joints = p.getNumJoints(gantry_id)
print("Number of joints:", num_joints)
for i in range(num_joints):
    info = p.getJointInfo(gantry_id, i)
    print(f"Joint {i}: {info[1].decode('utf-8')}, Link: {info[12].decode('utf-8')}")

# Simulation loop
for step in range(1000):
    # Move joints smoothly
    x_pos = 0.3 * ((step % 400) / 400) - 0.15
    y_pos = 0.3 * (((step + 200) % 400) / 400) - 0.15
    
    # Use setJointMotorControl2 for smoother motion
    p.setJointMotorControl2(gantry_id, 0, p.POSITION_CONTROL, targetPosition=x_pos, force=50)
    p.setJointMotorControl2(gantry_id, 1, p.POSITION_CONTROL, targetPosition=y_pos, force=50)

    # Get platform pose
    link_state = p.getLinkState(gantry_id, 1)
    platform_pos = link_state[0]

    # Camera setup
    camera_height_offset = 0.2
    view = p.computeViewMatrix(
        cameraEyePosition=[platform_pos[0], platform_pos[1], platform_pos[2] + camera_height_offset],
        cameraTargetPosition=[platform_pos[0], platform_pos[1], platform_pos[2] - 0.5],
        cameraUpVector=[1, 0, 0]
    )
    proj = p.computeProjectionMatrixFOV(fov=60, aspect=1, nearVal=0.1, farVal=10)
    p.getCameraImage(320, 240, view, proj)

    p.stepSimulation()
    time.sleep(1./240)
