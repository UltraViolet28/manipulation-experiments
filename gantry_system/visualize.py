import pybullet as p
import pybullet_data
import time
import math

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
            maxVelocity=0.5
        )
    
    # Control the cam_base joint (Y-axis movement)
    if cam_base_joint_index is not None:
        p.setJointMotorControl2(
            bodyIndex=robotId,
            jointIndex=cam_base_joint_index,
            controlMode=p.POSITION_CONTROL,
            targetPosition=y_target,
            force=50,
            maxVelocity=0.3
        )
    
    # Step simulation
    p.stepSimulation()
    time.sleep(1./240.)  # 240 Hz

# Disconnect
p.disconnect()
