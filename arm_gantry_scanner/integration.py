import pybullet as p
import pybullet_data
import time

# Connect to PyBullet with GUI
p.connect(p.GUI)
p.setAdditionalSearchPath(pybullet_data.getDataPath())

# Load your arm URDF (update with your actual path)
robot_arm_id = p.loadURDF("./roarm_ws_em1/src/roarm/urdf/roarm_gantry.urdf", useFixedBase=True)

# Get the number of joints in the arm
num_joints = p.getNumJoints(robot_arm_id)
print("Number of joints:", num_joints)

# Define target positions for each joint (radians)
# You have 4 joints: base_to_L1, L1_to_L2, L2_to_L3, L3_to_L4
target_positions = [0.5, 0.3, -0.5, 0.2]  # Example values: adjust for your needs

# Move the joints in a loop
while(True):
    for joint_index, position in enumerate(target_positions):
        p.setJointMotorControl2(bodyUniqueId=robot_arm_id,
                                jointIndex=joint_index,
                                controlMode=p.POSITION_CONTROL,
                                targetPosition=position)
    p.stepSimulation()
    time.sleep(0.01)  # Slow down so you can watch movement

# Optionally, disconnect after running
# p.disconnect()


