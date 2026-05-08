import pybullet as p
import pybullet_data
import time

# Connect to GUI
p.connect(p.GUI)
p.setAdditionalSearchPath(pybullet_data.getDataPath())

# Load environment
p.setGravity(0, 0, -9.81)
plane_id = p.loadURDF("plane.urdf")

# Load a robotic arm - KUKA iiwa
robot_id = p.loadURDF("kuka_iiwa/model.urdf", useFixedBase=True)

# Number of joints
num_joints = p.getNumJoints(robot_id)
print(f"Robot has {num_joints} joints.")

# Reset joints to initial positions
for joint_index in range(num_joints):
    p.resetJointState(robot_id, joint_index, targetValue=0)

# Simulate joint motion (move sinusoidally)
t = 0
while True:
    for joint_index in range(num_joints):
        angle = 0.5 * p.sin(0.5 * t + joint_index)
        p.setJointMotorControl2(
            bodyUniqueId=robot_id,
            jointIndex=joint_index,
            controlMode=p.POSITION_CONTROL,
            targetPosition=angle,
            force=5
        )
    p.stepSimulation()
    time.sleep(1./240.)
    t += 0.01

