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

# --- Add ground ---
plane_id = p.loadURDF("plane.urdf")

# --- Load your gantry robot ---
robot_id = p.loadURDF("gantry.urdf", [0, 0, 0])

# --- Add a table below the robot ---
table_length = 1.7
table_width = 0.9
table_height = 0.05
table_z = 0.15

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

# --- Load texture ---
texture_path = "one_piece.png"
if os.path.exists(texture_path):
    texture_id = p.loadTexture(texture_path)
    p.changeVisualShape(table_body, -1, textureUniqueId=texture_id)

# --- Find gantry joints ---
num_joints = p.getNumJoints(robot_id)
x_rail_joint = None
cam_base_joint = None

for i in range(num_joints):
    joint_info = p.getJointInfo(robot_id, i)
    joint_name = joint_info[1].decode('utf-8')
    
    if joint_name == "x_rail_joint":
        x_rail_joint = i
    elif joint_name == "cam_base_joint":
        cam_base_joint = i

print(f"X-rail joint: {x_rail_joint}, Cam base joint: {cam_base_joint}")

# --- Scanning Parameters ---
x_rail_min, x_rail_max = -2.5, 0.0
cam_base_min, cam_base_max = -1.5, 0.0

# --- Create 5 sample points for each axis ---
x_rail_points = np.linspace(x_rail_min, x_rail_max, num=5)
cam_base_points = np.linspace(cam_base_min, cam_base_max, num=5)

print(f"X-rail sample points: {x_rail_points}")
print(f"Camera base sample points: {cam_base_points}")

# --- Camera Parameters ---
img_width, img_height = 320, 240
fps = 20
output_file = "raster_scan_output.avi"

# --- Set up video writer ---
fourcc = cv2.VideoWriter_fourcc(*'XVID')
video_writer = cv2.VideoWriter(output_file, fourcc, fps, (img_width, img_height))

# --- Scanning State Variables ---
x_rail_index = 0
cam_base_index = 0
direction = 1  # 1 = forward (0 to 4), -1 = backward (4 to 0)
scan_state = "moving_x"  # "moving_x", "pausing_x", or "moving_cam"
movement_tolerance = 0.05
pause_duration = 2.0  # Pause time at each x_rail sampling point (seconds)
pause_start_time = None

# Initialize targets
x_rail_target = x_rail_points[x_rail_index]
cam_base_target = cam_base_points[cam_base_index]

try:
    while True:
        # Get current joint positions
        x_rail_current = p.getJointState(robot_id, x_rail_joint)[0] if x_rail_joint else 0
        cam_base_current = p.getJointState(robot_id, cam_base_joint)[0] if cam_base_joint else 0
        
        # Check if we've reached target positions
        x_rail_reached = abs(x_rail_current - x_rail_target) < movement_tolerance
        cam_base_reached = abs(cam_base_current - cam_base_target) < movement_tolerance
        
        current_time = time.time()
        
        # State machine for raster scanning with pausing
        if scan_state == "moving_x" and x_rail_reached:
            # X-rail reached target, start pausing
            scan_state = "pausing_x"
            pause_start_time = current_time
            print(f"X-rail reached point {x_rail_index}: {x_rail_target:.3f}, pausing...")
            
        elif scan_state == "pausing_x":
            # Check if pause duration is complete
            if current_time - pause_start_time >= pause_duration:
                # Pause complete, determine next move
                x_rail_index += direction
                
                # Check if we've reached the end of x_rail points
                if direction == 1 and x_rail_index >= len(x_rail_points):
                    # Reached end going forward, move camera base
                    cam_base_index += 1
                    if cam_base_index >= len(cam_base_points):
                        print("Raster scan completed!")
                        break
                    
                    cam_base_target = cam_base_points[cam_base_index]
                    direction = -1  # Reverse direction for next x_rail sweep
                    x_rail_index = len(x_rail_points) - 1  # Start from last point
                    scan_state = "moving_cam"
                    print(f"Moving camera base to point {cam_base_index}: {cam_base_target:.3f}")
                    
                elif direction == -1 and x_rail_index < 0:
                    # Reached end going backward, move camera base
                    cam_base_index += 1
                    if cam_base_index >= len(cam_base_points):
                        print("Raster scan completed!")
                        break
                    
                    cam_base_target = cam_base_points[cam_base_index]
                    direction = 1  # Reverse direction for next x_rail sweep
                    x_rail_index = 0  # Start from first point
                    scan_state = "moving_cam"
                    print(f"Moving camera base to point {cam_base_index}: {cam_base_target:.3f}")
                    
                else:
                    # Continue moving along x_rail to next point
                    x_rail_target = x_rail_points[x_rail_index]
                    scan_state = "moving_x"
                    print(f"Moving X-rail to point {x_rail_index}: {x_rail_target:.3f}")
            
        elif scan_state == "moving_cam" and cam_base_reached:
            # Camera base reached target, resume X-rail movement
            scan_state = "moving_x"
            x_rail_target = x_rail_points[x_rail_index]
            print(f"Camera positioned, resuming X-rail movement to: {x_rail_target:.3f}")
        
        # Control joints - only move the active axis
        if scan_state == "moving_x" or scan_state == "pausing_x":
            if x_rail_joint is not None:
                p.setJointMotorControl2(robot_id, x_rail_joint, p.POSITION_CONTROL,
                                      targetPosition=x_rail_target, force=100, maxVelocity=2.8)
            # Hold camera base position during x-rail movement/pausing
            if cam_base_joint is not None:
                p.setJointMotorControl2(robot_id, cam_base_joint, p.POSITION_CONTROL,
                                      targetPosition=cam_base_target, force=50, maxVelocity=2.5)
                
        elif scan_state == "moving_cam":
            # Hold x-rail position during camera base movement
            if x_rail_joint is not None:
                p.setJointMotorControl2(robot_id, x_rail_joint, p.POSITION_CONTROL,
                                      targetPosition=x_rail_target, force=100, maxVelocity=2.8)
            if cam_base_joint is not None:
                p.setJointMotorControl2(robot_id, cam_base_joint, p.POSITION_CONTROL,
                                      targetPosition=cam_base_target, force=50, maxVelocity=2.5)
        
        # Step simulation
        p.stepSimulation()
        
        # --- Camera capture ---
        link_state = p.getLinkState(robot_id, 5)  # Camera link
        cam_pos = link_state[0]
        
        view_matrix = p.computeViewMatrix(
            cameraEyePosition=[cam_pos[0], cam_pos[1], cam_pos[2]],
            cameraTargetPosition=[cam_pos[0], cam_pos[1], cam_pos[2] - 0.5],
            cameraUpVector=[1, 0, 0]
        )
        
        proj_matrix = p.computeProjectionMatrixFOV(fov=60, aspect=1.0, nearVal=0.1, farVal=10)
        
        width, height, rgb_img, _, _ = p.getCameraImage(
            width=img_width, height=img_height,
            viewMatrix=view_matrix,
            projectionMatrix=proj_matrix,
            renderer=p.ER_BULLET_HARDWARE_OPENGL
        )
        
        # Convert and display
        rgb_array = np.reshape(rgb_img, (height, width, 4))[:, :, :3].astype(np.uint8)
        bgr_array = cv2.cvtColor(rgb_array, cv2.COLOR_RGB2BGR)
        
        cv2.imshow("Raster Scan Camera", bgr_array)
        video_writer.write(bgr_array)
        
        if cv2.waitKey(1) == 27:  # ESC key
            break

        time.sleep(1./240.)
        

except KeyboardInterrupt:
    pass

print(f"Video saved to: {os.path.abspath(output_file)}")
video_writer.release()
cv2.destroyAllWindows()
p.disconnect()
