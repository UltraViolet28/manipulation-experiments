# Given a video display its first frame as image in matplotlib
import matplotlib.pyplot as plt
import numpy as np  
import cv2
from PIL import Image

def display_image_from_video(video_path):
    # Open the video file
    cap = cv2.VideoCapture(video_path)
    
    if not cap.isOpened():
        print("Error: Could not open video.")
        return
    
    # Read the first frame
    ret, frame = cap.read()
    
    if not ret:
        print("Error: Could not read frame.")
        return
    
    # Convert BGR (OpenCV format) to RGB (Matplotlib format)
    frame_rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
    
    # Convert to PIL Image for consistency with other image handling
    image = Image.fromarray(frame_rgb)
    
    # Display the image using matplotlib
    plt.imshow(image)
    plt.axis('off')  # Hide axes
    plt.show()
    
    # Release the video capture object
    cap.release()
    
# Example usage
video_path = '/home/awiros-tech/colcon_ws/robotic_arm/tracked_output.mp4'  # Replace with your video file
display_image_from_video(video_path)    

