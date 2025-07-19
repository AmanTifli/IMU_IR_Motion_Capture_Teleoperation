import numpy as np
import cv2

# Load calibration
data = np.load("camera_calibration.npz")
K = data["K"]
dist = data["dist"]

# Convert to OpenCV format
fs = cv2.FileStorage("camera_calibration_opencv.yaml", cv2.FILE_STORAGE_WRITE)
fs.write("camera_matrix", K)
fs.write("distortion_coefficients", dist)
fs.release()

print("Saved OpenCV YAML as camera_calibration_opencv.yaml")
