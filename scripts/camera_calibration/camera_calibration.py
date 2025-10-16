import cv2
import numpy as np
import glob

# Checkerboard dimensions (number of inner corners)
CHECKERBOARD = (9, 6)
square_size = 16  # mm

# 3D points in real world space
objp = np.zeros((CHECKERBOARD[0]*CHECKERBOARD[1], 3), np.float32)
objp[:, :2] = np.mgrid[0:CHECKERBOARD[0], 0:CHECKERBOARD[1]].T.reshape(-1, 2)
objp *= square_size

objpoints = []  # 3D points
imgpoints = []  # 2D points
img_shape = None

# Subpixel corner refinement criteria
criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)

images = glob.glob('webcam_calib_images/*.jpg')

print("Processing images...")
for fname in images:
    print(f"Reading frame of {fname}..")
    img = cv2.imread(fname)
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    # gray = img[:, :, 2]
    print("Looking for chessboard corners")
    ret, corners = cv2.findChessboardCorners(gray, CHECKERBOARD, None)
    print(f"Ret: {ret}")

    if ret:
        # Refine corner locations to subpixel accuracy
        corners_refined = cv2.cornerSubPix(gray, corners, (11,11), (-1,-1), criteria)

        objpoints.append(objp.copy())
        imgpoints.append(corners_refined)
        img_shape = gray.shape[::-1]
        cv2.drawChessboardCorners(img, CHECKERBOARD, corners, ret)
        cv2.imshow('img', img)
        cv2.waitKey(10)

cv2.destroyAllWindows()

if len(objpoints) == 0:
    print("No valid chessboard detections. Exiting.")
    exit(1)

# Calibrate
print("Running calibration...")
ret, K, dist, rvecs, tvecs = cv2.calibrateCamera(objpoints, imgpoints, gray.shape[::-1], None, None)

print("Camera matrix:\n", K)
print("Distortion coefficients:\n", dist)

# === Calculate total reprojection error ===
total_error = 0
total_points = 0
errors = []

for i in range(len(objpoints)):
    imgpoints2, _ = cv2.projectPoints(objpoints[i], rvecs[i], tvecs[i], K, dist)
    error = cv2.norm(imgpoints[i], imgpoints2, cv2.NORM_L2)
    errors.append(error)
    total_error += error**2
    total_points += len(objpoints[i])

mean_error = np.sqrt(total_error / total_points)
print(f"Mean reprojection error: {mean_error:.4f} pixels")

# print individual frame errors
for i, err in enumerate(errors):
    print(f"Frame {i+1:02d}: error = {err:.4f} px")

# Save to file
save_choice = input("Save calibration to file? [y/n]: ").strip().lower()
if save_choice == "y":
    np.savez("camera_calibration.npz", K=K, dist=dist)
    print("Calibration saved to 'camera_calibration.npz'")
else:
    print("Calibration not saved.")

