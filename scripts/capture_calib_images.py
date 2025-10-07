import cv2
import os

cam = cv2.VideoCapture(0)
save_dir = "calib_images"
os.makedirs(save_dir, exist_ok=True)

count = 0
while True:
    ret, frame = cam.read()
    if not ret:
        break

    cv2.imshow("Press SPACE to capture", frame)
    key = cv2.waitKey(1)

    if key == 32:  # SPACE
        cv2.imwrite(f"{save_dir}/img_{count:02d}.jpg", frame)
        print(f"Captured image {count}")
        count += 1
    elif key == 27:  # ESC
        break

cam.release()
cv2.destroyAllWindows()
