import cv2
from ultralytics import YOLO

model = YOLO('yolov8n.pt')

url = "http://192.168.88.116:81/stream"

cap = cv2.VideoCapture(url)
cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

# Resizable full screen window
cv2.namedWindow("Robo Dog Vision - YOLOv8", cv2.WINDOW_NORMAL)
cv2.resizeWindow("Robo Dog Vision - YOLOv8", 1280, 720)

frame_count = 0

while True:
    success, img = cap.read()
    if not success:
        print("Failed to receive frame. Exiting...")
        break

    frame_count += 1
    if frame_count % 3 != 0:
        continue

    # Change this if image is still rotated wrong
    img = cv2.rotate(img, cv2.ROTATE_90_COUNTERCLOCKWISE)

    # Resize to fill window
    img = cv2.resize(img, (1280, 720))

    results = model(img, verbose=False)

    for box in results[0].boxes:
        x1, y1, x2, y2 = map(int, box.xyxy[0])
        confidence = float(box.conf[0])
        cls = int(box.cls[0])
        className = model.names[cls]

        if confidence > 0.40:
            if className == 'person':
                print(f"PERSON DETECTED! Confidence: {confidence*100:.2f}%")
                # TODO: send stop signal to Robo Dog here
                cv2.rectangle(img, (x1, y1), (x2, y2), (0, 0, 255), 3)
                cv2.putText(img, f"PERSON {confidence*100:.1f}%",
                           (x1+5, y1+25), cv2.FONT_HERSHEY_COMPLEX, 0.7, (0, 0, 255), 2)
            else:
                cv2.rectangle(img, (x1, y1), (x2, y2), (0, 255, 0), 2)
                cv2.putText(img, f"{className.upper()} {confidence*100:.1f}%",
                           (x1+5, y1+25), cv2.FONT_HERSHEY_COMPLEX, 0.6, (0, 255, 0), 1)

    cv2.imshow("Robo Dog Vision - YOLOv8", img)

    if cv2.waitKey(1) == 27:
        break

cap.release()
cv2.destroyAllWindows()