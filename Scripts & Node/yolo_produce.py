import cv2
import numpy as np
from ultralytics import YOLO

FRUITS = {
    "apple", "banana", "tomato", "orange", "strawberry", "pear", "peach",
    "mango", "grape", "pineapple", "watermelon", "kiwi", "plum", "cherry",
    "blueberry", "raspberry", "melon", "cantaloup", "pomegranate", "fig", "avocado",
}

model = YOLO("fruit_vegetable_yolov8m.pt")


def classify_ripeness(bgr_crop):
    hsv = cv2.cvtColor(bgr_crop, cv2.COLOR_BGR2HSV)
    green = cv2.inRange(hsv, (28, 45, 40), (85, 255, 255))
    ripe_y = cv2.inRange(hsv, (15, 60, 50), (27, 255, 255))
    ripe_r1 = cv2.inRange(hsv, (0, 70, 50), (14, 255, 255))
    ripe_r2 = cv2.inRange(hsv, (165, 70, 50), (180, 255, 255))
    ripe = cv2.bitwise_or(ripe_y, cv2.bitwise_or(ripe_r1, ripe_r2))
    return "Young" if np.count_nonzero(green) > np.count_nonzero(ripe) else "Ripe"


def detect_produce(frame, conf=0.25):
    results = model.predict(frame, conf=conf, iou=0.45, agnostic_nms=True, verbose=False)[0]
    detections = []
    for box in results.boxes:
        x1, y1, x2, y2 = map(int, box.xyxy[0].tolist())
        if (x2 - x1) * (y2 - y1) < 900:
            continue
        cls_name = model.names[int(box.cls[0])].lower().replace("_", " ")
        crop = frame[max(0, y1):y2, max(0, x1):x2]
        if crop.size == 0:
            continue
        ripeness = classify_ripeness(crop)
        category = "Fruit" if any(f in cls_name for f in FRUITS) else "Veggie"
        detections.append({
            "item": cls_name,
            "bin": f"{ripeness} {category}",
            "center_px": ((x1 + x2) // 2, (y1 + y2) // 2),
            "bbox": (x1, y1, x2, y2),
            "conf": float(box.conf[0]),
        })
    return detections


if __name__ == "__main__":
    cap = cv2.VideoCapture("http://192.168.1.101:8080/video")
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        frame = cv2.resize(frame, (640, 480))
        for d in detect_produce(frame):
            x1, y1, x2, y2 = d["bbox"]
            cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
            cv2.putText(frame, f"{d['item']} -> {d['bin']} ({d['conf']:.2f})", (x1, max(15, y1 - 6)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
        cv2.imshow("YOLO Produce Test", frame)
        if cv2.waitKey(1) & 0xFF == ord("q"):
            break
    cap.release()
    cv2.destroyAllWindows()