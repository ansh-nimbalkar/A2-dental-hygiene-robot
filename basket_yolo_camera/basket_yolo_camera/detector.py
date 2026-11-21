"""Pure-Python YOLO wrapper shared by ROS 2 and Windows webcam test.

It detects image objects only. It does not estimate 3D coordinates, call a
robot controller, or infer that a detected bowl is safe for object placement.
"""
from dataclasses import dataclass
from typing import Optional, Tuple

import cv2


@dataclass(frozen=True)
class BasketHit:
    label: str
    confidence: float
    bbox: Tuple[int, int, int, int]  # image pixels, for drawing only


class BasketDetector:
    def __init__(self, model_path='yolo11n.pt', target_classes='bowl,basket',
                 confidence=0.25, image_size=640, min_area_fraction=0.012):
        # Import here so importing the module itself doesn't require ultralytics.
        from ultralytics import YOLO
        self.model = YOLO(str(model_path))
        self.targets = {x.strip().lower() for x in str(target_classes).split(',') if x.strip()}
        if not self.targets:
            raise ValueError('target_classes must have at least one class (e.g. bowl)')
        self.confidence = float(confidence)
        self.image_size = int(image_size)
        self.min_area_fraction = float(min_area_fraction)

    def detect(self, bgr_image):
        """Return best BasketHit or None; no robot coordinates are calculated."""
        if bgr_image is None or bgr_image.size == 0:
            raise ValueError('Empty camera image')
        height, width = bgr_image.shape[:2]
        result = self.model.predict(source=bgr_image, conf=self.confidence,
                                    imgsz=self.image_size, verbose=False)[0]
        best = None
        best_score = -1.0
        if result.boxes is None:
            return None
        for box in result.boxes:
            cls_id = int(box.cls.item())
            name = str(result.names[cls_id]).strip().lower()
            if name not in self.targets:
                continue
            confidence = float(box.conf.item())
            x1, y1, x2, y2 = (int(round(float(v))) for v in box.xyxy[0].tolist())
            x1, x2 = max(0, x1), min(width - 1, x2)
            y1, y2 = max(0, y1), min(height - 1, y2)
            area_fraction = max(0, x2 - x1) * max(0, y2 - y1) / float(width * height)
            if area_fraction < self.min_area_fraction:
                continue
            score = confidence * (area_fraction ** 0.25)
            if score > best_score:
                best_score = score
                best = BasketHit(name, confidence, (x1, y1, x2, y2))
        return best


def draw_result(frame, hit: Optional[BasketHit]):
    """Draw an annotated *copy* of the RGB camera frame."""
    output = frame.copy()
    h, w = output.shape[:2]
    scale = max(0.6, min(1.05, w / 850.0))
    thickness = max(1, round(w / 500.0))
    bar_h = max(35, int(52 * scale))
    cv2.rectangle(output, (0, 0), (w - 1, bar_h), (25, 25, 25), -1)
    if hit is None:
        text, color = 'BASKET: NOT DETECTED', (0, 165, 255)
    else:
        x1, y1, x2, y2 = hit.bbox
        cv2.rectangle(output, (x1, y1), (x2, y2), (0, 210, 0), thickness + 1)
        text, color = f'BASKET DETECTED | {hit.label} {hit.confidence:.2f}', (80, 235, 80)
    cv2.putText(output, text, (12, max(25, int(bar_h * 0.70))),
                cv2.FONT_HERSHEY_SIMPLEX, scale, color, thickness, cv2.LINE_AA)
    return output
