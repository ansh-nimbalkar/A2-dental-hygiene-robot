"""Test YOLO bowl detection using your Windows laptop's built-in camera.

No ROS, USB passthrough, depth camera or robot required.
Example: py webcam_test.py --camera 0 --model yolo11n.pt
Close any Windows Camera/Teams/Zoom apps using the camera first.
Press Q to quit; S to save a screenshot.
"""
import argparse
import sys
import time
from pathlib import Path

import cv2

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from basket_yolo_camera.detector import BasketDetector, draw_result


def open_camera(index):
    if sys.platform == 'win32':
        for backend in (cv2.CAP_DSHOW, cv2.CAP_MSMF, cv2.CAP_ANY):
            cap = cv2.VideoCapture(index, backend)
            if cap.isOpened():
                return cap
            cap.release()
    else:
        cap = cv2.VideoCapture(index)
        if cap.isOpened():
            return cap
        cap.release()
    raise RuntimeError(f'Unable to open camera index {index}. Try --camera 1.')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--camera', type=int, default=0)
    parser.add_argument('--model', default='yolo11n.pt')
    parser.add_argument('--target-classes', default='bowl,basket')
    parser.add_argument('--confidence', type=float, default=0.25)
    parser.add_argument('--image-size', type=int, default=640)
    args = parser.parse_args()
    detector = BasketDetector(model_path=args.model,
                              target_classes=args.target_classes,
                              confidence=args.confidence, image_size=args.image_size)
    cap = open_camera(args.camera)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    print('Camera open. Hold the bowl inside the frame. Q = quit; S = screenshot.')
    last_log = 0.0
    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                print('Camera read failed. Check privacy permissions or other camera apps.')
                break
            hit = detector.detect(frame)
            annotated = draw_result(frame, hit)
            now = time.monotonic()
            if now - last_log > 2.0:
                print(f'DETECTED: {bool(hit)}' +
                      (f' | class={hit.label} conf={hit.confidence:.2f}' if hit else ''))
                last_log = now
            cv2.imshow('YOLO Basket - laptop webcam (Q exit, S save)', annotated)
            key = cv2.waitKey(1) & 0xFF
            if key == ord('q') or key == 27:
                break
            if key == ord('s'):
                path = Path('basket_webcam_snapshot.jpg').resolve()
                cv2.imwrite(str(path), annotated)
                print(f'Saved: {path}')
    finally:
        cap.release()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
