"""Run YOLO on sample photos and save actual YOLO prediction overlays.

No ROS or webcam needed. Photos with no detection are marked NOT DETECTED.
"""
import argparse
import sys
from pathlib import Path

import cv2

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from basket_yolo_camera.detector import BasketDetector, draw_result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--images', default=str(Path(__file__).resolve().parents[1] / 'examples'))
    parser.add_argument('--model', default='yolo11n.pt')
    parser.add_argument('--target-classes', default='bowl,basket')
    parser.add_argument('--confidence', type=float, default=0.25)
    args = parser.parse_args()
    detector = BasketDetector(args.model, args.target_classes, args.confidence)
    out_dir = Path('yolo_results')
    out_dir.mkdir(exist_ok=True)
    images_path = Path(args.images)
    if images_path.is_dir():
        files = sorted([p for p in images_path.iterdir() if p.suffix.lower() in {'.jpg', '.jpeg', '.png'}])
    else:
        files = [images_path]
    if not files:
        raise RuntimeError(f'No images found at {images_path}')
    count = 0
    for path in files:
        frame = cv2.imread(str(path))
        if frame is None:
            print(f'SKIP: failed to read {path}')
            continue
        hit = detector.detect(frame)
        cv2.imwrite(str(out_dir / (path.stem + '_yolo.jpg')), draw_result(frame, hit))
        print(f'{path.name}: ' +
              (f'DETECTED {hit.label} ({hit.confidence:.2f})' if hit else 'NOT DETECTED'))
        count += int(hit is not None)
    print(f'Found target class in {count} of {len(files)} images. Output: {out_dir.resolve()}')


if __name__ == '__main__':
    main()
