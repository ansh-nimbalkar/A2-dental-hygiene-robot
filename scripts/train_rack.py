#!/usr/bin/env python3
"""Disposable rack dataset helper: capture, label, prepare, train (see docs/tool_return.md)."""
import argparse
import json
from pathlib import Path

NAMES = ['screw_xmin_ymin', 'screw_xmax_ymin', 'screw_xmax_ymax', 'screw_xmin_ymax', 'entrance']


def capture(args):
    import time
    import cv2
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image, CameraInfo
    from cv_bridge import CvBridge
    rclpy.init(); node = rclpy.create_node('rack_dataset_capture')
    bridge = CvBridge(); latest = {}; output = args.directory / 'raw'
    output.mkdir(parents=True, exist_ok=True)
    # New group per capture run: validation can hold out an entire camera session.
    group = time.strftime('%Y%m%d_%H%M%S')
    subscriptions = [node.create_subscription(Image, '/camera/camera/color/image_raw',
                      lambda m: latest.update(rgb=m), qos_profile_sensor_data),
                     node.create_subscription(CameraInfo, '/camera/camera/color/camera_info',
                      lambda m: latest.update(info=m), qos_profile_sensor_data)]
    print('Manual camera positioning only. SPACE saves; Q exits. Change rack yaw/view/lighting between captures.')
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.02)
            if 'rgb' not in latest: continue
            image = bridge.imgmsg_to_cv2(latest['rgb'], 'bgr8'); cv2.imshow('Rack capture', image)
            key = cv2.waitKey(1) & 255
            if key == ord('q'): break
            if key == 32:
                m = latest['rgb']; stem = f'{group}_{m.header.stamp.sec}_{m.header.stamp.nanosec}'
                cv2.imwrite(str(output / (stem + '.jpg')), image)
                info = latest.get('info')
                (output / (stem + '.json')).write_text(json.dumps(dict(group=group, frame=m.header.frame_id,
                    k=list(info.k) if info else [], d=list(info.d) if info else [])))
                print('Saved', stem)
    finally:
        cv2.destroyAllWindows(); node.destroy_node(); rclpy.shutdown()


def label(args):
    import cv2
    labels = args.directory / 'labels'; labels.mkdir(parents=True, exist_ok=True)
    print('Click bbox top-left, bottom-right, then keypoints 0,1,2,3,4 in CAD order.')
    print('Right-click = invisible keypoint. ENTER saves; R resets; B saves empty/negative; Q exits.')
    for path in sorted((args.directory / 'raw').glob('*.jpg')):
        target = labels / (path.stem + '.txt')
        if target.exists(): continue
        original = cv2.imread(str(path)); points = []
        def click(event, x, y, flags, param):
            if event == cv2.EVENT_LBUTTONDOWN and len(points) < 7: points.append((x, y, 2))
            if event == cv2.EVENT_RBUTTONDOWN and 2 <= len(points) < 7: points.append((0, 0, 0))
        cv2.namedWindow('Rack labels'); cv2.setMouseCallback('Rack labels', click)
        while True:
            view = original.copy()
            for i, (x, y, visible) in enumerate(points):
                if visible:
                    cv2.circle(view, (x, y), 4, (0, 255, 0), 2)
                    cv2.putText(view, 'box' if i < 2 else str(i - 2), (x + 6, y), 0, .6, (0, 200, 255), 2)
            prompt = 'bbox TL / BR' if len(points) < 2 else (NAMES[len(points) - 2] if len(points) < 7 else 'ENTER to save')
            cv2.putText(view, prompt, (10, 25), 0, .6, (0, 255, 255), 2)
            cv2.imshow('Rack labels', view); key = cv2.waitKey(30) & 255
            if key == ord('q'): cv2.destroyAllWindows(); return
            if key == ord('r'): points.clear()
            if key == ord('b'): target.write_text(''); break
            if key in (10, 13) and len(points) == 7:
                h, w = original.shape[:2]; x0, y0, _ = points[0]; x1, y1, _ = points[1]
                if x1 <= x0 or y1 <= y0: print('Invalid box; R resets'); continue
                row = [0, (x0 + x1) / (2*w), (y0 + y1) / (2*h), (x1 - x0) / w, (y1 - y0) / h]
                for x, y, v in points[2:]: row += [x/w, y/h, v]
                target.write_text(' '.join(str(v) for v in row) + '\n'); break
    cv2.destroyAllWindows()


def prepare(args):
    import random
    import shutil
    import yaml
    paths = sorted(p for p in (args.directory / 'raw').glob('*.jpg')
                   if (args.directory / 'labels' / (p.stem + '.txt')).exists())
    groups = sorted({json.loads(p.with_suffix('.json').read_text())['group'] for p in paths})
    if len(groups) < 2: raise SystemExit('Capture at least two separate sessions for an independent validation split.')
    random.Random(4231).shuffle(groups); val = set(groups[:max(1, len(groups)//5)])
    destination = args.directory / 'dataset'
    if destination.exists(): raise SystemExit('dataset already exists; use a new directory or remove the generated dataset explicitly.')
    for path in paths:
        split = 'val' if json.loads(path.with_suffix('.json').read_text())['group'] in val else 'train'
        for kind, source in [('images', path), ('labels', args.directory/'labels'/(path.stem+'.txt'))]:
            out = destination/kind/split/source.name; out.parent.mkdir(parents=True, exist_ok=True); shutil.copy2(source, out)
    (args.directory/'dataset.yaml').write_text(yaml.safe_dump(dict(path=str(destination.resolve()),
        train='images/train', val='images/val', names={0:'rack'}, kpt_shape=[5,3])))
    print(f'{len(paths)} labelled images; validation sessions: {sorted(val)}')


def train(args):
    from ultralytics import YOLO
    model = YOLO('yolov8n-pose.pt')
    model.train(data=str(args.directory/'dataset.yaml'), epochs=args.epochs, imgsz=640,
                device=args.device, project=str(args.directory/'runs'), name='rack', exist_ok=False,
                fliplr=0., flipud=0., mosaic=0., batch=8, workers=2)
    best = YOLO(str(Path(model.trainer.save_dir)/'weights/best.pt'))
    print('Runtime model:', best.export(format='onnx', imgsz=640, opset=12, dynamic=False, simplify=True, nms=False))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('command', choices=['capture', 'label', 'prepare', 'train'])
    parser.add_argument('--directory', type=Path, required=True)
    parser.add_argument('--epochs', type=int, default=100)
    parser.add_argument('--device', default='0', help='Training GPU index, or cpu')
    args = parser.parse_args(); globals()[args.command](args)


if __name__ == '__main__': main()
