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
    import numpy as np
    labels = args.directory / 'labels'; labels.mkdir(parents=True, exist_ok=True)
    print('Click two opposite bbox corners (either order), then keypoints 0,1,2,3,4 in CAD order.')
    print('Right-click = invisible keypoint. ENTER saves; R resets; B saves empty/negative; Q exits.')
    print('Tilted rack: P starts outline mode; click around its outer edges, then ENTER sets the enclosing box.')
    for path in sorted((args.directory / 'raw').glob('*.jpg')):
        target = labels / (path.stem + '.txt')
        if target.exists(): continue
        original = cv2.imread(str(path)); points = []; outline = []; outline_mode = False
        def click(event, x, y, flags, param):
            if outline_mode:
                if event == cv2.EVENT_LBUTTONDOWN: outline.append((x, y))
                elif event == cv2.EVENT_RBUTTONDOWN and outline: outline.pop()
                return
            if event == cv2.EVENT_LBUTTONDOWN and len(points) < 7:
                if len(points) == 1 and (x == points[0][0] or y == points[0][1]):
                    print('Choose the opposite box corner: it must differ in both X and Y.')
                    return
                points.append((x, y, 2))
            if event == cv2.EVENT_RBUTTONDOWN and 2 <= len(points) < 7: points.append((0, 0, 0))
        cv2.namedWindow('Rack labels'); cv2.setMouseCallback('Rack labels', click)
        while True:
            view = original.copy()
            if outline_mode:
                for x, y in outline: cv2.circle(view, (x, y), 4, (0, 200, 255), 2)
                if len(outline) >= 2:
                    cv2.polylines(view, [np.asarray(outline, dtype=np.int32)], True, (0, 200, 255), 2)
            if len(points) >= 2:
                x0, x1 = sorted((points[0][0], points[1][0]))
                y0, y1 = sorted((points[0][1], points[1][1]))
                cv2.rectangle(view, (x0, y0), (x1, y1), (0, 255, 0), 2)
            for i, (x, y, visible) in enumerate(points):
                if visible:
                    cv2.circle(view, (x, y), 4, (0, 255, 0), 2)
                    cv2.putText(view, ('box A' if i == 0 else 'box B') if i < 2 else str(i - 2), (x + 6, y), 0, .6, (0, 200, 255), 2)
            prompt = ('Click box corner A' if not points else 'Click opposite box corner B') if len(points) < 2 else (f'{len(points)-2}: {NAMES[len(points) - 2]}' if len(points) < 7 else 'ENTER to save')
            if outline_mode: prompt = 'OUTLINE: click outer edges; ENTER sets box; right-click undoes'
            elif len(points) < 2: prompt += ' | P: outline tilted rack'
            cv2.putText(view, prompt, (10, 25), 0, .6, (0, 255, 255), 2)
            cv2.imshow('Rack labels', view); key = cv2.waitKey(30) & 255
            if key == ord('q'): cv2.destroyAllWindows(); return
            if key == ord('r'): points.clear(); outline.clear(); outline_mode = False
            if key == ord('p'): points.clear(); outline.clear(); outline_mode = True
            if key == ord('b'): target.write_text(''); break
            if key in (10, 13) and outline_mode:
                if len(outline) < 3:
                    print('Click at least three outer outline points, including all rack overhangs.')
                    continue
                x0, y0 = np.min(outline, axis=0); x1, y1 = np.max(outline, axis=0)
                if x1 <= x0 or y1 <= y0:
                    print('Outline needs width and height; add another outer point.')
                    continue
                points.extend([(int(x0), int(y0), 2), (int(x1), int(y1), 2)])
                outline_mode = False
                continue
            if key in (10, 13) and len(points) == 7:
                h, w = original.shape[:2]
                x0, x1 = sorted((points[0][0], points[1][0]))
                y0, y1 = sorted((points[0][1], points[1][1]))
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
    import yaml
    from ultralytics import YOLO
    if args.keypoint_sigma is not None and not 0 < args.keypoint_sigma <= .2:
        raise SystemExit('--keypoint-sigma must be in (0, 0.2]')
    project = args.output or args.directory/'runs'
    project.mkdir(parents=True, exist_ok=True)
    data = yaml.safe_load((args.directory/'dataset.yaml').read_text())
    # The default 1/N = 0.2 for five landmarks is too permissive for docking.
    # A separate training YAML preserves the original prepared dataset/labels.
    if args.keypoint_sigma is not None:
        data['kpt_oks_sigmas'] = [args.keypoint_sigma]*5
    training_data = project/'precision_dataset.yaml'
    training_data.write_text(yaml.safe_dump(data))
    model = YOLO(str(args.model) if args.model else 'yolov8n-pose.pt')
    fine_tune = dict(optimizer='AdamW', lr0=.0001, warmup_epochs=1.) if args.model else {}
    model.train(data=str(training_data), epochs=args.epochs, imgsz=640,
                device=args.device, project=str(project), name='rack', exist_ok=False,
                fliplr=0., flipud=0., mosaic=0., batch=8, workers=2, **fine_tune)
    best = YOLO(str(Path(model.trainer.save_dir)/'weights/best.pt'))
    print('Runtime model:', best.export(format='onnx', imgsz=640, opset=12, dynamic=False, simplify=True, nms=False))


def verify(args):
    """Replay held-out RGB through runtime ONNX; camera poses are hypotheses only."""
    import hashlib
    import sys
    import tempfile
    import time
    import cv2
    import numpy as np
    import yaml
    root = Path(__file__).resolve().parents[1]
    sys.path.insert(0, str(root / 'src/dental_perception'))
    from dental_perception.rack_geometry import decode_pose_output, refine_entrance
    models = sorted((args.directory/'runs').glob('*/weights/best.onnx'), key=lambda p: p.stat().st_mtime)
    model = args.model or (models[-1] if models else None)
    if model is None: raise SystemExit('No best.onnx found; provide --model PATH')
    output = args.output or Path(tempfile.mkdtemp(prefix='dental-rack-verify-'))
    output.mkdir(parents=True, exist_ok=True)
    images = sorted((args.directory/'dataset/images/val').glob('*.jpg'))
    if not images: raise SystemExit('No held-out validation images found')
    cad = np.asarray(yaml.safe_load((root/'src/dental_description/config/rack.yaml').read_text())['keypoints_m'], float)
    cv2.setNumThreads(1)
    net = cv2.dnn.readNetFromONNX(str(model))
    counts = dict(positive_images=0, detected_positives=0, negative_images=0,
                  false_positive_images=0, four_visible_landmarks=0, rim_consistent_images=0)
    errors = [[] for _ in range(5)]; records = []; cards = []
    for path in images:
        image = cv2.imread(str(path)); h, w = image.shape[:2]; view = image.copy()
        label = args.directory/'dataset/labels/val'/path.with_suffix('.txt').name
        rows = [list(map(float, line.split())) for line in label.read_text().splitlines() if line.strip()]
        if len(rows) > 1: raise SystemExit('Verifier expects one rack per image')
        truth = np.asarray(rows[0][5:], float).reshape(5, 3) if rows else None
        if truth is not None:
            truth[:, :2] *= [w, h]; counts['positive_images'] += 1
            for i, (x, y, v) in enumerate(truth):
                if v: cv2.drawMarker(view, (round(x), round(y)), (0, 220, 0), cv2.MARKER_CROSS, 14, 2)
        else: counts['negative_images'] += 1
        rec = dict(image=str(path), expected_rack=bool(rows), detected=False)
        if truth is not None:
            try:
                info = json.loads((args.directory/'raw'/path.with_suffix('.json').name).read_text())
                camera_k = np.asarray(info['k'], float).reshape(3,3); camera_d = np.asarray(info['d'], float)
                visible = truth[:,2] > 0
                if visible.sum() < 4: raise ValueError('Fewer than four labelled landmarks')
                ok, label_rv, label_tv = cv2.solvePnP(cad[visible], truth[visible,:2], camera_k, camera_d, flags=cv2.SOLVEPNP_SQPNP)
                if not ok: raise ValueError('Label geometry solve failed')
                projected = cv2.projectPoints(cad[visible], label_rv, label_tv, camera_k, camera_d)[0].reshape(-1,2)
                rec['label_reprojection_rms_px'] = float(np.sqrt(np.mean(np.sum((projected-truth[visible,:2])**2,axis=1))))
            except (ValueError, cv2.error, OSError, KeyError) as error:
                rec['label_geometry_note'] = str(error)
        start = time.perf_counter()
        scale = min(640/w, 640/h)
        resized = cv2.resize(image, (round(w*scale), round(h*scale)))
        canvas = np.full((640, 640, 3), 114, np.uint8)
        x, y = (640-resized.shape[1])//2, (640-resized.shape[0])//2
        canvas[y:y+resized.shape[0], x:x+resized.shape[1]] = resized
        net.setInput(cv2.dnn.blobFromImage(canvas, 1/255., swapRB=True))
        try:
            raw = net.forward()
            pixels, scores, confidence = decode_pose_output(raw, 640, image.shape)
            rec.update(detected=True, confidence=confidence, visible_keypoints=int(np.sum(scores>=.5)))
            counts['detected_positives' if rows else 'false_positive_images'] += 1
            if rows and rec['visible_keypoints'] >= 4: counts['four_visible_landmarks'] += 1
            for i, (pixel, score) in enumerate(zip(pixels, scores)):
                if score < .5: continue
                point = tuple(np.rint(pixel).astype(int))
                cv2.circle(view, point, 5, (0, 150, 255), 2)
                cv2.putText(view, str(i), (point[0]+6, point[1]-6), 0, .6, (0, 150, 255), 2)
                if truth is not None and truth[i, 2] > 0:
                    err = float(np.linalg.norm(pixel-truth[i, :2])); errors[i].append(err)
                    rec.setdefault('landmark_errors_px', {})[str(i)] = err
            metadata = args.directory/'raw'/path.with_suffix('.json').name
            try:
                info = json.loads(metadata.read_text()); k = np.asarray(info['k'], float).reshape(3, 3); d = np.asarray(info['d'], float)
                good = scores >= .5
                if good.sum() < 4: raise ValueError('Need four identified landmarks for a pose hypothesis')
                ok, rv, tv = cv2.solvePnP(cad[good], pixels[good].astype(float), k, d, flags=cv2.SOLVEPNP_SQPNP)
                if not ok: raise ValueError('Camera-relative PnP did not converge')
                rotation = cv2.Rodrigues(rv)[0]
                if np.any((cad@rotation.T+tv.reshape(3))[:, 2] <= 0): raise ValueError('Pose is behind camera')
                projected = cv2.projectPoints(cad[good], rv, tv, k, d)[0].reshape(-1, 2)
                rec['pnp_reprojection_rms_px'] = float(np.sqrt(np.mean(np.sum((projected-pixels[good])**2, axis=1))))
                rec['camera_from_rack_translation_m'] = tv.reshape(3).tolist()
                rec['camera_from_rack_rotation_vector_rad'] = rv.reshape(3).tolist()
                camera_from_rack = np.eye(4); camera_from_rack[:3,:3] = rotation; camera_from_rack[:3,3] = tv.reshape(3)
                # Rack coordinates serve as a hypothetical base here. This is
                # geometric consistency, not measured robot/world localisation.
                _, rim_error = refine_entrance(image, np.eye(4), k, d, np.linalg.inv(camera_from_rack))
                rec['rim_fit_rms_mm'] = rim_error*1000; counts['rim_consistent_images'] += 1
                a = np.linspace(0, 2*np.pi, 100)
                ring = np.c_[.0275*np.cos(a), .0275*np.sin(a), np.full(len(a), .100)]
                drawn = cv2.projectPoints(ring, rv, tv, k, d)[0]
                cv2.polylines(view, [np.rint(drawn).astype(np.int32)], True, (255, 200, 0), 2)
            except (ValueError, cv2.error, OSError, KeyError) as error:
                rec['pose_or_rim_note'] = str(error)
        except (ValueError, cv2.error) as error:
            rec['detector_note'] = str(error)
        rec['processing_ms'] = (time.perf_counter()-start)*1000
        banner = ('DETECTED' if rec['detected'] else 'NO DETECTION') + (' | expected rack' if rows else ' | empty image')
        if 'landmark_errors_px' in rec:
            banner += f" | mean error {np.mean(list(rec['landmark_errors_px'].values())):.1f}px"
        cv2.rectangle(view, (0,0), (w,35), (20,20,20), -1)
        cv2.putText(view, banner, (8,24), 0, .6, (255,255,255), 1, cv2.LINE_AA)
        cv2.imwrite(str(output/path.name), view)
        thumb = cv2.resize(view, (480, round(h*480/w)))
        thumb = cv2.copyMakeBorder(thumb, 0, 25, 0, 0, cv2.BORDER_CONSTANT)
        cv2.putText(thumb, path.stem[-24:], (5,thumb.shape[0]-7), 0, .4, (255,255,255), 1)
        cards.append(thumb); records.append(rec)
    report = dict(model=str(model), sha256=hashlib.sha256(model.read_bytes()).hexdigest(),
                  scope='Held-out RGB only. PnP is a camera-relative hypothesis; no recorded depth or robot TF.',
                  counts=counts, landmarks={}, images=records)
    label_errors = [r['label_reprojection_rms_px'] for r in records if 'label_reprojection_rms_px' in r]
    report['manual_label_geometry'] = dict(samples=len(label_errors),
        median_rms_px=float(np.median(label_errors)) if label_errors else None,
        p95_rms_px=float(np.percentile(label_errors,95)) if label_errors else None)
    for name, values in zip(NAMES, errors):
        report['landmarks'][name] = dict(samples=len(values), mean_px=float(np.mean(values)) if values else None,
            p95_px=float(np.percentile(values,95)) if values else None)
    (output/'report.json').write_text(json.dumps(report, indent=2))
    for first in range(0, len(cards), 12):
        batch = cards[first:first+12]
        batch += [np.zeros_like(cards[0]) for _ in range((-len(batch))%3)]
        cv2.imwrite(str(output/f'overview_{first//12+1:02d}.jpg'),
                    np.vstack([np.hstack(batch[i:i+3]) for i in range(0,len(batch),3)]))
    print(json.dumps(dict(counts=counts, landmarks=report['landmarks'], manual_label_geometry=report['manual_label_geometry']), indent=2))
    print('Offline overlays and report:', output)
    print(report['scope'])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('command', choices=['capture', 'label', 'prepare', 'train', 'verify'])
    parser.add_argument('--directory', type=Path, required=True)
    parser.add_argument('--epochs', type=int, default=100)
    parser.add_argument('--device', default='0', help='Training GPU index, or cpu')
    parser.add_argument('--model', type=Path, help='train: starting .pt weights; verify: ONNX path (default newest best.onnx)')
    parser.add_argument('--output', type=Path, help='Output directory for verification or training project')
    parser.add_argument('--keypoint-sigma',type=float,default=None,help='Train: optional per-landmark OKS tolerance; 0.05 for precision fine-tuning')
    args = parser.parse_args(); globals()[args.command](args)


if __name__ == '__main__': main()
