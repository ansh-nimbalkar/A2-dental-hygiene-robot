"""Download/prepare pretrained YOLO weight BEFORE lab testing with internet access.

The pretrained COCO class is 'bowl', not the team's custom plastic basket.
"""
import argparse
from pathlib import Path
from ultralytics import YOLO

def main():
    p = argparse.ArgumentParser()
    p.add_argument('--model', default='yolo11n.pt')
    a = p.parse_args()
    YOLO(a.model)
    print('YOLO model available:', Path(a.model).resolve())
    print('Note: pretrained bowl detection is not guaranteed for this specific basket.')

if __name__ == '__main__':
    main()
