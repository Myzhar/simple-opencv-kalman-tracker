#!/usr/bin/env python3
"""Ball tracker: HSV color segmentation + Kalman filter (OpenCV 4.x / 5.x).
Usage: python3 ball_tracker.py [camera_index | video_file] [--no-gui]"""
import sys
import time

import cv2
import numpy as np

MIN_H_DEG, MAX_H_DEG = 200, 300  # hue range of the ball, in degrees (0-360)
MIN_BLOB_AREA = 400              # [px^2]
MIN_SQUARENESS = 0.75            # short side / long side of the bounding box
MAX_LOST_FRAMES = 30             # frames without a detection before reset


def make_kalman():
    kf = cv2.KalmanFilter(6, 4, 0, cv2.CV_32F)  # state [x,y,vx,vy,w,h], meas [x,y,w,h]
    kf.transitionMatrix = np.eye(6, dtype=np.float32)
    H = np.zeros((4, 6), np.float32)
    H[0, 0] = H[1, 1] = H[2, 4] = H[3, 5] = 1.0
    kf.measurementMatrix = H
    kf.processNoiseCov = np.diag([1e-2, 1e-2, 5.0, 5.0, 1e-2, 1e-2]).astype(np.float32)
    kf.measurementNoiseCov = np.eye(4, dtype=np.float32) * 1e-1
    return kf


def detect_balls(frame):
    blur = cv2.GaussianBlur(frame, (5, 5), 3.0)
    hsv = cv2.cvtColor(blur, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (MIN_H_DEG // 2, 100, 80), (MAX_H_DEG // 2, 255, 255))
    mask = cv2.erode(mask, None, iterations=2)
    mask = cv2.dilate(mask, None, iterations=2)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    boxes = []
    for c in contours:
        x, y, w, h = cv2.boundingRect(c)
        ratio = min(w, h) / max(w, h)
        if ratio > MIN_SQUARENESS and w * h >= MIN_BLOB_AREA:
            boxes.append((x, y, w, h))
    return boxes, mask


def main():
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    gui = '--no-gui' not in sys.argv
    src = args[0] if args else '0'
    is_file = not src.isdigit()
    cap = cv2.VideoCapture(src if is_file else int(src))
    if not cap.isOpened():
        sys.exit(f"Cannot open video source '{src}'")
    file_fps = cap.get(cv2.CAP_PROP_FPS) if is_file else 0.0

    kf = make_kalman()
    found, not_found, frame_idx = False, 0, 0
    prev_t = time.perf_counter()
    print('frame,detected,meas_x,meas_y,est_x,est_y')

    while True:
        ok, frame = cap.read()
        if not ok:
            break
        now = time.perf_counter()
        dT = 1.0 / file_fps if file_fps > 0 else now - prev_t
        prev_t = now
        res = frame.copy()

        if found:  # PREDICT
            kf.transitionMatrix[0, 2] = dT
            kf.transitionMatrix[1, 3] = dT
            x, y, _, _, w, h = kf.predict().ravel()
            cv2.rectangle(res, (int(x - w / 2), int(y - h / 2)),
                          (int(x + w / 2), int(y + h / 2)), (0, 0, 255), 2)

        boxes, mask = detect_balls(frame)
        for (bx, by, bw, bh) in boxes:
            cv2.rectangle(res, (bx, by), (bx + bw, by + bh), (0, 255, 0), 2)

        meas = None
        if not boxes:
            if found:
                not_found += 1
                if not_found >= MAX_LOST_FRAMES:
                    found = False
        else:  # CORRECT
            not_found = 0
            bx, by, bw, bh = max(boxes, key=lambda b: b[2] * b[3])
            meas = np.array([[bx + bw / 2], [by + bh / 2], [bw], [bh]], np.float32)
            if not found:
                kf.statePost = np.array([[meas[0, 0]], [meas[1, 0]], [0], [0],
                                         [meas[2, 0]], [meas[3, 0]]], np.float32)
                kf.errorCovPost = np.diag([1, 1, 1e4, 1e4, 1, 1]).astype(np.float32)
                found = True
            else:
                kf.correct(meas)

        est = kf.statePost.ravel() if found else [-1, -1]
        m = meas.ravel() if meas is not None else [-1, -1]
        print(f'{frame_idx},{int(meas is not None)},{m[0]:.1f},{m[1]:.1f},{est[0]:.1f},{est[1]:.1f}')

        if gui:
            cv2.imshow('Threshold', mask)
            cv2.imshow('Tracking', res)
            if cv2.waitKey(1) & 0xFF in (ord('q'), ord('Q'), 27):
                break
        frame_idx += 1


if __name__ == '__main__':
    main()
