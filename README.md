# simple-opencv-kalman-tracker

A simple ball tracker made with OpenCV to demonstrate the use of the Kalman filter in computer vision: the ball is detected by its color (HSV segmentation and contour filtering), and a Kalman filter keeps tracking it when it is hidden behind an obstacle.

**Full tutorial:** [Tracking a Colored Ball with OpenCV and a Kalman Filter](https://myzhar.tech/tutorials/opencv/opencv-kalman-ball-tracker/) on myzhar.tech.

Watch the original demo on YouTube: https://www.youtube.com/watch?v=sG-h5ONsj9s

## What changed in December 2026

The code was originally written for the OpenCV 2 C++ API. It is now modernized for OpenCV 4.x and 5.x:

- no deprecated C constants (`CV_RETR_EXTERNAL`, `CV_BGR2HSV`, ...);
- input from a camera index or a video file;
- a per-frame CSV log on the standard output (frame, detection flag, measured and estimated position);
- a Python version with the same logic, in `python/ball_tracker.py`.

It also fixes four bugs of the original code:

- the main loop could never exit (`ch != 'q' || ch != 'Q'` is always true);
- the contour filter used `||` instead of `&&`;
- the initial uncertainty was written to `errorCovPre`, which `predict()` overwrites, instead of `errorCovPost`;
- the first blob found was used instead of the largest one.

## Build and run (C++)

Requirements: CMake 3.16 or later, a C++17 compiler, OpenCV 4.x or 5.x.

```bash
cmake -S . -B build
cmake --build build
./build/simple-opencv-kalman-tracker          # default camera (index 0)
./build/simple-opencv-kalman-tracker 1        # camera index 1
./build/simple-opencv-kalman-tracker video.avi
```

Press `q` or `Esc` to quit.

## Run (Python)

Requirements: Python 3 and OpenCV (`pip install opencv-python`).

```bash
python3 python/ball_tracker.py                # default camera
python3 python/ball_tracker.py video.avi
python3 python/ball_tracker.py video.avi --no-gui
```

## Tested with

- C++: OpenCV 4.6.0 on Ubuntu, on a synthetic video with a moving ball and occlusions.
- Python: OpenCV 5.0.0 on the same video; the output matches the C++ version frame by frame.

Not yet tested with a real camera.

## License

LGPL-3.0, see [LICENSE](LICENSE).
