// Ball tracker: HSV color segmentation + Kalman filter (OpenCV 4.x / 5.x)
// Usage: ./simple-opencv-kalman-tracker [camera_index | video_file]

#include <opencv2/core.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>
#include <opencv2/videoio.hpp>

#include <algorithm>
#include <cstdio>
#include <iostream>
#include <string>
#include <vector>

// ----> Color to be tracked (hue in degrees, 0-360)
constexpr int MIN_H_DEG = 200;
constexpr int MAX_H_DEG = 300;
// <---- Color to be tracked

constexpr int MIN_BLOB_AREA = 400;       // [px^2] reject small blobs
constexpr float MIN_SQUARENESS = 0.75f;  // short side / long side of the bbox
constexpr int MAX_LOST_FRAMES = 30;      // frames without a detection before reset

int main(int argc, char** argv)
{
    // ----> Video source: camera index (default 0) or video file
    std::string src = (argc > 1) ? argv[1] : "0";
    cv::VideoCapture cap;
    bool isFile = false;
    if (src.find_first_not_of("0123456789") == std::string::npos) {
        cap.open(std::stoi(src));
        cap.set(cv::CAP_PROP_FRAME_WIDTH, 1280);
        cap.set(cv::CAP_PROP_FRAME_HEIGHT, 720);
    } else {
        cap.open(src);
        isFile = true;
    }
    if (!cap.isOpened()) {
        std::cerr << "Cannot open video source '" << src << "'\n";
        return EXIT_FAILURE;
    }
    const double fileFps = isFile ? cap.get(cv::CAP_PROP_FPS) : 0.0;
    // <---- Video source

    // ----> Kalman filter: state [x, y, vx, vy, w, h], measurement [zx, zy, zw, zh]
    const int stateSize = 6;
    const int measSize = 4;
    const int contrSize = 0;
    const int type = CV_32F;
    cv::KalmanFilter kf(stateSize, measSize, contrSize, type);

    cv::Mat state(stateSize, 1, type);
    cv::Mat meas(measSize, 1, type);

    // Transition matrix A: constant velocity for (x, y), constant size for (w, h).
    // The dT terms in A(0,2) and A(1,3) are updated at every frame.
    cv::setIdentity(kf.transitionMatrix);

    // Measurement matrix H: we measure x, y, w, h, but not the velocity.
    kf.measurementMatrix = cv::Mat::zeros(measSize, stateSize, type);
    kf.measurementMatrix.at<float>(0, 0) = 1.0f;
    kf.measurementMatrix.at<float>(1, 1) = 1.0f;
    kf.measurementMatrix.at<float>(2, 4) = 1.0f;
    kf.measurementMatrix.at<float>(3, 5) = 1.0f;

    // Process noise covariance Q (diagonal)
    kf.processNoiseCov = cv::Mat::zeros(stateSize, stateSize, type);
    kf.processNoiseCov.at<float>(0, 0) = 1e-2f;  // x  [px^2]
    kf.processNoiseCov.at<float>(1, 1) = 1e-2f;  // y  [px^2]
    kf.processNoiseCov.at<float>(2, 2) = 5.0f;   // vx [(px/s)^2]
    kf.processNoiseCov.at<float>(3, 3) = 5.0f;   // vy [(px/s)^2]
    kf.processNoiseCov.at<float>(4, 4) = 1e-2f;  // w  [px^2]
    kf.processNoiseCov.at<float>(5, 5) = 1e-2f;  // h  [px^2]

    // Measurement noise covariance R
    cv::setIdentity(kf.measurementNoiseCov, cv::Scalar::all(1e-1));
    // <---- Kalman filter

    std::cout << "Press 'q' or ESC to exit\n";
    std::cout << "frame,detected,meas_x,meas_y,est_x,est_y\n";

    cv::Mat frame, blur, hsv, mask;
    bool found = false;
    int notFoundCount = 0;
    int frameIdx = 0;
    int64 prevTicks = cv::getTickCount();

    // ----> Main loop
    while (true) {
        if (!cap.read(frame) || frame.empty()) {
            break;
        }

        // Time elapsed since the previous frame [s]
        const int64 ticks = cv::getTickCount();
        double dT = static_cast<double>(ticks - prevTicks) / cv::getTickFrequency();
        prevTicks = ticks;
        if (fileFps > 0.0) {
            dT = 1.0 / fileFps;  // video file: use the nominal frame period
        }

        cv::Mat res = frame.clone();

        // ----> PREDICT
        if (found) {
            kf.transitionMatrix.at<float>(0, 2) = static_cast<float>(dT);
            kf.transitionMatrix.at<float>(1, 3) = static_cast<float>(dT);

            state = kf.predict();

            cv::Rect predRect;
            predRect.width = cvRound(state.at<float>(4));
            predRect.height = cvRound(state.at<float>(5));
            predRect.x = cvRound(state.at<float>(0) - state.at<float>(4) / 2);
            predRect.y = cvRound(state.at<float>(1) - state.at<float>(5) / 2);

            const cv::Point center(cvRound(state.at<float>(0)), cvRound(state.at<float>(1)));
            cv::circle(res, center, 2, cv::Scalar(0, 0, 255), cv::FILLED);
            cv::rectangle(res, predRect, cv::Scalar(0, 0, 255), 2);
        }
        // <---- PREDICT

        // ----> Color segmentation
        cv::GaussianBlur(frame, blur, cv::Size(5, 5), 3.0, 3.0);
        cv::cvtColor(blur, hsv, cv::COLOR_BGR2HSV);
        // OpenCV stores 8-bit hue as degrees / 2 (range 0-179)
        cv::inRange(hsv, cv::Scalar(MIN_H_DEG / 2, 100, 80),
                    cv::Scalar(MAX_H_DEG / 2, 255, 255), mask);
        cv::erode(mask, mask, cv::Mat(), cv::Point(-1, -1), 2);
        cv::dilate(mask, mask, cv::Mat(), cv::Point(-1, -1), 2);
        // <---- Color segmentation

        // ----> Contour detection and filtering
        std::vector<std::vector<cv::Point>> contours;
        cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

        std::vector<cv::Rect> ballsBox;
        for (const auto& c : contours) {
            const cv::Rect bBox = cv::boundingRect(c);
            float ratio = static_cast<float>(bBox.width) / static_cast<float>(bBox.height);
            if (ratio > 1.0f) {
                ratio = 1.0f / ratio;
            }
            // Keep blobs that are almost square AND big enough
            if (ratio > MIN_SQUARENESS && bBox.area() >= MIN_BLOB_AREA) {
                ballsBox.push_back(bBox);
                cv::rectangle(res, bBox, cv::Scalar(0, 255, 0), 2);
            }
        }
        // <---- Contour detection and filtering

        // ----> CORRECT
        if (ballsBox.empty()) {
            if (found && ++notFoundCount >= MAX_LOST_FRAMES) {
                found = false;  // track lost: wait for a new detection
            }
        } else {
            notFoundCount = 0;

            // Use the largest blob as the measurement
            const cv::Rect& best = *std::max_element(
                ballsBox.begin(), ballsBox.end(),
                [](const cv::Rect& a, const cv::Rect& b) { return a.area() < b.area(); });

            meas.at<float>(0) = best.x + best.width / 2.0f;
            meas.at<float>(1) = best.y + best.height / 2.0f;
            meas.at<float>(2) = static_cast<float>(best.width);
            meas.at<float>(3) = static_cast<float>(best.height);

            if (!found) {
                // First detection: initialize the state from the measurement
                state.at<float>(0) = meas.at<float>(0);
                state.at<float>(1) = meas.at<float>(1);
                state.at<float>(2) = 0.0f;
                state.at<float>(3) = 0.0f;
                state.at<float>(4) = meas.at<float>(2);
                state.at<float>(5) = meas.at<float>(3);
                kf.statePost = state.clone();

                // Initial uncertainty: position and size are known, velocity is not
                kf.errorCovPost = cv::Mat::zeros(stateSize, stateSize, type);
                kf.errorCovPost.at<float>(0, 0) = 1.0f;
                kf.errorCovPost.at<float>(1, 1) = 1.0f;
                kf.errorCovPost.at<float>(2, 2) = 1e4f;
                kf.errorCovPost.at<float>(3, 3) = 1e4f;
                kf.errorCovPost.at<float>(4, 4) = 1.0f;
                kf.errorCovPost.at<float>(5, 5) = 1.0f;

                found = true;
            } else {
                kf.correct(meas);
            }
        }
        // <---- CORRECT

        // Per-frame log (CSV): useful to plot the tracking result
        const bool detected = !ballsBox.empty();
        std::printf("%d,%d,%.1f,%.1f,%.1f,%.1f\n", frameIdx, detected ? 1 : 0,
                    detected ? meas.at<float>(0) : -1.0f, detected ? meas.at<float>(1) : -1.0f,
                    found ? kf.statePost.at<float>(0) : -1.0f,
                    found ? kf.statePost.at<float>(1) : -1.0f);

        cv::imshow("Threshold", mask);
        cv::imshow("Tracking", res);

        const int key = cv::waitKey(1) & 0xFF;
        if (key == 'q' || key == 'Q' || key == 27) {
            break;
        }
        ++frameIdx;
    }
    // <---- Main loop

    return EXIT_SUCCESS;
}
