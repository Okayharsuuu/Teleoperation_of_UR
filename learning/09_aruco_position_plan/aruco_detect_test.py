#!/usr/bin/env python3
"""aruco_detect_test.py

First step toward camera-based position tracking. Opens a camera, finds
ArUco markers, and when the camera is calibrated, prints each marker's
distance from the camera.

Works with any webcam, and with the Intel RealSense D435i through its
normal UVC colour stream (it shows up as /dev/videoN). Use the RealSense
SDK later for depth and factory intrinsics.

    python3 aruco_detect_test.py                      # camera 0, detection only
    python3 aruco_detect_test.py --cam 4 --marker-mm 22 \
        --fx 615 --fy 615 --cx 320 --cy 240           # with pose

Press q to quit.
"""

import argparse

import cv2
import numpy as np

DICT = cv2.aruco.DICT_4X4_50


def make_detector():
    d = cv2.aruco.getPredefinedDictionary(DICT)
    if hasattr(cv2.aruco, "ArucoDetector"):              # OpenCV >= 4.7
        params = cv2.aruco.DetectorParameters()
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        det = cv2.aruco.ArucoDetector(d, params)
        return lambda gray: det.detectMarkers(gray)
    params = cv2.aruco.DetectorParameters_create()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    return lambda gray: cv2.aruco.detectMarkers(gray, d, parameters=params)


def marker_pose(corners, side_m, K, dist):
    """Pose of one square marker with solvePnP (IPPE_SQUARE)."""
    h = side_m / 2
    obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float32)
    ok, rvec, tvec = cv2.solvePnP(obj, corners.reshape(4, 2), K, dist,
                                  flags=cv2.SOLVEPNP_IPPE_SQUARE)
    return (rvec, tvec) if ok else (None, None)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cam", type=int, default=0)
    ap.add_argument("--marker-mm", type=float, default=22.0)
    ap.add_argument("--fx", type=float)
    ap.add_argument("--fy", type=float)
    ap.add_argument("--cx", type=float)
    ap.add_argument("--cy", type=float)
    args = ap.parse_args()

    have_K = None not in (args.fx, args.fy, args.cx, args.cy)
    K = np.array([[args.fx, 0, args.cx], [0, args.fy, args.cy], [0, 0, 1]], np.float32) if have_K else None
    dist = np.zeros(5, np.float32)
    detect = make_detector()

    cap = cv2.VideoCapture(args.cam)
    if not cap.isOpened():
        raise SystemExit(f"Cannot open camera {args.cam}")

    while True:
        ok, frame = cap.read()
        if not ok:
            break
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = detect(gray)

        if ids is not None:
            cv2.aruco.drawDetectedMarkers(frame, corners, ids)
            for c, mid in zip(corners, ids.flatten()):
                if not have_K:
                    continue
                rvec, tvec = marker_pose(c, args.marker_mm / 1000, K, dist)
                if tvec is None:
                    continue
                cv2.drawFrameAxes(frame, K, dist, rvec, tvec, args.marker_mm / 1000)
                d = float(np.linalg.norm(tvec))
                x, y = c[0][0].astype(int)
                cv2.putText(frame, f"{d * 100:.1f} cm", (x, y - 8),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)

        n = 0 if ids is None else len(ids)
        cv2.putText(frame, f"markers: {n}", (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 200, 255), 2)
        cv2.imshow("ArUco test", frame)
        if cv2.waitKey(1) & 0xFF == ord("q"):
            break

    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
