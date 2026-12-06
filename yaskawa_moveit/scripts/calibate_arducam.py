#!/usr/bin/env python3
"""ChArUco calibration (calib.io 7x11, 25 mm checker, 18 mm marker, DICT_4X4).
SPACE = capture view, c = calibrate & save, q = quit."""
import os
import cv2
import numpy as np
import yaml

DEVICE = 2                      # /dev/video2
WIDTH, HEIGHT = 1280, 720       # same resolution as target_selector
SQUARES_X, SQUARES_Y = 11, 7    # squares across x 11, down 7
SQUARE = 0.025                  # measured checker size [m]
MARKER = 0.018                  # measured marker size [m]
DICT = cv2.aruco.DICT_4X4_50
MIN_CORNERS = 12                # minimum corners for a usable view
OUT = os.path.expanduser("~/arducam_calib/ost.yaml")

aruco = cv2.aruco
dictionary = aruco.getPredefinedDictionary(DICT)
NEW_API = hasattr(aruco, "CharucoDetector")          # OpenCV >= 4.7
if NEW_API:
    board = aruco.CharucoBoard((SQUARES_X, SQUARES_Y), SQUARE, MARKER, dictionary)
    detector = aruco.CharucoDetector(board)
else:
    board = aruco.CharucoBoard_create(SQUARES_X, SQUARES_Y, SQUARE, MARKER, dictionary)
    params = aruco.DetectorParameters_create()


def detect(gray):
    if NEW_API:
        ch_c, ch_i, m_c, m_i = detector.detectBoard(gray)
    else:
        m_c, m_i, _ = aruco.detectMarkers(gray, dictionary, parameters=params)
        ch_c = ch_i = None
        if m_i is not None and len(m_i) > 0:
            _, ch_c, ch_i = aruco.interpolateCornersCharuco(m_c, m_i, gray, board)
    return ch_c, ch_i, m_c, m_i


cap = cv2.VideoCapture(DEVICE, cv2.CAP_V4L2)
cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"YUYV"))
cap.set(cv2.CAP_PROP_FRAME_WIDTH, WIDTH)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT)

all_c, all_i = [], []
size = None
print("Cover the whole image (corners/edges), near/far, tilted. SPACE=capture, c=calibrate, q=quit")
while True:
    ok, frame = cap.read()
    if not ok:
        print("Frame grab failed")
        break
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    size = gray.shape[::-1]
    ch_c, ch_i, m_c, m_i = detect(gray)
    n = 0 if ch_i is None else len(ch_i)

    view = frame.copy()
    if m_i is not None and len(m_i) > 0:
        aruco.drawDetectedMarkers(view, m_c, m_i)
    if n > 0:
        aruco.drawDetectedCornersCharuco(view, ch_c, ch_i, (0, 255, 0))
    color = (0, 255, 0) if n >= MIN_CORNERS else (0, 0, 255)
    cv2.putText(view, f"corners: {n}   captured: {len(all_c)}", (20, 40),
                cv2.FONT_HERSHEY_SIMPLEX, 1, color, 2)
    cv2.imshow("charuco calibration", view)

    key = cv2.waitKey(1) & 0xFF
    if key == ord(" "):
        if n >= MIN_CORNERS:
            all_c.append(ch_c)
            all_i.append(ch_i)
            print(f"captured {len(all_c)} ({n} corners)")
        else:
            print(f"only {n} corners - need {MIN_CORNERS}")
    elif key == ord("c"):
        if len(all_c) < 15:
            print("Capture at least 15 views first")
            continue
        if NEW_API:
            obj_pts, img_pts = [], []
            for c, i in zip(all_c, all_i):
                o, im = board.matchImagePoints(c, i)
                obj_pts.append(o)
                img_pts.append(im)
            rms, K, D, _, _ = cv2.calibrateCamera(obj_pts, img_pts, size, None, None, flags=cv2.CALIB_FIX_K3)
        else:
            rms, K, D, _, _ = aruco.calibrateCameraCharuco(all_c, all_i, board, size, None, None)
        print(f"\nRMS reprojection error: {rms:.3f} px  (good: < 0.5)")
        print("K =\n", K, "\nD =", D.ravel())
        os.makedirs(os.path.dirname(OUT), exist_ok=True)
        with open(OUT, "w") as f:
            yaml.safe_dump({
                "image_width": size[0], "image_height": size[1], "camera_name": "arducam_imx586",
                "camera_matrix": {"rows": 3, "cols": 3, "data": K.flatten().tolist()},
                "distortion_model": "plumb_bob",
                "distortion_coefficients": {"rows": 1, "cols": 5, "data": D.flatten()[:5].tolist()},
            }, f)
        print("Saved", OUT)
        break
    elif key == ord("q"):
        break

cap.release()
cv2.destroyAllWindows()