#!/usr/bin/env python3
"""Task 4A - arena and camera check (Hola The Explorer, eYRC 2026-27).

Grabs one frame from the overhead camera (or reads a saved image), undistorts it
with your calibration file, finds the four corner ArUco markers (IDs 1-4) and
checks that the camera is mounted correctly. It also finds the three payload
markers (IDs 21-23) and any robot markers (IDs 11-13) and reports where they are
on the arena.

It writes two files for your Task 4A submission, in the current folder:
    HE_<team>_camera_image.png   the undistorted frame, with the markers outlined
    HE_<team>_arena_check.txt    the report printed on the screen

Submit both exactly as written. Do not edit, crop, rename or recompress them.

Usage (stop usb_cam first: only one program can use the camera at a time):
    python3 arena_check.py --team 1234 --calib ost.yaml --device /dev/video0
    python3 arena_check.py --team 1234 --calib ost.yaml --image frame.png

Needs: python3-opencv (4.5 or newer), python3-numpy, python3-yaml.
"""
import argparse
import datetime
import hashlib
import os
import sys

import cv2
import numpy as np
import yaml

VERSION = "1.0.0"

WIDTH, HEIGHT = 1920, 1080        # the resolution every task uses
ARENA = 2.4384                    # metres, 8 ft
CORNER_CENTRES = {                # corner marker centres in the arena frame (m)
    1: (0.1, 0.1),                # top-left
    2: (ARENA - 0.1, 0.1),        # top-right
    3: (ARENA - 0.1, ARENA - 0.1),  # bottom-right
    4: (0.1, ARENA - 0.1),        # bottom-left
}
PAYLOADS = {21: "payload square", 22: "payload pentagon", 23: "payload bar"}
ROBOTS = {11: "robot r1", 12: "robot r2", 13: "robot r3"}
NAMES = {**PAYLOADS, **ROBOTS}

# The hexagon (destination), outer edge as printed: pointed at left and right.
HEX_CENTRE = (1.219, 1.469)
HEX_RADIUS = 0.379                # centre to corner, m
HEXAGON = np.array([(HEX_CENTRE[0] + HEX_RADIUS * np.cos(np.radians(a)),
                     HEX_CENTRE[1] + HEX_RADIUS * np.sin(np.radians(a)))
                    for a in range(0, 360, 60)], dtype=np.float32)

# Pass limits (also listed on the Task 4A page).
MAX_PERSPECTIVE_PCT = 3.0         # opposite arena edges, length difference
MAX_ROTATION_DEG = 2.0            # arena top edge vs. image horizontal
MAX_CENTRE_FRAC = 0.05            # arena centre offset, fraction of frame height
MIN_FRAMING_PX = 20               # floor visible above and below the arena


def fail(msg):
    sys.exit(f"ERROR: {msg}")


def load_calibration(path):
    try:
        with open(path, "rb") as f:
            raw = f.read()
        data = yaml.safe_load(raw)
        K = np.array(data["camera_matrix"]["data"], dtype=np.float64).reshape(3, 3)
        D = np.array(data["distortion_coefficients"]["data"], dtype=np.float64).ravel()
        size = (int(data["image_width"]), int(data["image_height"]))
    except FileNotFoundError:
        fail(f"calibration file {path} not found. Extract it with: "
             "tar -xzf /tmp/calibrationdata.tar.gz ost.yaml")
    except (yaml.YAMLError, KeyError, TypeError, ValueError) as e:
        fail(f"{path} is not a camera_calibration ost.yaml ({type(e).__name__}: {e})")
    model = data.get("distortion_model", "plumb_bob")
    if model not in ("plumb_bob", "rational_polynomial"):
        fail(f"{path} uses distortion model '{model}'. Use the default (plumb_bob) calibration.")
    return K, D, size, hashlib.sha256(raw).hexdigest()


def grab_frame(device, width, height):
    dev = int(device) if device.isdigit() else device
    cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
    if not cap.isOpened():
        fail(f"could not open {device}. Is usb_cam (or another program) still using it? "
             "Find the camera with: v4l2-ctl --list-devices")
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    frame = None
    for _ in range(30):           # let auto exposure settle; keep the last frame
        ok, f = cap.read()
        if ok:
            frame = f
    cap.release()
    if frame is None:
        fail(f"could not read a frame from {device}. Find the camera with: v4l2-ctl --list-devices")
    if (frame.shape[1], frame.shape[0]) != (width, height):
        fail(f"the camera gave {frame.shape[1]}x{frame.shape[0]}, not {width}x{height}. Check that "
             f"it supports MJPG {width}x{height}: v4l2-ctl -d {device} --list-formats-ext")
    return frame


def make_detector(thresh_constant):
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    new_api = hasattr(cv2.aruco, "ArucoDetector")                # OpenCV >= 4.7
    params = cv2.aruco.DetectorParameters() if new_api else cv2.aruco.DetectorParameters_create()
    params.minMarkerPerimeterRate = 0.015       # 45 mm payload markers are only ~19 px wide
    params.adaptiveThreshConstant = thresh_constant
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    if new_api:
        detector = cv2.aruco.ArucoDetector(dictionary, params)
        return lambda gray: detector.detectMarkers(gray)
    return lambda gray: cv2.aruco.detectMarkers(gray, dictionary, parameters=params)


# Detection passes, (upscale, adaptive threshold constant). The first is OpenCV's
# default; the others only fill in markers it missed: small payload markers on a
# high camera, or corner markers on a dark floor with no white border round the sheet.
PASSES = ((1, 7), (2, 7), (1, 12), (2, 12))


def detect_markers(gray):
    """{id: [4x2 corners, ...]} - a list per ID, so duplicates can be reported."""
    found = {}
    for scale, constant in PASSES:
        wanted = [i for i in (*CORNER_CENTRES, *NAMES) if i not in found]
        if found and not wanted:
            break
        img = gray if scale == 1 else cv2.resize(gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_CUBIC)
        corners, ids, _ = make_detector(constant)(img)
        this = {}
        if ids is not None:
            for c, i in zip(corners, ids.ravel()):
                this.setdefault(int(i), []).append(c.reshape(4, 2) / scale)
        if not found:
            found = this            # first pass: keep everything, including unknown IDs
        else:
            found.update({i: this[i] for i in wanted if i in this})
    return found


def sha256_file(path):
    with open(path, "rb") as f:
        return hashlib.sha256(f.read()).hexdigest()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--team", required=True, help="your team ID, e.g. 1234")
    ap.add_argument("--calib", required=True, help="ost.yaml from camera_calibration")
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--device", help="camera device, e.g. /dev/video0")
    src.add_argument("--image", help="use a saved frame instead of the camera")
    args = ap.parse_args()
    team = args.team.strip()
    if not team.isdigit():
        fail(f"--team must be your numeric team ID, e.g. 1234 (got '{args.team}')")

    K, D, (w, h), calib_sha = load_calibration(args.calib)
    if args.device:
        frame = grab_frame(args.device, w, h)
    else:
        frame = cv2.imread(args.image)
        if frame is None:
            fail(f"could not read image {args.image}")
        if (frame.shape[1], frame.shape[0]) != (w, h):
            fail(f"{args.image} is {frame.shape[1]}x{frame.shape[0]} but {args.calib} is for {w}x{h}. "
                 "Calibrate and capture at the same resolution (1920x1080).")

    newK, _ = cv2.getOptimalNewCameraMatrix(K, D, (w, h), 0)
    undist = cv2.undistort(frame, K, D, None, newK)
    found = detect_markers(cv2.cvtColor(undist, cv2.COLOR_BGR2GRAY))

    lines, ok = [], True

    def report(status, text):
        nonlocal ok
        if status == "FAIL":
            ok = False
        lines.append(f"[{status}] {text}")

    lines.append(f"Hola The Explorer - Task 4A arena check v{VERSION}")
    lines.append(f"Team {team}  |  {datetime.datetime.now().astimezone().isoformat(timespec='seconds')}  |  "
                 f"source {'camera ' + args.device if args.device else 'image'}")
    lines.append(f"Calibration {w}x{h}  |  fx {K[0, 0]:.1f}  fy {K[1, 1]:.1f}  cx {K[0, 2]:.1f}  "
                 f"cy {K[1, 2]:.1f}  |  dist {np.round(D, 4).tolist()}")

    report("PASS" if (w, h) == (WIDTH, HEIGHT) else "FAIL",
           f"resolution: calibrated and captured at {w}x{h} (must be {WIDTH}x{HEIGHT})")
    if abs(K[0, 0] - K[1, 1]) > 0.05 * K[0, 0] or abs(K[0, 2] - w / 2) > 0.1 * w or abs(K[1, 2] - h / 2) > 0.1 * h:
        lines.append("[WARN] calibration looks unusual: fx and fy should be close, and cx, cy near the image "
                     "centre. Check the checkerboard is flat and printed at 100 %, then calibrate again.")

    dupes = sorted(i for i, v in found.items() if len(v) > 1)
    if dupes:
        report("FAIL", f"duplicate markers: ID(s) {dupes} seen more than once. Remove the extra copies "
                       "from the camera's view.")
    one = {i: v[0] for i, v in found.items()}

    missing = [i for i in CORNER_CENTRES if i not in one]
    if missing:
        report("FAIL", f"corner markers not found: {missing}. The whole arena must be in frame, "
                       "evenly lit, with nothing covering the corners.")
    else:
        report("PASS", "corner markers: all four (IDs 1-4) found")
        px = {i: one[i].mean(axis=0) for i in CORNER_CENTRES}
        top, bottom = np.linalg.norm(px[2] - px[1]), np.linalg.norm(px[3] - px[4])
        left, right = np.linalg.norm(px[4] - px[1]), np.linalg.norm(px[3] - px[2])
        tb = abs(top - bottom) / max(top, bottom) * 100
        lr = abs(left - right) / max(left, right) * 100
        report("PASS" if max(tb, lr) <= MAX_PERSPECTIVE_PCT else "FAIL",
               f"perspective: top/bottom edges differ by {tb:.1f} %, left/right by {lr:.1f} % "
               f"(limit {MAX_PERSPECTIVE_PCT:.0f} %). If this fails, the camera is tilted: point it straight down.")

        dx, dy = px[2] - px[1]
        angle = np.degrees(np.arctan2(dy, dx))
        report("PASS" if abs(angle) <= MAX_ROTATION_DEG else "FAIL",
               f"rotation: arena top edge is {angle:+.1f} deg from horizontal (limit {MAX_ROTATION_DEG:.0f} deg). "
               "Marker ID 1 must be at the top-left.")

        centre = np.mean(list(px.values()), axis=0)
        off = centre - np.array([w / 2, h / 2])
        lim = MAX_CENTRE_FRAC * h
        report("PASS" if np.all(np.abs(off) <= lim) else "FAIL",
               f"centring: arena centre is ({off[0]:+.0f}, {off[1]:+.0f}) px from the image centre "
               f"(limit {lim:.0f} px)")

        outer = np.vstack([one[i] for i in CORNER_CENTRES])
        top_m, bot_m = outer[:, 1].min(), h - 1 - outer[:, 1].max()
        report("PASS" if min(top_m, bot_m) >= MIN_FRAMING_PX else "FAIL",
               f"framing: {top_m:.0f} px above and {bot_m:.0f} px below the arena "
               f"(need at least {MIN_FRAMING_PX} px; if less, raise the camera)")

        span = (top + bottom) / 2
        scale = span / (ARENA - 0.2)
        side = np.mean([np.linalg.norm(one[i][0] - one[i][1]) for i in CORNER_CENTRES])
        lines.append(f"[INFO] scale {scale:.1f} px/m ({scale / 1000:.3f} px/mm); "
                     f"corner marker side {side:.0f} px (200 mm)")

        H, _ = cv2.findHomography(np.array([px[i] for i in CORNER_CENTRES], dtype=np.float32),
                                  np.array([CORNER_CENTRES[i] for i in CORNER_CENTRES], dtype=np.float32))
        pos = {}
        for i in sorted(one):
            if i in CORNER_CENTRES:
                continue
            p = one[i].mean(axis=0).reshape(1, 1, 2).astype(np.float32)
            pos[i] = cv2.perspectiveTransform(p, H).ravel()

        absent = [i for i in PAYLOADS if i not in pos]
        outside = [i for i in PAYLOADS if i in pos
                   and cv2.pointPolygonTest(HEXAGON, (float(pos[i][0]), float(pos[i][1])), False) < 0]
        if absent:
            report("FAIL", f"payloads: marker(s) {absent} not found. Check each top marker is flat, "
                           "45 mm, ID 21/22/23 from DICT_4X4_50, with a white border, and not glossy.")
        elif outside:
            report("FAIL", f"payloads: marker(s) {outside} are not inside the hexagon. Stand all three "
                           "payloads inside the hexagon.")
        else:
            report("PASS", "payloads: all three (IDs 21-23) found inside the hexagon")

        for i, xy in pos.items():
            name = NAMES.get(i, "unknown marker")
            lines.append(f"[INFO] ID {i:2d} {name:<17} at ({xy[0]:.3f}, {xy[1]:.3f}) m "
                         "(marker centre, not corrected for its height)")

    # Annotate outside each marker, never over it, so the markers can still be
    # detected in the saved image.
    for i, cs in found.items():
        for c in cs:
            m = c.mean(axis=0)
            r = np.linalg.norm(c - m, axis=1, keepdims=True)
            ring = m + (c - m) * (r + 7) / r
            cv2.polylines(undist, [np.round(ring).astype(np.int32)], True, (0, 255, 0), 1, cv2.LINE_AA)
            org = (int(ring[:, 0].max()) + 4, int(ring[:, 1].min()) + 4)
            cv2.putText(undist, str(i), org, cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2, cv2.LINE_AA)

    img_name, txt_name = f"HE_{team}_camera_image.png", f"HE_{team}_arena_check.txt"
    if not cv2.imwrite(img_name, undist):
        fail(f"could not write {img_name} in {os.getcwd()}")
    lines.append(f"[INFO] sha256 {os.path.basename(args.calib)} {calib_sha}")
    lines.append(f"[INFO] sha256 {img_name} {sha256_file(img_name)}")
    lines.append("RESULT: " + ("ALL CHECKS PASSED" if ok else "SOME CHECKS FAILED: fix the setup and run again"))

    text = "\n".join(lines)
    print(text)
    with open(txt_name, "w", newline="\n") as f:
        f.write(text + "\n")
    print(f"\nWrote {img_name} and {txt_name} in {os.getcwd()}")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
