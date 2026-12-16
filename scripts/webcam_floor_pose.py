#!/usr/bin/env python3
"""Track a robot's planar heading in a fixed, floor-calibrated webcam recording.

Requires OpenCV, NumPy and SciPy. Initialize the polygon on the flat, rigid top
of the robot. Keep wheels, ground and changing lights outside the mask.
The floor calibration is a pixel-to-metre homography from a flat reference sheet.
"""

import argparse
import json
import math
from pathlib import Path

import cv2
import numpy as np
from scipy.ndimage import map_coordinates
from scipy.optimize import least_squares


MIN_TRACKS = 8
FLOOR_INLIER_M = 0.004


def points(value):
    pairs = [part.split(",") for part in value.split()]
    if not pairs or any(len(pair) != 2 for pair in pairs):
        raise argparse.ArgumentTypeError("use space-separated x,y coordinates")
    try:
        coords = np.array(pairs, dtype=np.float32)
    except ValueError as error:
        raise argparse.ArgumentTypeError("coordinates must be numeric") from error
    if not np.isfinite(coords).all():
        raise argparse.ArgumentTypeError("coordinates must be finite")
    return coords


def transform(pts, matrix):
    return cv2.perspectiveTransform(np.asarray(pts, dtype=np.float64)[None, ...], matrix)[0]


def along_edge(homography, edge):
    start, end = transform(edge, homography)
    axis = end - start
    axis /= np.linalg.norm(axis)
    c, s = axis
    basis = np.array([[c, s], [-s, c]])
    frame = np.eye(3)
    frame[:2, :2] = basis
    frame[:2, 2] = -basis @ start
    return frame @ homography


class FloorTracker:
    def __init__(self, gray, polygon, homography, heading=None):
        self.shape = gray.shape
        self.homography = homography
        self.inverse = np.linalg.inv(homography)
        self.polygon = transform(polygon, homography)
        self.center = self.polygon.mean(axis=0)
        self.yaw = 0.0
        self.heading = heading
        self.gray = gray
        self.features = self.detect(gray)
        self.valid = self.features is not None
        self.anchor = self.make_anchor(gray) if self.valid else None
        self.anchor_error = None

    def mask(self, erosion):
        region = transform(self.polygon, self.inverse)
        mask = np.zeros(self.shape, dtype=np.uint8)
        cv2.fillConvexPoly(mask, np.rint(region).astype(np.int32), 255)
        return cv2.erode(mask, np.ones((erosion, erosion), np.uint8))

    def detect(self, gray):
        corners = cv2.goodFeaturesToTrack(gray, 80, 0.015, 4, mask=self.mask(5), blockSize=5)
        return corners if corners is not None and len(corners) >= MIN_TRACKS else None

    def make_anchor(self, gray):
        y, x = np.where(self.mask(13))
        if len(x) < 120:
            return None
        stride = max(1, len(x) // 480)
        pixels = np.column_stack((x[::stride], y[::stride]))
        local = transform(pixels, self.homography) - self.center
        values = cv2.GaussianBlur(gray, (7, 7), 1.3)[y[::stride], x[::stride]] / 255.0
        return self.yaw, self.center.copy(), local, values

    def refine(self, gray):
        if self.anchor is None:
            self.anchor = self.make_anchor(gray)
            return
        yaw, center, local, values = self.anchor
        if abs(self.yaw - yaw) > 0.85 or np.linalg.norm(self.center - center) > 0.18:
            self.anchor = self.make_anchor(gray)
            return
        current = cv2.GaussianBlur(gray, (7, 7), 1.3).astype(np.float64)

        def residual(q):
            angle, x, y, gain, offset = q
            c, s = math.cos(angle), math.sin(angle)
            world = local @ np.array([[c, s], [-s, c]]) + center + (x, y)
            image = transform(world, self.inverse)
            sampled = map_coordinates(current, image.T[::-1], order=1, mode="nearest")
            return gain * sampled / 255.0 + offset - values

        predicted = np.r_[self.yaw - yaw, self.center - center, 1.0, 0.0]
        room = np.array([0.24, 0.035, 0.035, 0.59, 0.35])
        fit = least_squares(residual, predicted, bounds=(predicted - room, predicted + room),
                            loss="soft_l1", f_scale=0.06, max_nfev=28)
        error = float(np.sqrt(np.mean(fit.fun**2)))
        # A clipped correction suggests the reference no longer matches the tracked surface.
        if error > 0.095 or np.any(np.abs(fit.x[:3] - predicted[:3]) > 0.92 * room[:3]):
            return
        angle = yaw + fit.x[0] - self.yaw
        c, s = math.cos(angle), math.sin(angle)
        updated_center = center + fit.x[1:3]
        self.polygon = (self.polygon - self.center) @ np.array([[c, s], [-s, c]]) + updated_center
        self.center = updated_center
        self.yaw += angle
        self.anchor_error = error

    def pose(self, inliers=None, residual=None):
        if not self.valid:
            return {"valid": False}
        return {
            "valid": True,
            "x_m": float(self.center[0]),
            "y_m": float(self.center[1]),
            "relative_yaw_deg": math.degrees(self.yaw),
            "yaw_deg": None if self.heading is None else math.degrees(math.remainder(self.heading + self.yaw, math.tau)),
            "body_polygon_px": np.round(transform(self.polygon, self.inverse), 3).tolist(),
            "inliers": inliers,
            "residual_mm": residual,
            "anchor_error": self.anchor_error,
        }

    def step(self, gray):
        if not self.valid:
            return self.pose()
        destination, status, _ = cv2.calcOpticalFlowPyrLK(
            self.gray, gray, self.features, None, winSize=(15, 15), maxLevel=2
        )
        if destination is None:
            self.valid = False
            return self.pose()
        backward, backward_status, _ = cv2.calcOpticalFlowPyrLK(
            gray, self.gray, destination, None, winSize=(15, 15), maxLevel=2
        )
        if backward is None:
            self.valid = False
            return self.pose()
        displacement = np.linalg.norm((backward - self.features).reshape(-1, 2), axis=1)
        good = (status.ravel() > 0) & (backward_status.ravel() > 0) & (displacement < 0.8)
        if good.sum() < MIN_TRACKS:
            self.valid = False
            return self.pose()

        before = transform(self.features[good, 0], self.homography)
        after = transform(destination[good, 0], self.homography)
        model, matches = cv2.estimateAffinePartial2D(
            before, after, method=cv2.RANSAC, ransacReprojThreshold=FLOOR_INLIER_M
        )
        if model is None:
            self.valid = False
            return self.pose()
        keep = matches.ravel() > 0
        scale = math.hypot(model[0, 0], model[1, 0])
        yaw = math.atan2(model[1, 0], model[0, 0])
        center = model[:, :2] @ self.center + model[:, 2]
        if (keep.sum() < MIN_TRACKS or keep.mean() < 0.6 or min(np.ptp(before[keep], axis=0)) < 0.008
                or not 0.94 <= scale <= 1.06 or abs(yaw) > 0.30
                or np.linalg.norm(center - self.center) > 0.025):
            self.valid = False
            return self.pose()

        # A rigid floor-plane transform preserves the tracked region's size.
        rotation = model[:, :2] / scale
        self.polygon = (self.polygon - self.center) @ rotation.T + center
        self.center = center
        self.yaw += yaw
        self.gray = gray
        self.features = destination[good][keep]
        self.anchor_error = None
        self.refine(gray)
        if len(self.features) < 18:
            additional = self.detect(gray)
            if additional is not None:
                # Keep the continuing tracks when replenishing features.
                distance = np.linalg.norm(additional[:, 0, None] - self.features[:, 0], axis=2)
                self.features = np.concatenate((self.features, additional[np.min(distance, axis=1) > 3]))
        residual = np.linalg.norm(before[keep] @ model[:, :2].T + model[:, 2] - after[keep], axis=1)
        return self.pose(int(keep.sum()), float(1000 * np.sqrt(np.mean(residual**2))))

    def draw(self, image):
        corners = transform(self.polygon, self.inverse)
        color = (90, 225, 85) if self.valid else (70, 70, 225)
        cv2.polylines(image, [np.rint(corners).astype(np.int32)], True, color, 2, cv2.LINE_AA)
        if self.valid:
            for x, y in self.features[:, 0]:
                cv2.circle(image, (round(float(x)), round(float(y))), 2, color, -1, cv2.LINE_AA)
            if self.heading is not None:
                yaw = self.heading + self.yaw
                end = self.center + 0.06 * np.array([math.cos(yaw), math.sin(yaw)])
                start, tip = np.rint(transform([self.center, end], self.inverse)).astype(int)
                cv2.arrowedLine(image, tuple(start), tuple(tip), (0, 195, 255), 2, cv2.LINE_AA, tipLength=0.25)
        status = f"Turn {math.degrees(self.yaw):+.1f} deg" if self.valid else "Tracking lost"
        cv2.putText(image, status, (18, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2, cv2.LINE_AA)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("video", type=Path)
    parser.add_argument("--calibration", type=Path, required=True, help="JSON camera-to-floor homography")
    parser.add_argument("--polygon", required=True, type=points, help="cyclic body vertices in video pixels")
    parser.add_argument("--heading", type=points, help="rear then front point in first-frame video pixels")
    parser.add_argument("--reference-edge", type=points, help="two ordered edge points defining floor +x")
    parser.add_argument("--output", type=Path, required=True, help="per-frame JSON lines")
    parser.add_argument("--preview", type=Path, help="optional annotated MP4")
    args = parser.parse_args(argv)
    if len(args.polygon) < 3 or not cv2.isContourConvex(args.polygon):
        parser.error("polygon must be convex and supplied in cyclic order")
    if args.heading is not None and (len(args.heading) != 2 or np.linalg.norm(args.heading[1] - args.heading[0]) < 2):
        parser.error("heading needs two distinct points")
    if args.reference_edge is not None and (len(args.reference_edge) != 2
                                            or np.linalg.norm(args.reference_edge[1] - args.reference_edge[0]) < 2):
        parser.error("reference edge needs two distinct points")

    calibration = json.loads(args.calibration.read_text())
    homography = np.array(calibration["image_to_floor_m"], dtype=float)
    # Image coordinates use a downward y-axis. The reported plane is right-handed.
    homography[1] *= -1
    capture = cv2.VideoCapture(str(args.video))
    writer = None
    try:
        ok, image = capture.read()
        fps = capture.get(cv2.CAP_PROP_FPS)
        if not ok or not math.isfinite(fps) or fps <= 0:
            parser.error("video must open with a positive frame rate")
        height, width = image.shape[:2]
        homography @= np.diag([calibration["width_px"] / width, calibration["height_px"] / height, 1])
        if args.reference_edge is not None:
            homography = along_edge(homography, args.reference_edge)
        heading = None
        if args.heading is not None:
            rear, front = transform(args.heading, homography)
            heading = math.atan2(float(front[1] - rear[1]), float(front[0] - rear[0]))

        tracker = FloorTracker(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY), args.polygon, homography, heading)
        if not tracker.valid:
            parser.error("fewer than eight trackable features inside the initial polygon")
        if args.preview:
            writer = cv2.VideoWriter(str(args.preview), cv2.VideoWriter_fourcc(*"mp4v"), fps, (width, height))
            if not writer.isOpened():
                parser.error("unable to open preview video for writing")
        frame = 0
        with args.output.open("w") as output:
            pose = tracker.pose()
            while ok:
                output.write(json.dumps({"frame": frame, "time_s": frame / fps, **pose}) + "\n")
                if writer is not None:
                    tracker.draw(image)
                    writer.write(image)
                ok, image = capture.read()
                frame += 1
                if ok:
                    pose = tracker.step(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY))
    finally:
        capture.release()
        if writer is not None:
            writer.release()


if __name__ == "__main__":
    main()
