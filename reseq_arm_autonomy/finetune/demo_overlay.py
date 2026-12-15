"""Draw the target ring and a zoomed inset on the demo camera frames.

Touch is scored at the real beak tip, so the video shows the real beak entering the hole and
no marker for the tool tip is needed. The overlay draws the target (cyan ring) and a zoomed
inset around it. Run on the VM.
"""

import bisect
import json
import math
from pathlib import Path

import cv2

from reseq_arm_autonomy import demo_tools

RED = (60, 60, 255)
ORANGE = (0, 150, 255)
CYAN = (255, 220, 0)
WHITE = (255, 255, 255)
INSET_CROP = (200, 112)
INSET_ZOOM = 3


def load_points(folder):
    """The logged tip and beak positions: (times in ms, records)."""
    path = Path(folder) / 'poses.jsonl'
    records = []
    for line in path.read_text().splitlines():
        records.append(json.loads(line))
    return [record['t'] for record in records], records


def nearest(times, records, stamp):
    index = bisect.bisect_left(times, stamp)
    candidates = [i for i in (index - 1, index) if 0 <= i < len(records)]
    best = min(candidates, key=lambda i: abs(times[i] - stamp))
    return records[best]


def circle_radius_px(center_world, radius_m, camera_pose):
    """Radius in pixels of a circle of radius_m around a world point."""
    middle = demo_tools.project(center_world, camera_pose)
    side = demo_tools.project((center_world[0], center_world[1] + radius_m, center_world[2]),
                              camera_pose)
    if middle is None or side is None:
        return 0
    return math.hypot(side[0] - middle[0], side[1] - middle[1])


def draw_points(picture, record, target, target_radius_m, camera_pose, show_tip):
    """Draw the target ring and, if show_tip, the shaft line and the tip dot.

    Returns the target pixel.
    """
    target_px = demo_tools.project(target, camera_pose)
    if target_px is not None:
        radius = max(5, int(circle_radius_px(target, target_radius_m, camera_pose)))
        cv2.circle(picture, (int(target_px[0]), int(target_px[1])), radius, CYAN, 2)
    if not show_tip:
        return target_px
    beak_px = demo_tools.project(record['beak'], camera_pose)
    tip_px = demo_tools.project(record['tip'], camera_pose)
    if beak_px is not None and tip_px is not None:
        cv2.line(picture, (int(beak_px[0]), int(beak_px[1])), (int(tip_px[0]), int(tip_px[1])),
                 ORANGE, 3)
    if tip_px is not None:
        cv2.circle(picture, (int(tip_px[0]), int(tip_px[1])), 7, WHITE, -1)
        cv2.circle(picture, (int(tip_px[0]), int(tip_px[1])), 5, RED, -1)
    return target_px


def add_inset(picture, target_px):
    """Paste a zoomed crop around the target into the top right corner."""
    if target_px is None:
        return picture
    height, width = picture.shape[:2]
    crop_w, crop_h = INSET_CROP
    left = int(min(max(target_px[0] - crop_w / 2, 0), width - crop_w))
    top = int(min(max(target_px[1] - crop_h / 2, 0), height - crop_h))
    crop = picture[top:top + crop_h, left:left + crop_w]
    zoomed = cv2.resize(crop, None, fx=INSET_ZOOM, fy=INSET_ZOOM, interpolation=cv2.INTER_CUBIC)
    zoomed = cv2.copyMakeBorder(zoomed, 3, 3, 3, 3, cv2.BORDER_CONSTANT, value=WHITE)
    picture[10:10 + zoomed.shape[0], width - 10 - zoomed.shape[1]:width - 10] = zoomed
    return picture


def overlay_frames(frames_folder, out_folder, camera_pose, target, target_radius_m, show_tip):
    """Write the frames with the overlay into out_folder; returns the new paths."""
    times, records = load_points(frames_folder)
    out_folder = Path(out_folder)
    out_folder.mkdir(parents=True, exist_ok=True)
    written = []
    for path in sorted(Path(frames_folder).glob('*.jpg')):
        picture = cv2.imread(str(path))
        record = nearest(times, records, int(path.stem))
        target_px = draw_points(picture, record, target, target_radius_m, camera_pose,
                                 show_tip)
        picture = add_inset(picture, target_px)
        out_path = out_folder / path.name
        cv2.imwrite(str(out_path), picture, [cv2.IMWRITE_JPEG_QUALITY, 88])
        written.append(str(out_path))
    return written
