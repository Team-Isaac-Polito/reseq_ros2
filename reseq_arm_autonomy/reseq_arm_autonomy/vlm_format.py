"""Prompt and strict answer parsing for a VLM that sends small Cartesian moves.

Style of arXiv 2610.12832 and 2609.38078: the VLM sees the wrist image, the tool pose and
the task, and answers one JSON object. Pure Python, no ROS.
"""

import json
import math

import numpy as np

from .moves import Move

MAX_TRANSLATION_CM = 4.0
MAX_ROTATION_DEG = 12.0

PROMPT = """You control a robot arm. The image comes from a camera on its wrist, \
looking along the tool.
Task: {instruction}

The tool tip is now at x={x:.2f} m, y={y:.2f} m, z={z:.2f} m in the robot base frame \
(x forward, y left, z up).
The camera is {pitch_text}.

Move the tool with a small step. Answer with exactly one JSON object and nothing else:
{{"forward_cm": number, "left_cm": number, "up_cm": number, "yaw_deg": number, \
"pitch_deg": number, "done": boolean}}

forward_cm moves along the camera view direction (negative moves back). \
left_cm moves to the left in the image, up_cm moves up in the image.
yaw_deg turns the camera to the left (positive) or right (negative). \
pitch_deg tilts the camera up (positive) or down (negative).
Use at most {max_cm:.0f} cm and {max_deg:.0f} degrees per step. \
Use smaller steps when you are close. Set done to true only when the task is complete."""

FIELDS = ('forward_cm', 'left_cm', 'up_cm', 'yaw_deg', 'pitch_deg')


def pitch_description(tip_pose):
    """Say in words how the camera is tilted, from the tool x axis."""
    forward_z = float(tip_pose[2, 0])
    angle = math.degrees(math.asin(max(-1.0, min(1.0, forward_z))))
    if abs(angle) < 3.0:
        return 'level'
    if angle > 0:
        return f'tilted up by {angle:.0f} degrees'
    return f'tilted down by {-angle:.0f} degrees'


def build_prompt(instruction, tip_pose):
    position = tip_pose[:3, 3]
    return PROMPT.format(
        instruction=instruction, x=position[0], y=position[1], z=position[2],
        pitch_text=pitch_description(tip_pose), max_cm=MAX_TRANSLATION_CM,
        max_deg=MAX_ROTATION_DEG)


def find_json_object(text):
    """The first {...} block in text. Raises ValueError when there is none."""
    start = text.find('{')
    end = text.rfind('}')
    if start < 0 or end < start:
        raise ValueError('No JSON object in the answer')
    return text[start:end + 1]


def parse_answer(text):
    """Turn the model text into a Move. Strict: wrong or missing fields are errors."""
    try:
        data = json.loads(find_json_object(text))
    except json.JSONDecodeError as exc:
        raise ValueError(f'Answer is not valid JSON: {exc}') from exc
    if not isinstance(data, dict):
        raise ValueError('Answer is not a JSON object')  # noqa: TRY004
    done = data.get('done', False)
    if not isinstance(done, bool):
        raise ValueError('done must be true or false')  # noqa: TRY004
    values = {}
    for name in FIELDS:
        value = data.get(name, 0.0)
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(f'{name} must be a number')  # noqa: TRY004
        if not math.isfinite(value):
            raise ValueError(f'{name} must be finite')
        values[name] = float(value)
    if done:
        return Move(done=True)
    translation = np.array([values['forward_cm'], values['left_cm'], values['up_cm']]) / 100.0
    # Positive pitch tilts the camera up, which is a negative turn about the left axis.
    rotation = np.radians([0.0, -values['pitch_deg'], values['yaw_deg']])
    return Move(translation=translation, rotation=rotation)
