"""Training episodes for fine-tuning: build them from a task record, save and load them.

One episode is one successful run of the scripted expert. Per policy step it holds the wrist
image, the joint positions, the tool tip pose and the action: the expert's move (translation
in metres and rotation vector in radians, in the tool frame, clipped to the executor's step
limit) plus a done flag. A random push that was executed instead of the expert's move is
never a label (see ExpertPolicy); it is only marked in `perturbed`.

Folder of one episode:  episode.npz, meta.json, img_000.jpg, img_001.jpg, ...
Pure numpy and PIL, no ROS.
"""

import io
import json
import shutil
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from PIL import Image

from .moves import Move, clip_move

# The model sees the wrist image at this size (width, height), same aspect as the camera.
IMAGE_SIZE = (256, 192)
JPEG_QUALITY = 90
ACTION_DIM = 7
JOINT_COUNT = 6


@dataclass
class Step:
    """One policy step: what the model sees and what the expert wanted."""

    frame: str
    q: np.ndarray
    tip_pose: np.ndarray
    action: np.ndarray
    executed: np.ndarray
    perturbed: bool


def resize_image(image):
    """Resize an RGB uint8 array (height, width, 3) to the model image size."""
    resized = Image.fromarray(image).resize(IMAGE_SIZE, Image.BILINEAR)
    return np.asarray(resized)


def encode_model_jpeg(image):
    """The JPEG bytes of the model image. Training data and the robot client use this."""
    buffer = io.BytesIO()
    Image.fromarray(resize_image(image)).save(buffer, format='JPEG', quality=JPEG_QUALITY)
    return buffer.getvalue()


def action_vector(translation, rotation, done, max_translation_m, max_rotation_rad):
    """The 7 numbers of an action: the move clipped to the executor limits, then done."""
    move = Move(np.array(translation, dtype=float), np.array(rotation, dtype=float))
    clipped = clip_move(move, max_translation_m, max_rotation_rad)
    flag = 1.0 if done else 0.0
    return np.concatenate([clipped.translation, clipped.rotation, [flag]])


def read_events(task_directory):
    """All events of a task record, in order."""
    events = []
    path = Path(task_directory) / 'events.jsonl'
    for line in path.read_text().splitlines():
        events.append(json.loads(line))
    return events


def steps_from_events(events, max_translation_m, max_rotation_rad):
    """Steps from the 'answer' events of an expert task. Answers without an image are skipped."""
    steps = []
    for event in events:
        if event['event'] != 'answer':
            continue
        data = event['data']
        if not data.get('frame'):
            continue
        info = data['info']
        action = action_vector(
            info['expert_translation'], info['expert_rotation'], info['expert_done'],
            max_translation_m, max_rotation_rad)
        executed = action_vector(
            data['translation_m'], data['rotation_rad'], data['done'],
            max_translation_m, max_rotation_rad)
        steps.append(Step(
            frame=data['frame'],
            q=np.array(data['q'], dtype=float),
            tip_pose=np.array(data['tip_pose'], dtype=float).reshape(4, 4),
            action=action,
            executed=executed[:6],
            perturbed=bool(info['perturbed'])))
    return steps


def save_episode(folder, task_directory, steps, meta):
    """Write the episode folder. It is built as <folder>.tmp and renamed when complete."""
    folder = Path(folder)
    temporary = folder.with_name(folder.name + '.tmp')
    if temporary.exists():
        shutil.rmtree(temporary)
    temporary.mkdir(parents=True)
    for index, step in enumerate(steps):
        source = Path(task_directory) / (step.frame + '.jpg')
        image = np.asarray(Image.open(source).convert('RGB'))
        Image.fromarray(resize_image(image)).save(
            temporary / f'img_{index:03d}.jpg', quality=JPEG_QUALITY)
    np.savez(
        temporary / 'episode.npz',
        joints=np.stack([step.q for step in steps]),
        tip_pose=np.stack([step.tip_pose for step in steps]),
        action=np.stack([step.action for step in steps]),
        executed=np.stack([step.executed for step in steps]),
        perturbed=np.array([step.perturbed for step in steps]))
    meta = dict(meta, num_steps=len(steps))
    (temporary / 'meta.json').write_text(json.dumps(meta, indent=2))
    if folder.exists():
        shutil.rmtree(folder)
    temporary.rename(folder)


def load_episode(folder):
    """Arrays, meta and image paths of a saved episode."""
    folder = Path(folder)
    arrays = dict(np.load(folder / 'episode.npz'))
    meta = json.loads((folder / 'meta.json').read_text())
    images = sorted(folder.glob('img_*.jpg'))
    return arrays, meta, images
