"""Convert the raw expert episodes (see reseq_arm_autonomy/episodes.py) to a LeRobotDataset.

Runs on the HPC, inside the LeRobot environment, with the package copy on PYTHONPATH:
  PYTHONPATH=~/arm_finetune/src python convert_to_lerobot.py --raw ~/arm_finetune/raw \
      --out ~/arm_finetune/data/isaac_arm_v1
The raw folder holds batch folders, each with episode folders (episode.npz, meta.json, jpegs).
Images stay images (no video): the dataset is small and the frames are already JPEG.
"""

import argparse
import json
import shutil
from pathlib import Path

import numpy as np
from lerobot.datasets.lerobot_dataset import LeRobotDataset
from PIL import Image

from reseq_arm_autonomy import episodes, model_inputs

IMAGE_KEY = 'observation.images.camera1'
FPS = 10
ACTION_NAMES = ['dx', 'dy', 'dz', 'rx', 'ry', 'rz', 'done']


def features():
    width, height = episodes.IMAGE_SIZE
    return {
        IMAGE_KEY: {'dtype': 'image', 'shape': (height, width, 3),
                    'names': ['height', 'width', 'channels']},
        'observation.state': {'dtype': 'float32', 'shape': (model_inputs.STATE_DIM,),
                              'names': None},
        'action': {'dtype': 'float32', 'shape': (episodes.ACTION_DIM,), 'names': ACTION_NAMES},
    }


def episode_folders(raw, skip_variants, touch_min_seed=0):
    """All finished episode folders, in a fixed order. Temporary folders are ignored.

    Touch episodes from batches with a seed below touch_min_seed are left out (the Touch
    setup changed, so older Touch data no longer matches).
    """
    folders = []
    for meta_path in sorted(Path(raw).glob('*/*/meta.json')):
        folder = meta_path.parent
        if folder.name.endswith('.tmp'):
            continue
        meta = json.loads(meta_path.read_text())
        if meta['variant'] in skip_variants:
            continue
        batch_seed = int(folder.parent.name.split('_')[-1])
        if meta['task'] == 'touch' and batch_seed < touch_min_seed:
            continue
        folders.append(folder)
    return folders


def add_episode(dataset, folder):
    arrays, meta, images = episodes.load_episode(folder)
    for index, image_path in enumerate(images):
        state = model_inputs.state_vector(arrays['joints'][index], arrays['tip_pose'][index])
        dataset.add_frame({
            IMAGE_KEY: np.asarray(Image.open(image_path).convert('RGB')),
            'observation.state': state.astype(np.float32),
            'action': arrays['action'][index].astype(np.float32),
            'task': meta['instruction'],
        })
    dataset.save_episode()
    return meta


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--raw', required=True)
    parser.add_argument('--out', required=True, help='dataset folder, must not exist yet')
    parser.add_argument('--max-episodes', type=int, default=0)
    parser.add_argument('--skip-variants', nargs='*', default=['dexterity_v10', 'dexterity_v11'])
    parser.add_argument('--touch-min-seed', type=int, default=0,
                        help='skip Touch episodes from batches with a lower seed')
    args = parser.parse_args()
    out = Path(args.out).expanduser()
    if out.exists():
        shutil.rmtree(out)
    folders = episode_folders(
        Path(args.raw).expanduser(), set(args.skip_variants), args.touch_min_seed)
    if args.max_episodes:
        folders = folders[:args.max_episodes]
    dataset = LeRobotDataset.create(
        repo_id=f'local/{out.name}', fps=FPS, features=features(), root=out,
        robot_type='rese_q_arm', use_videos=False)
    sources = []
    for folder in folders:
        meta = add_episode(dataset, folder)
        sources.append({'folder': folder.name, 'task': meta['task'], 'variant': meta['variant']})
    dataset.finalize()
    (out.parent / f'{out.name}_sources.json').write_text(json.dumps(sources, indent=1))
    print(f'converted {len(folders)} episodes into {out}')


if __name__ == '__main__':
    main()
