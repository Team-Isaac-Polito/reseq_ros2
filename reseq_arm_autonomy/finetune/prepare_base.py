"""Make a local copy of lerobot/smolvla_base whose config matches our dataset.

The base model expects 3 cameras of 256x256, a 6 value state and a 6 value action. Ours
is one wrist camera (256x192), a 15 value state and a 7 value action. The weights do not
depend on these shapes (the state and action are padded to 32 inside the model), so only
config.json changes. The weights are linked, not copied.

Usage: python prepare_base.py --out ~/arm_finetune/base_smolvla [--chunk-size 10]
"""

import argparse
import json
import os
from pathlib import Path

from huggingface_hub import snapshot_download

STATE_DIM = 15
ACTION_DIM = 7
IMAGE_SHAPE = [3, 192, 256]


def our_features(config):
    config['input_features'] = {
        'observation.state': {'type': 'STATE', 'shape': [STATE_DIM]},
        'observation.images.camera1': {'type': 'VISUAL', 'shape': IMAGE_SHAPE},
    }
    config['output_features'] = {'action': {'type': 'ACTION', 'shape': [ACTION_DIM]}}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', required=True)
    parser.add_argument('--chunk-size', type=int, default=10)
    args = parser.parse_args()
    out = Path(args.out).expanduser()
    out.mkdir(parents=True, exist_ok=True)
    source = Path(snapshot_download('lerobot/smolvla_base'))
    for item in source.iterdir():
        link = out / item.name
        if item.name == 'config.json' or link.exists():
            continue
        os.symlink(item.resolve(), link)
    config = json.loads((source / 'config.json').read_text())
    our_features(config)
    config['chunk_size'] = args.chunk_size
    config['n_action_steps'] = args.chunk_size
    config['push_to_hub'] = False
    (out / 'config.json').write_text(json.dumps(config, indent=2))
    print(f'base model prepared in {out}')


if __name__ == '__main__':
    main()
