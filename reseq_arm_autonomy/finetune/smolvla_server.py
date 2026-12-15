"""HTTP server for the fine-tuned SmolVLA. Runs on the HPC, binds 127.0.0.1 only.

POST /act   {"image": <base64 JPEG>, "state": [15 numbers], "task": "..."}
            -> {"action": [7 numbers], "infer_ms": 123.0}
The action is the first action of the predicted chunk, in the units of training (metres,
radians, done flag). The robot side clips it like any other model move.
Start:  python smolvla_server.py --checkpoint <run>/checkpoints/last/pretrained_model --port 20123
"""

import argparse
import base64
import io
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np
import torch
from lerobot.policies.factory import make_pre_post_processors
from lerobot.policies.smolvla.modeling_smolvla import SmolVLAPolicy
from PIL import Image

IMAGE_KEY = 'observation.images.camera1'
STATE_KEY = 'observation.state'


class Runner:
    """The policy with its processors. One request at a time."""

    def __init__(self, checkpoint, device):
        self.device = device
        self.policy = SmolVLAPolicy.from_pretrained(checkpoint).to(device).eval()
        self.preprocess, self.postprocess = make_pre_post_processors(
            self.policy.config, pretrained_path=checkpoint,
            preprocessor_overrides={'device_processor': {'device': device}})
        self.lock = threading.Lock()

    def act(self, jpeg_bytes, state, task):
        image = np.asarray(Image.open(io.BytesIO(jpeg_bytes)).convert('RGB'))
        tensor = torch.from_numpy(image).permute(2, 0, 1).float() / 255.0
        observation = {
            IMAGE_KEY: tensor,
            STATE_KEY: torch.tensor(state, dtype=torch.float32),
            'task': task,
        }
        started = time.monotonic()
        with self.lock, torch.inference_mode():
            batch = self.preprocess(observation)
            chunk = self.policy.predict_action_chunk(batch)
            action = self.postprocess(chunk[:, 0])
        values = action.reshape(-1).float().cpu().numpy()
        return [float(v) for v in values], (time.monotonic() - started) * 1000.0


def make_handler(runner):
    class Handler(BaseHTTPRequestHandler):
        def do_POST(self):
            try:
                length = int(self.headers['Content-Length'])
                body = json.loads(self.rfile.read(length))
                jpeg = base64.b64decode(body['image'])
                action, infer_ms = runner.act(jpeg, body['state'], body['task'])
                reply = json.dumps({'action': action, 'infer_ms': infer_ms}).encode()
                self.send_response(200)
            except Exception as exc:  # noqa: BLE001 - any failure becomes an error reply
                reply = json.dumps({'error': str(exc)}).encode()
                self.send_response(500)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(reply)))
            self.end_headers()
            self.wfile.write(reply)

        def log_message(self, format, *args):
            pass

    return Handler


def warm_up(runner):
    """One call at start, so that the first real call is not slow."""
    blank = io.BytesIO()
    Image.new('RGB', (256, 192), (90, 90, 90)).save(blank, format='JPEG')
    action, infer_ms = runner.act(blank.getvalue(), [0.0] * 15, 'warm up')
    print(f'warm-up answer {action} in {infer_ms:.0f} ms', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--checkpoint', required=True)
    parser.add_argument('--port', type=int, required=True)
    parser.add_argument('--device', default='cuda')
    args = parser.parse_args()
    runner = Runner(args.checkpoint, args.device)
    warm_up(runner)
    server = ThreadingHTTPServer(('127.0.0.1', args.port), make_handler(runner))
    print(f'SmolVLA ready on http://127.0.0.1:{args.port}', flush=True)
    server.serve_forever()


if __name__ == '__main__':
    main()
