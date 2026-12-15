"""Serve pi05_droid on 127.0.0.1 with the openpi websocket protocol.

Uses openpi directly (the LAP configs do not contain pi05_droid). The checkpoint comes from
the openpi cache, filled by fetch_pi05.py. Run it with the LAP environment.
"""

import argparse
import logging

from openpi.policies import policy_config
from openpi.serving import websocket_policy_server
from openpi.training import config as train_config

CHECKPOINT = 'gs://openpi-assets/checkpoints/pi05_droid'


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--port', type=int, required=True)
    options = parser.parse_args()
    config = train_config.get_config('pi05_droid')
    policy = policy_config.create_trained_policy(config, CHECKPOINT)
    logging.getLogger('pi05_serve').info(
        'pi05_droid ready on 127.0.0.1:%d', options.port)
    server = websocket_policy_server.WebsocketPolicyServer(
        policy=policy, host='127.0.0.1', port=options.port, metadata=policy.metadata)
    server.serve_forever()


if __name__ == '__main__':
    logging.basicConfig(level=logging.INFO, force=True)
    main()
