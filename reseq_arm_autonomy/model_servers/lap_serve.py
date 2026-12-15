"""Serve LAP-3B on 127.0.0.1 with the openpi websocket protocol.

Same as the LAP repo's scripts/serve_policy.py, but bound to localhost only (the stock
script binds 0.0.0.0, which is open to other users of a shared node).
Run it with the LAP environment, from the LAP checkout (it reads checkpoints/lap).
"""

import argparse
import logging
import sys
from pathlib import Path

LAP_ROOT = Path.home() / 'arm_zero_shot' / 'lap'
sys.path.insert(0, str(LAP_ROOT / 'scripts'))

import serve_policy
from openpi.serving import websocket_policy_server


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--mode', choices=['flow', 'ar'], default='flow',
                        help='flow: action expert chunks. ar: language action text')
    parser.add_argument('--port', type=int, required=True)
    options = parser.parse_args()
    env = serve_policy.EnvMode.LAP
    if options.mode == 'ar':
        env = serve_policy.EnvMode.LAP_AR
    policy = serve_policy.create_policy(serve_policy.Args(env=env, port=options.port))
    logging.getLogger('lap_serve').info(
        'LAP-3B ready in %s mode on 127.0.0.1:%d', options.mode, options.port)
    server = websocket_policy_server.WebsocketPolicyServer(
        policy=policy, host='127.0.0.1', port=options.port, metadata=policy.metadata)
    server.serve_forever()


if __name__ == '__main__':
    logging.basicConfig(level=logging.INFO, force=True)
    main()
