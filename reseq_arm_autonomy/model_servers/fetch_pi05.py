"""Download the openpi pi05_droid checkpoint over https (gsutil is not installed).

The files go to the openpi cache, where openpi looks before it tries gsutil:
<cache>/openpi-assets/checkpoints/pi05_droid/...
Usage: python fetch_pi05.py <openpi cache directory>
"""

import json
import sys
import urllib.parse
import urllib.request
from pathlib import Path

BUCKET = 'openpi-assets'
PREFIX = 'checkpoints/pi05_droid/'
LIST_URL = 'https://storage.googleapis.com/storage/v1/b/%s/o?prefix=%s&maxResults=1000%s'
FILE_URL = 'https://storage.googleapis.com/%s/%s'


def list_objects():
    names = []
    token = ''
    while True:
        url = LIST_URL % (BUCKET, urllib.parse.quote(PREFIX), token)
        with urllib.request.urlopen(url, timeout=60) as reply:
            data = json.load(reply)
        names += [(item['name'], int(item['size'])) for item in data.get('items', [])]
        if 'nextPageToken' not in data:
            return names
        token = '&pageToken=' + urllib.parse.quote(data['nextPageToken'])


def download(name, size, root):
    target = root / BUCKET / name
    if target.exists() and target.stat().st_size == size:
        return
    target.parent.mkdir(parents=True, exist_ok=True)
    partial = target.with_name(target.name + '.partial')
    url = FILE_URL % (BUCKET, urllib.parse.quote(name))
    with urllib.request.urlopen(url, timeout=120) as reply, open(partial, 'wb') as out:
        while True:
            block = reply.read(1 << 22)
            if not block:
                break
            out.write(block)
    partial.rename(target)


def main():
    root = Path(sys.argv[1])
    objects = [(name, size) for name, size in list_objects() if not name.endswith('/')]
    total = sum(size for _, size in objects)
    print(f'{len(objects)} files, {total / 1e9:.1f} GB', flush=True)
    for index, (name, size) in enumerate(objects):
        download(name, size, root)
        print(f'{index + 1}/{len(objects)} {name}', flush=True)
    print('done', flush=True)


if __name__ == '__main__':
    main()
