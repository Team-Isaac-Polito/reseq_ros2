"""Per task records: events as JSON lines and a wrist frame for every step."""

import json
import time
from pathlib import Path

IMAGE_QUALITY = 85


class TaskRecord:
    def __init__(self, directory):
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=False)
        self.file = (self.directory / 'events.jsonl').open('a')
        self.images = 0

    def event(self, kind, data):
        if self.file is None:
            return
        record = {'event': kind, 'wall_s': time.time(), 'data': data}
        try:
            self.file.write(json.dumps(record, allow_nan=False) + '\n')
            self.file.flush()
        except (OSError, ValueError):
            # A full disk or a NaN must not stop the arm controller.
            self.file = None

    def save_image(self, image, name):
        from PIL import Image

        path = self.directory / f'{name}.jpg'
        Image.fromarray(image).save(path, quality=IMAGE_QUALITY)
        self.images += 1
        return str(path)

    def close(self):
        if self.file is not None:
            self.file.close()
            self.file = None
