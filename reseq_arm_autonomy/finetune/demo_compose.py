"""Cut the demo video from the clips of demo_clip.sh. Run on the VM (ffmpeg is there).

Per clip: the third-person camera on the left, the wrist camera frames of the same trial on the
right (each frame shown from the moment the model saw it), a text label below.
Usage: python3 demo_compose.py --out demo.mp4 inspect_ok1="Inspect, success" touch_ok1="Touch"
"""

import argparse
import json
import subprocess
from pathlib import Path

import demo_overlay
from PIL import Image

from reseq_arm_autonomy import demo_tools, layout, trials

RAW = Path.home() / 'demo_raw'
TASKS = Path.home() / '.local/state/reseq/arm/tasks'
FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'
HEIGHT = 540
# Seconds of the screen recording kept before the first and after the last wrist frame.
LEAD_S = 3.0
TAIL_S = 5.0
# The sim runs slower than real time; the clips are played this many times faster.
SPEEDUP = 3.0


def trial_task_id(name):
    """The manager task id of the trial, from the results file named in the eval log."""
    for line in (RAW / f'{name}.eval.log').read_text().splitlines():
        if line.startswith('results:'):
            folder = Path(line.split(':', 1)[1].strip())
            results = json.loads((folder / 'results.json').read_text())
            return results['results'][0]['task_id'], results['results'][0]['success']
    raise RuntimeError(f'no results line in the eval log of {name}')


def frame_times(task_id, start_epoch):
    """(frame paths, seconds after the video start) for every answer of the task."""
    folder = TASKS / task_id
    paths = []
    times = []
    for line in (folder / 'events.jsonl').read_text().splitlines():
        event = json.loads(line)
        if event['event'] == 'answer' and event['data'].get('frame'):
            paths.append(str(folder / (event['data']['frame'] + '.jpg')))
            times.append(event['wall_s'] - start_epoch)
    return paths, times


def video_from_frames(path_list, times, duration, out):
    """Write a video that shows each frame from its time until the next one."""
    listing = demo_tools.concat_listing(path_list, demo_tools.frame_durations(times, duration))
    list_path = out.with_suffix('.txt')
    list_path.write_text(listing)
    subprocess.run(
        ['ffmpeg', '-y', '-loglevel', 'error', '-f', 'concat', '-safe', '0', '-i', str(list_path),
         '-vf', 'fps=15,format=yuv420p', '-c:v', 'libx264', '-preset', 'veryfast', str(out)],
        check=True)


def wrist_video(name, paths, times, duration):
    """Write <name>.wrist.mp4: black until the first frame, then the frames in time."""
    black = RAW / 'black.jpg'
    Image.new('RGB', (640, 480), (0, 0, 0)).save(black)
    out = RAW / f'{name}.wrist.mp4'
    video_from_frames([str(black)] + paths, [0.0] + times, duration, out)
    return out


def overlay_scene(name):
    """Draw the target ring and the inset on the frames; returns the folder."""
    task, seed, style = (RAW / f'{name}.meta').read_text().split()
    planned = trials.make_trials(task, 1, int(seed), 'approach')[0]
    target = layout.find_target(planned.target)
    radius = 0.01 if task == 'touch' else 0.04
    pose = demo_tools.camera_pose_for(task, int(seed), style)
    folder = RAW / f'{name}.overlay'
    demo_overlay.overlay_frames(
        RAW / f'{name}.frames', folder, pose, target.position, radius, False)
    return folder


def scene_frames(name):
    """(frame paths, epoch seconds) of the demo camera with the overlay, in time order."""
    paths = sorted(overlay_scene(name).glob('*.jpg'))
    times = [int(path.stem) / 1000.0 for path in paths]
    return [str(path) for path in paths], times


def compose_clip(name, label, speed):
    task_id, success = trial_task_id(name)
    scene_paths, scene_times = scene_frames(name)
    # Video time zero is the first camera frame.
    zero = scene_times[0]
    duration = scene_times[-1] - zero + 0.1
    screen = RAW / f'{name}.scene.mp4'
    video_from_frames(scene_paths, [value - zero for value in scene_times], duration, screen)
    paths, times = frame_times(task_id, zero)
    # Cut the long set-up part away: keep a few seconds around the model's steps.
    cut = max(0.0, times[0] - LEAD_S)
    duration = min(duration, times[-1] + TAIL_S) - cut
    times = [value - cut for value in times]
    wrist = wrist_video(name, paths, times, duration)
    # Colons must be escaped inside drawtext.
    text = f'{label} ({speed:g}x speed)'.replace(':', '\\:')
    graph = (f'[0:v]setpts=PTS/{speed},scale=-2:{HEIGHT}[a];'
             f'[1:v]setpts=PTS/{speed},scale=-2:{HEIGHT}[b];'
             f'[a][b]hstack,scale=1280:-2,'
             f"drawtext=fontfile={FONT}:text='{text}':fontcolor=white:fontsize=26:"
             'box=1:boxcolor=black@0.6:boxborderw=8:x=20:y=h-th-20')
    out = RAW / f'{name}.clip.mp4'
    subprocess.run(
        ['ffmpeg', '-y', '-loglevel', 'error', '-ss', f'{cut:.2f}', '-i', str(screen),
         '-i', str(wrist),
         '-filter_complex', graph, '-t', f'{duration / speed:.2f}', '-r', '15', '-c:v', 'libx264',
         '-crf', '27', '-preset', 'medium', '-pix_fmt', 'yuv420p', str(out)], check=True)
    print(f'{name}: success={success}, {duration / speed:.0f} s')
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', required=True)
    parser.add_argument('--speed', type=float, default=SPEEDUP)
    parser.add_argument('clips', nargs='+', help='name="label" pairs')
    args = parser.parse_args()
    outputs = []
    for item in args.clips:
        name, label = item.split('=', 1)
        outputs.append(compose_clip(name, label, args.speed))
    listing = RAW / 'all.txt'
    listing.write_text(''.join(f"file '{path}'\n" for path in outputs))
    subprocess.run(
        ['ffmpeg', '-y', '-loglevel', 'error', '-f', 'concat', '-safe', '0', '-i', str(listing),
         '-c', 'copy', args.out], check=True)
    print(f'wrote {args.out}')


if __name__ == '__main__':
    main()
