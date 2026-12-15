"""Sum up the SmolVLA evaluation runs of eval_visit.sh into one table. Run on the VM.

Folder names look like 20261214-130808-smolvla-inspect-approach-<label>-<variant>.
Usage: python3 summarize_eval.py <label> [<label> ...] --held-out v10 v11
"""

import argparse
import json
from pathlib import Path

EVAL_DIR = Path.home() / '.local/state/reseq/arm/eval'


def load_trials(label):
    """Every trial of one model label: (task, scene, success, failure reason)."""
    trials = []
    for folder in sorted(EVAL_DIR.glob(f'*-smolvla-*-approach-{label}-v*')):
        scene = folder.name.rsplit('-', 1)[1]
        results_file = folder / 'results.json'
        if not results_file.exists():
            continue
        for result in json.loads(results_file.read_text())['results']:
            trials.append((result['task'], scene, result['success'], why_failed(result)))
    return trials


def why_failed(result):
    """A short reason for a trial that did not succeed."""
    if result['success']:
        return ''
    end = result['end_reason']
    if end.startswith('done'):
        return f'stopped {result["best_distance_m"] * 1000:.0f} mm off, no sustained contact'
    return end


def summarize(label, held_out):
    trials = load_trials(label)
    for task in ('inspect', 'touch'):
        for name, wanted in (('training scenes', False), ('held-out scenes', True)):
            chosen = [t for t in trials if t[0] == task and (t[1] in held_out) == wanted]
            if not chosen:
                continue
            wins = sum(1 for t in chosen if t[2])
            reasons = set()
            for trial in chosen:
                if trial[3]:
                    reasons.add(trial[3])
            print(f'{label:6} {task:8} {name:16} {wins}/{len(chosen)}  {"; ".join(sorted(reasons))}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('labels', nargs='+')
    parser.add_argument('--held-out', nargs='*', default=['v10', 'v11'])
    args = parser.parse_args()
    for label in args.labels:
        summarize(label, args.held_out)


if __name__ == '__main__':
    main()
