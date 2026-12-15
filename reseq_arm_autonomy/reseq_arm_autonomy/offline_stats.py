"""Numbers for the offline model check. No ROS."""

import numpy as np


def cosine(a, b):
    """Cosine of the angle between two vectors, None if one of them is zero."""
    size = float(np.linalg.norm(a) * np.linalg.norm(b))
    if size < 1e-9:
        return None
    return float(np.dot(a, b) / size)


def summarize(results):
    """Mean cosine and share of positive cosines for every setting."""
    summary = {}
    for result in results:
        for answer in result['answers']:
            key = '/'.join(answer['setting'])
            entry = summary.setdefault(key, {'cosines': [], 'errors': 0, 'latency_s': []})
            value = answer.get('cosine_translation')
            if 'error' in answer:
                entry['errors'] += 1
            elif value is not None:
                entry['cosines'].append(value)
                entry['latency_s'].append(answer['latency_s'])
    for entry in summary.values():
        values = entry.pop('cosines')
        latencies = entry.pop('latency_s')
        entry['n'] = len(values)
        entry['mean_cosine'] = float(np.mean(values)) if values else None
        entry['share_positive'] = float(np.mean([v > 0 for v in values])) if values else None
        entry['mean_latency_s'] = float(np.mean(latencies)) if latencies else None
    return summary
