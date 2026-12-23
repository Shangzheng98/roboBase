"""Score a completed replay. Ground truth is used here, never by the tracker."""
from itertools import product
from math import degrees, hypot, isfinite, pi, remainder

# A 25 cm body radius plus 5 cm tolerance keeps a plate-as-center baseline
# measurable. The tighter recovery limits below are separate demo criteria.
GATE_CM = 30.0
GOOD_CM = 5.0
GOOD_DEG = 5.0
GOOD_FRAMES = 3


def _match(truth, tracks, last):
    """Exact assignment for at most two bodies, including unmatched choices."""
    if len(truth) > 2:
        raise ValueError("The replay supports up to two reference bodies")
    if len({t[0] for t in tracks}) != len(tracks) or any(t[0] is None for t in tracks):
        raise ValueError("Each track needs a distinct, non-null id in this frame")

    choices = []
    for x, y, _, _ in truth:
        row = [None]
        for track_id, tx, ty, yaw, observed in tracks:
            distance = hypot(x - tx, y - ty)
            if distance <= GATE_CM and isfinite(yaw):
                row.append((track_id, distance, yaw, observed))
        choices.append(row)

    def rank(assignment):
        matched = [m for m in assignment if m is not None]
        # Only break exact distance ties with direct observations and previous IDs.
        return (-len(matched), sum(m[1] for m in matched),
                -sum(bool(m[3]) for m in matched),
                -sum(m is not None and last.get(i) == m[0]
                     for i, m in enumerate(assignment)))

    candidates = (a for a in product(*choices)
                  if len(a) < 2 or None in a or a[0][0] != a[1][0])
    return min(candidates, key=rank)


def score(frames, key, reversal=None, fps=24):
    """Compare one track stream with stable, ordered [x, y, yaw, mask] references.

    Tracks are [id, x, y, yaw, observed]. Units are cm and radians. Assignment
    maximizes the number of matches, then minimizes total center distance.
    Every reference, even if occluded, enters both coverage denominators.
    'seen' counts direct matches, 'coverage' also includes interpolated matches.
    Error means weight each matched body-frame equally, including interpolation.
    Missing estimates produce null errors. Yaw wraps at 90° for identical faces.

    Each series row is [mean cm, mean degrees, switches, ids in reference order].
    Switches compare with the last matched ID, including across a gap. 'extra'
    counts unmatched estimates. Recovery is ms from the zero-based reversal frame
    to confirmation of three consecutive frames with every body observed directly
    within 5 cm and 5°. A single good frame cannot confirm sustained recovery.
    """
    if not isfinite(fps) or fps <= 0:
        raise ValueError("fps must be positive and finite")
    if reversal is not None and (not isinstance(reversal, int) or reversal < 0):
        raise ValueError("reversal must be a nonnegative frame index")

    series, last = [], {}
    total = matched = seen = switches = extra = streak = 0
    cm_sum = deg_sum = 0.0
    recovery = None
    for index, frame in enumerate(frames):
        truth, tracks = frame["truth"], frame[key]
        ids = [None] * len(truth)
        changes = count = 0
        cm = deg = 0.0
        good = bool(truth)
        for i, match in enumerate(_match(truth, tracks, last)):
            if match is None:
                good = False
                continue
            track_id, distance, yaw, observed = match
            error = abs(degrees(remainder(yaw - truth[i][2], pi / 2)))
            if i in last and last[i] != track_id:
                changes += 1
            ids[i] = last[i] = track_id
            count += 1
            cm += distance
            deg += error
            seen += bool(observed)
            if not observed or distance > GOOD_CM or error > GOOD_DEG + 1e-9:
                good = False

        total += len(truth)
        matched += count
        extra += len(tracks) - count
        switches += changes
        cm_sum += cm
        deg_sum += deg
        series.append([cm / count if count else None, deg / count if count else None,
                       changes, ids])
        if reversal is not None and index >= reversal and recovery is None:
            streak = streak + 1 if good else 0
            if streak >= GOOD_FRAMES:
                recovery = round(1000 * (index - reversal) / fps)

    return {"series": series, "cm": cm_sum / matched if matched else None,
            "deg": deg_sum / matched if matched else None,
            "seen": seen / total if total else 0.0,
            "coverage": matched / total if total else 0.0,
            "switches": switches, "extra": extra, "recovery": recovery}
