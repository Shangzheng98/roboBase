"""Offline image measurements -> vehicle tracks. No synthetic labels or scenario parameters."""
from math import atan2, cos, hypot, pi, remainder, sin
from statistics import median

QUARTER = pi/2
GAP = 12  # half a second at 24 Hz; never fill either end of a clip


def single_panel(points):
    """Use only the historical four outer corners with the same calibrated rig."""
    if len(points) != 4:
        return []
    tl, tr, br, bl = points
    x, y = ((sum(p[k] for p in points)/4 - b) / s
            for k, b, s in [(0, 320, 3), (1, 186, 1.5)])
    dx, dy = ((tr[k] + br[k] - tl[k] - bl[k])/(2*s)
              for k, s in [(0, 3), (1, 1.5)])
    if dx <= 0:
        return []
    yaw = atan2(-dy, dx)
    return [(x - 25*sin(yaw), y - 25*cos(yaw), yaw)]


def _associate(history, now, poses):
    # Resolve shortest compatible edges first. A track can never consume two fits.
    edges = []
    for track_id, rows in enumerate(history):
        prev, x, y, _ = rows[-1]
        elapsed = now - prev
        if elapsed > GAP+1:
            continue
        for j, (xx, yy, _) in enumerate(poses):
            distance = hypot(xx-x, yy-y)
            if distance <= 12 + 2.5 * elapsed:
                edges.append((distance + 1.5*(elapsed-1), track_id, j))
    assigned = {}
    used = set()
    for _, track_id, index in sorted(edges):
        if track_id not in used and index not in assigned:
            assigned[index] = track_id
            used.add(track_id)
    for index, (x, y, yaw) in enumerate(poses):
        if index not in assigned:
            history.append([(now, x, y, yaw)])
        else:
            rows = history[assigned[index]]
            before = rows[-1][3]
            rows.append((now, x, y, before + remainder(yaw-before, QUARTER)))


def _local_center(rows, row):
    # Symmetric smoothing on actual samples only. Never average distinct IDs.
    # Keep endpoints intact, in particular at the edge of a dropout.
    n, x, y, a = row
    pairs = [(rows[n-k], rows[n+k]) for k in (1, 2) if n-k in rows and n+k in rows]
    if not pairs:
        return x, y, a
    def smooth(index):
        mid = row[index]
        estimates = [(l[index]+r[index])/2 for l, r in pairs]
        return (2*mid + sum(estimates)) / (2+len(estimates))
    # Preserve measured angles at a reversal instead of blending opposite slopes.
    angle = a if any((a-l[3])*(r[3]-a) < 0 for l, r in pairs) else smooth(3)
    return smooth(1), smooth(2), angle


def _unwrap_gap(rows, t, n):
    """Choose an equivalent 90° phase using adjacent observed angular changes.

    Use the median of short runs to reduce pixel jitter. Two consistent sides
    are preferable. A lone direct observation between two gaps may leave us
    only one side. In that case require at least two mutually consistent steps.
    """
    trends = []
    for k, step in ((t, -1), (n, 1)):
        increments = []
        for _ in range(4):
            if k+step not in rows:
                break
            increments.append(step*(rows[k+step][3]-rows[k][3]))
            k += step
        if len(increments)>=2 and max(increments)-min(increments)<.15:
            trends.append(median(increments))
    angle = rows[n][3]-rows[t][3]
    if not trends or max(trends)-min(trends)>.12:
        return 0
    return QUARTER*round((median(trends)*(n-t)-angle)/QUARTER)


def tracks(measurements, refine):
    """Group pose lists into [id,x,y,yaw,observed]. Angles have no absolute plate ID."""
    history = []
    output = [[] for _ in measurements]
    for now, poses in enumerate(measurements):
        _associate(history, now, poses)
    for ident, observations in enumerate(history, 1):
        rows = {r[0]: r for r in observations}
        previous = None
        offset = 0
        for row in observations:
            n = row[0]
            p = _local_center(rows, row) if refine else row[1:]
            if refine and previous is not None:
                t, left = previous
                if t+1 < n:
                    offset += _unwrap_gap(rows,t,n)
                    right = (p[0],p[1],p[2]+offset)
                    for k in range(t+1,n):
                        u = (k-t)/(n-t)
                        between = [a + u*(b-a) for a,b in zip(left,right)]
                        output[k].append([ident, *between, False])
            p = (p[0],p[1],p[2]+offset)
            output[n].append([ident, *p, True])
            previous = (n, p)
    return output
