"""Ring calibration: learn where the markers are on the circle, and where the car is right now (no ROS).

The car drives the indoor roundabout at a steady speed, so position on the ring is time:
- one full circle = START seen to START seen again (the "period");
- a marker confirmed `dt` seconds after START sits `dt / period` of the way round (counterclockwise);
- averaged over laps (circular mean, so 0.98 and 0.02 average to 0.0, not 0.5).

Live car position: the most recent marker passed (START, or a marker whose spot has been learned) plus
the time since then divided by the period. Fractions here are RELATIVE TO START (START = 0); the GUI
adds START's spot on its map (the map's own positions are fractions of the drawn loop).

Used by race_gui_node (fed with /race/checkpoint, the detector's confirmed sightings) and by the
laptop test server.
"""
import json
import math
import os
import threading
import time

from race_checkpoints_pkg.track_layout import LayoutError, validate

START = 'START'
DEFAULT_POS = {'START': 0.0, 'A': 0.25, 'B': 0.5, 'C': 0.75, 'GOAL': 0.95}   # same as the page's defaults


def circ_mean(fracs):
    """Circular mean of fractions in [0, 1) -> (mean, spread); spread is a circular std in fractions."""
    x = sum(math.cos(2 * math.pi * f) for f in fracs) / len(fracs)
    y = sum(math.sin(2 * math.pi * f) for f in fracs) / len(fracs)
    r = min(math.hypot(x, y), 1.0)
    mean = (math.atan2(y, x) / (2 * math.pi)) % 1.0
    spread = math.sqrt(-2.0 * math.log(r)) / (2 * math.pi) if r > 1e-9 else 0.5
    return mean, spread


class RingCalibrator:
    """Thread-safe. `path` (optional) keeps what was learned across restarts."""

    def __init__(self, path=None, min_period_s=2.0, max_period_s=120.0, keep=12):
        self.path, self.min_p, self.max_p, self.keep = path, min_period_s, max_period_s, keep
        self.lock = threading.Lock()
        self.periods, self.samples = [], {}       # [s], {label: [frac rel. START]}
        self.last_start = None                     # time START was last seen
        self.pending = []                          # [(label, t)] since that START
        self.warmup = True                         # this circle began from a standstill: don't learn from it
        self.fix = None                            # (label, t): last marker passed (for the car position)
        self.version = 0
        self.load_error = None
        if path:
            self._load()

    # ------------------------------------------------------------------ persistence
    def _load(self):
        if not os.path.exists(self.path):
            return
        try:
            with open(self.path, encoding='utf-8') as f:
                d = json.load(f)
            self.periods = [float(p) for p in d.get('periods', [])][-self.keep:]
            self.samples = {str(k): [float(x) % 1.0 for x in v][-self.keep:] for k, v in d.get('samples', {}).items()}
        except (OSError, ValueError, TypeError, AttributeError) as e:
            self.load_error = f'Could not read {self.path}: {e}'
            self.periods, self.samples = [], {}

    def _save(self):
        if not self.path:
            return
        os.makedirs(os.path.dirname(self.path) or '.', exist_ok=True)
        tmp = self.path + '.tmp'
        with open(tmp, 'w', encoding='utf-8') as f:
            json.dump({'periods': self.periods, 'samples': self.samples}, f, indent=2)
        os.replace(tmp, self.path)

    # ------------------------------------------------------------------ input
    def on_marker(self, label, t):
        label = str(label).upper()
        with self.lock:
            if label == START:
                rolling = False
                if self.last_start is not None:
                    p = t - self.last_start
                    med = self.period()
                    too_long = p > self.max_p or (med is not None and p > 1.5 * med)   # stopped / START missed
                    if p < self.min_p:                         # START seen twice in a row: same pass
                        self.fix = (label, t)
                        return
                    rolling = not too_long
                    if rolling and self.warmup:                # first circle after a standing start: slow
                        self.warmup = False
                    elif rolling:                              # one clean circle: learn from it
                        self.periods = (self.periods + [p])[-self.keep:]
                        for lbl, ts in self.pending:
                            f = (ts - self.last_start) / p
                            if 0.0 < f < 1.0:
                                self.samples[lbl] = (self.samples.get(lbl, []) + [f])[-self.keep:]
                        self.version += 1
                        self._save()
                if not rolling:
                    self.warmup = True
                self.last_start, self.pending = t, []
            elif self.last_start is not None:
                self.pending.append((label, t))
            self.fix = (label, t)

    def reset(self):
        with self.lock:
            self.periods, self.samples, self.pending = [], {}, []
            self.last_start = self.fix = None
            self.warmup = True
            self.version += 1
            self._save()

    # ------------------------------------------------------------------ output
    def period(self):
        if not self.periods:
            return None
        s = sorted(self.periods)
        return s[len(s) // 2]

    def learned(self):
        out = {START: {'frac': 0.0, 'n': len(self.periods), 'spread': 0.0}} if self.periods else {}
        for lbl, fr in self.samples.items():
            if lbl != START and fr:
                m, sp = circ_mean(fr)
                out[lbl] = {'frac': round(m, 4), 'n': len(fr), 'spread': round(sp, 4)}
        return out

    def car(self, t):
        """{'frac' (rel. START), 'from', 'since_s'} or None (no circle timed yet / no recent marker)."""
        p, learned = self.period(), self.learned()
        if p is None or self.fix is None or self.fix[0] not in learned:
            return None
        since = t - self.fix[1]
        if since < 0 or since > 1.25 * p:               # missed markers or the car stopped: don't guess
            return None
        return {'frac': round((learned[self.fix[0]]['frac'] + since / p) % 1.0, 4),
                'from': self.fix[0], 'since_s': round(since, 2)}

    def status(self, t):
        with self.lock:
            p = self.period()
            return {'period_s': round(p, 2) if p else None, 'circles': len(self.periods),
                    'learned': self.learned(), 'car': self.car(t), 'version': self.version}


def suggest_layout(current, labels, learned):
    """Map positions (fractions of the drawn loop) with the learned markers moved to where they were
    seen, measured from START's spot on the map (START itself stays). Markers never seen keep their
    spot if that still fits the lap order, else are spread evenly between their neighbours.
    Returns (positions, moved_labels); raises LayoutError if the learned order contradicts the lap order."""
    if not labels or labels[0] != START:
        raise LayoutError('the first marker must be START')
    s0 = float(current.get(START, 0.0))
    rel = {lbl: (float(current[lbl]) - s0) % 1.0 for lbl in labels if lbl in current}
    rel[START] = 0.0
    seen = {lbl: learned[lbl]['frac'] for lbl in labels[1:] if lbl in learned}
    fixed = [(0.0, START)] + sorted((f, lbl) for lbl, f in seen.items())
    order = [lbl for _, lbl in fixed]
    if order != [lbl for lbl in labels if lbl in order]:
        raise LayoutError('the learned positions are not in lap order (' + ' → '.join(order)
                          + '): drive more circles, or clear and learn again')
    out = {START: 0.0, **seen}
    idx = [i for i, lbl in enumerate(labels) if lbl in out] + [len(labels)]
    for a, b in zip(idx, idx[1:]):                       # unseen markers between two known ones
        lo = out[labels[a]]
        hi = out[labels[b]] if b < len(labels) else 1.0
        gap = labels[a + 1:b]
        keep = [rel.get(lbl) for lbl in gap]
        if all(k is not None and lo < k < hi for k in keep) and keep == sorted(keep):
            out.update(zip(gap, keep))
        else:
            for k, lbl in enumerate(gap, 1):
                out[lbl] = lo + (hi - lo) * k / (len(gap) + 1)
    positions = {lbl: round((s0 + out[lbl]) % 1.0, 5) for lbl in labels}
    return validate(positions, labels), sorted(seen)


def handle_calib(calib, layout, path, labels, race):
    """POST /calib/apply: save the learned marker spots as the map layout. POST /calib/reset: forget them.
    Returns (http code, reply)."""
    if path.startswith('/calib/reset'):
        calib.reset()
        return 200, {'ok': True}
    if not path.startswith('/calib/apply'):
        return 404, {'error': 'not found'}
    if race and race.get('state') == 'racing':
        return 409, {'error': 'The race is running: marker positions are locked until it ends.'}
    return apply_learned(calib, layout, labels)


def apply_learned(calib, layout, labels):
    """Moves the map's markers to where the car saw them (START stays put). Returns (http code, reply).
    Also called automatically after every timed circle (auto-place), even mid-race."""
    learned = calib.status(time.time())['learned']
    if len(learned) < 2:
        return 400, {'error': 'Nothing learned yet: drive at least one full circle (START to START).'}
    current = layout.get()['positions'] or {k: v for k, v in DEFAULT_POS.items() if k in labels}
    try:
        positions, moved = suggest_layout(current, labels, learned)
        reply = layout.save(positions, labels)
    except (LayoutError, KeyError) as e:
        return 400, {'error': str(e).strip("'")}
    return 200, dict(reply, moved=moved)
