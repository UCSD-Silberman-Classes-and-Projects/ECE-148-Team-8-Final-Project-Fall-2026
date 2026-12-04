"""Pure-Python lap / checkpoint bookkeeping (no ROS imports, so it can be unit-tested anywhere).

Each lap: START -> A -> B -> C -> GOAL. START begins a lap (the first START begins the race),
GOAL ends it, and the lap time runs from START to GOAL. Between GOAL and the next START the car
keeps driving. If GOAL is missed, the next START closes that lap as invalid ("Goal missed") so
the race cannot stall. Only valid laps count: an invalid lap gets no lap time and does not move the
lap counter (the next attempt has the same lap number). After `laps_target` valid laps the tracker is done.

Strict order (`strict=True`): only the next expected marker counts. Any other sighting is ignored
completely (no flag), and START / GOAL do not end the lap early: the car keeps circling until it
sees the marker it needs, so every finished lap is valid. `extra_circles` counts the START passes
in between.
"""

SEQUENCE = ['A', 'B', 'C']
START = 'START'
GOAL = 'GOAL'


class LapTracker:
    def __init__(self, laps_target=3, cooldown_s=3.0, min_lap_s=8.0, sequence=None, strict=False):
        self.laps_target = int(laps_target)
        self.strict = bool(strict)
        self.cooldown_s = float(cooldown_s)
        self.min_lap_s = float(min_lap_s)
        self.sequence = list(SEQUENCE if sequence is None else sequence)   # [] = Start -> Goal only
        self.started = False
        self.done = False
        self.race_start_t = None
        self.laps = []          # finished laps
        self.current = None     # lap in progress (None before the race, between laps, and after it)
        self.last_seen = {}     # label -> time of last sighting (accepted or not)
        self.last_event = None  # (label, t) of the last accepted START / checkpoint / GOAL
        self.events = []        # {'t', 'label', 'outcome', 'msg'}
        self.last_ignored = None  # strict order: {'label', 'waiting_for', 't'} of the last ignored sighting
        self.seen_n = 0           # every sighting fed in (also repeats), for the GUI's test page
        self.recent = []          # last sightings: {'n', 'label', 'outcome'}

    # ------------------------------------------------------------------ helpers
    def valid_count(self):
        return sum(1 for lap in self.laps if lap['valid'])

    def _new_lap(self, t):
        self.current = {
            'lap': self.valid_count() + 1,      # invalid attempts do not move the lap counter
            'start_t': t,
            'checkpoints': [],      # [{'label', 't', 'split_s'}]
            'out_of_order': [],     # human-readable flags
            'duplicates': 0,
            'extra_circles': 0,     # strict order: START passed while still waiting for a marker
        }
        self.last_event = (START, t)

    def _log(self, t, label, outcome, msg=''):
        self.events.append({'t': t, 'label': label, 'outcome': outcome, 'msg': msg})
        return outcome

    def _ignore(self, t, label):
        waiting = self.next_expected()
        self.last_ignored = {'label': label, 'waiting_for': waiting, 't': t}
        return self._log(t, label, 'ignored', f'still waiting for {waiting}')

    def next_expected(self):
        if self.done:
            return None
        if self.current is None:
            return START
        seen = [c['label'] for c in self.current['checkpoints']]
        for label in self.sequence:
            if label not in seen:
                return label
        return GOAL

    # ------------------------------------------------------------------ main entry
    def on_marker(self, label, t):
        """Feed one marker sighting. Returns an outcome string."""
        label = str(label).upper()
        outcome = self._on_marker(label, t)
        self.seen_n += 1
        self.recent = (self.recent + [{'n': self.seen_n, 'label': label, 'outcome': outcome}])[-20:]
        return outcome

    def _on_marker(self, label, t):
        if self.done:
            return 'ignored_done'
        if label not in self.sequence and label not in (START, GOAL):
            return self._log(t, label, 'unknown_label')

        # Same marker seen again within the cooldown -> same physical pass, ignore silently.
        last = self.last_seen.get(label)
        self.last_seen[label] = t
        if last is not None and t - last < self.cooldown_s:
            return 'debounced'

        if label == START:
            return self._on_start(t)
        if label == GOAL:
            return self._on_goal(t)
        return self._on_checkpoint(label, t)

    def _on_start(self, t):
        if not self.started:
            self.started = True
            self.race_start_t = t
            self._new_lap(t)
            return self._log(t, START, 'race_started')
        if self.current is None:                      # normal: Start after the previous Goal
            self._new_lap(t)
            return self._log(t, START, 'lap_started', f'lap {self.current["lap"]}')
        lap_time = t - self.current['start_t']
        if lap_time < self.min_lap_s:
            return self._log(t, START, 'too_soon', f'START again after {lap_time:.1f}s (< min_lap_s)')
        if self.strict:                               # keep circling until the expected marker
            self.current['extra_circles'] += 1
            return self._ignore(t, START)
        if self.sequence and not self.current['checkpoints']:
            # START shown again before any checkpoint of this lap: a repeat, not a new lap
            return self._log(t, START, 'repeat_start', 'START again before any checkpoint: same lap, timer keeps running')
        # Goal was missed: close the lap as invalid and carry on.
        self._finish_lap(t, reached_goal=False)
        if self._check_done():
            return self._log(t, START, 'race_finished', 'Goal missed on the last lap')
        self._new_lap(t)
        return self._log(t, START, 'lap_finished_goal_missed', f'Goal missed on lap {self.laps[-1]["lap"]}')

    def _on_goal(self, t):
        if not self.started:
            return self._log(t, GOAL, 'before_start', 'GOAL seen before START')
        if self.current is None:
            return self._log(t, GOAL, 'goal_without_start', 'GOAL seen again before the next START')
        lap_time = t - self.current['start_t']
        if lap_time < self.min_lap_s:
            return self._log(t, GOAL, 'too_soon', f'GOAL after only {lap_time:.1f}s (< min_lap_s)')
        if self.strict and self.next_expected() != GOAL:
            return self._ignore(t, GOAL)
        self._finish_lap(t, reached_goal=True)
        self.last_event = (GOAL, t)
        if self._check_done():
            return self._log(t, GOAL, 'race_finished')
        return self._log(t, GOAL, 'lap_finished')

    def _on_checkpoint(self, label, t):
        if self.current is None:
            return self._log(t, label, 'before_start', f'{label} seen before START')
        cur = self.current
        seen = [c['label'] for c in cur['checkpoints']]
        if self.strict and label != self.next_expected():
            return self._ignore(t, label)
        if label in seen:
            cur['duplicates'] += 1
            return self._log(t, label, 'duplicate', f'{label} already counted in lap {cur["lap"]}')
        expected = self.next_expected()
        cur['checkpoints'].append({'label': label, 't': t, 'split_s': round(t - cur['start_t'], 3)})
        self.last_event = (label, t)
        if label != expected:
            msg = f'{label} reached before {expected}'
            cur['out_of_order'].append(msg)
            return self._log(t, label, 'out_of_order', msg)
        return self._log(t, label, 'ok')

    def _finish_lap(self, t, reached_goal):
        cur = self.current
        order = [c['label'] for c in cur['checkpoints']]
        missing = [lbl for lbl in self.sequence if lbl not in order]
        flags = list(cur['out_of_order'])
        if not reached_goal:
            missing.append(GOAL)
            flags.append('Goal missed')
        valid = order == self.sequence and reached_goal
        self.laps.append({
            'lap': cur['lap'],
            'attempt': len(self.laps) + 1,
            'lap_time_s': round(t - cur['start_t'], 3) if valid else None,   # invalid laps get no time
            'elapsed_s': round(t - cur['start_t'], 3),                        # raw, for the results file
            'valid': valid,
            'reached_goal': reached_goal,
            'order': order,
            'missing': missing,
            'out_of_order': flags,
            'duplicates': cur['duplicates'],
            'extra_circles': cur['extra_circles'],
            'splits': cur['checkpoints'],
            'start_t': cur['start_t'],
            'end_t': t,
        })
        self.current = None

    def _check_done(self):
        if self.valid_count() >= self.laps_target:
            self.done = True
            self.current = None
        return self.done

    # ------------------------------------------------------------------ reporting
    def best_valid_lap(self):
        valid = [lap for lap in self.laps if lap['valid']]
        return min(valid, key=lambda lap: lap['lap_time_s']) if valid else None

    def segment_averages(self):
        """Average time of each section over valid laps: 'START>A', 'A>B', 'B>C', 'C>GOAL', and
        'GOAL>START' (Goal to the next lap's Start). Used by the GUI to estimate the car position."""
        sums, counts = {}, {}

        def add(key, dt):
            sums[key] = sums.get(key, 0.0) + dt
            counts[key] = counts.get(key, 0) + 1

        for i, lap in enumerate(self.laps):
            if lap['valid']:
                times = [0.0] + [s['split_s'] for s in lap['splits']] + [lap['lap_time_s']]
                names = [START] + [s['label'] for s in lap['splits']] + [GOAL]
                for a, b, ta, tb in zip(names, names[1:], times, times[1:]):
                    add(f'{a}>{b}', tb - ta)
            if lap['reached_goal'] and i + 1 < len(self.laps):
                add(f'{GOAL}>{START}', self.laps[i + 1]['start_t'] - lap['end_t'])
        if self.current is not None and self.laps and self.laps[-1]['reached_goal']:
            add(f'{GOAL}>{START}', self.current['start_t'] - self.laps[-1]['end_t'])
        return {k: round(sums[k] / counts[k], 3) for k in sums}

    def status(self, now):
        best = self.best_valid_lap()
        cur = None
        if self.current is not None:
            cur = {
                'lap': self.current['lap'],
                'elapsed_s': round(now - self.current['start_t'], 2),
                'checkpoints': [c['label'] for c in self.current['checkpoints']],
                'flags': self.current['out_of_order'],
                'extra_circles': self.current['extra_circles'],
                'invalid': bool(self.current['out_of_order']),
            }
        return {
            'state': 'finished' if self.done else ('racing' if self.started else 'waiting_for_start'),
            'laps_done': self.valid_count(),
            'attempts': len(self.laps),
            'laps_target': self.laps_target,
            'next_expected': self.next_expected(),
            'sequence': list(self.sequence),
            'strict': self.strict,
            'seen_n': self.seen_n,
            'recent': list(self.recent),
            'last_ignored': (dict(self.last_ignored, age_s=round(now - self.last_ignored['t'], 1))
                             if self.last_ignored and self.current is not None else None),
            'last_checkpoint': self.last_event[0] if self.last_event else None,
            'since_last_s': round(now - self.last_event[1], 2) if self.last_event else None,
            'segment_avg_s': self.segment_averages(),
            'current': cur,
            'laps': [{k: lap[k] for k in ('lap', 'attempt', 'lap_time_s', 'valid', 'missing', 'out_of_order')}
                     for lap in self.laps],
            'best_valid_lap': ({'lap': best['lap'], 'attempt': best['attempt'], 'lap_time_s': best['lap_time_s']}
                               if best else None),
        }

    def results(self):
        best = self.best_valid_lap()
        return {
            'laps_target': self.laps_target,
            'laps_completed': self.valid_count(),
            'attempts': len(self.laps),
            'valid_laps': self.valid_count(),
            'finished': self.done,
            'best_valid_lap': best['lap'] if best else None,
            'best_valid_lap_time_s': best['lap_time_s'] if best else None,
            'total_time_s': (round(self.laps[-1]['end_t'] - self.race_start_t, 3) if self.laps else None),
            'laps': self.laps,
            'events': self.events,
        }
