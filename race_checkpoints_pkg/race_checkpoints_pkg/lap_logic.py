"""Pure-Python lap / checkpoint bookkeeping (no ROS imports, so it can be unit-tested anywhere).

Course: START -> A -> B -> C -> FINISH, where START and FINISH are the same physical marker.
The first START sighting starts lap 1; every later START sighting (after min_lap_s) ends the
current lap and starts the next one. After `laps_target` finished laps the tracker is done.
"""

SEQUENCE = ['A', 'B', 'C']
START = 'START'


class LapTracker:
    def __init__(self, laps_target=3, cooldown_s=3.0, min_lap_s=8.0, sequence=None):
        self.laps_target = int(laps_target)
        self.cooldown_s = float(cooldown_s)
        self.min_lap_s = float(min_lap_s)
        self.sequence = list(sequence or SEQUENCE)
        self.started = False
        self.done = False
        self.race_start_t = None
        self.laps = []          # finished laps
        self.current = None     # lap in progress
        self.last_seen = {}     # label -> time of last sighting (accepted or not)
        self.events = []        # (t, label, outcome, message)

    # ------------------------------------------------------------------ helpers
    def _new_lap(self, t):
        self.current = {
            'lap': len(self.laps) + 1,
            'start_t': t,
            'checkpoints': [],      # [{'label', 't', 'split_s'}]
            'out_of_order': [],     # human-readable flags
            'duplicates': 0,
        }

    def _log(self, t, label, outcome, msg=''):
        self.events.append({'t': t, 'label': label, 'outcome': outcome, 'msg': msg})
        return outcome

    def next_expected(self):
        if self.done:
            return None
        if not self.started:
            return START
        seen = [c['label'] for c in self.current['checkpoints']]
        for label in self.sequence:
            if label not in seen:
                return label
        return 'FINISH'

    # ------------------------------------------------------------------ main entry
    def on_marker(self, label, t):
        """Feed one marker sighting. Returns an outcome string."""
        label = str(label).upper()
        if self.done:
            return 'ignored_done'
        if label not in self.sequence and label != START:
            return self._log(t, label, 'unknown_label')

        # Same marker seen again within the cooldown -> same physical pass, ignore silently.
        last = self.last_seen.get(label)
        self.last_seen[label] = t
        if last is not None and t - last < self.cooldown_s:
            return 'debounced'

        if label == START:
            return self._on_start(t)
        return self._on_checkpoint(label, t)

    def _on_start(self, t):
        if not self.started:
            self.started = True
            self.race_start_t = t
            self._new_lap(t)
            return self._log(t, START, 'race_started')
        lap_time = t - self.current['start_t']
        if lap_time < self.min_lap_s:
            return self._log(t, START, 'too_soon', f'START again after {lap_time:.1f}s (< min_lap_s)')
        self._finish_lap(t)
        if len(self.laps) >= self.laps_target:
            self.done = True
            self.current = None
            return self._log(t, START, 'race_finished')
        self._new_lap(t)
        return self._log(t, START, 'lap_finished')

    def _on_checkpoint(self, label, t):
        if not self.started:
            return self._log(t, label, 'before_start', f'{label} seen before START')
        cur = self.current
        seen = [c['label'] for c in cur['checkpoints']]
        if label in seen:
            cur['duplicates'] += 1
            return self._log(t, label, 'duplicate', f'{label} already counted in lap {cur["lap"]}')
        expected = self.next_expected()
        cur['checkpoints'].append({'label': label, 't': t, 'split_s': round(t - cur['start_t'], 3)})
        if label != expected:
            msg = f'{label} reached before {expected}'
            cur['out_of_order'].append(msg)
            return self._log(t, label, 'out_of_order', msg)
        return self._log(t, label, 'ok')

    def _finish_lap(self, t):
        cur = self.current
        order = [c['label'] for c in cur['checkpoints']]
        missing = [lbl for lbl in self.sequence if lbl not in order]
        valid = order == self.sequence
        self.laps.append({
            'lap': cur['lap'],
            'lap_time_s': round(t - cur['start_t'], 3),
            'valid': valid,
            'order': order,
            'missing': missing,
            'out_of_order': cur['out_of_order'],
            'duplicates': cur['duplicates'],
            'splits': cur['checkpoints'],
            'start_t': cur['start_t'],
            'end_t': t,
        })

    # ------------------------------------------------------------------ reporting
    def best_valid_lap(self):
        valid = [lap for lap in self.laps if lap['valid']]
        return min(valid, key=lambda lap: lap['lap_time_s']) if valid else None

    def segment_averages(self):
        """Average time of each section ('START>A', 'A>B', 'B>C', 'C>START') over valid laps.
        Used by the GUI to estimate where the car is between markers."""
        sums, counts = {}, {}
        for lap in self.laps:
            if not lap['valid']:
                continue
            times = [0.0] + [s['split_s'] for s in lap['splits']] + [lap['lap_time_s']]
            names = [START] + [s['label'] for s in lap['splits']] + [START]
            for a, b, ta, tb in zip(names, names[1:], times, times[1:]):
                key = f'{a}>{b}'
                sums[key] = sums.get(key, 0.0) + (tb - ta)
                counts[key] = counts.get(key, 0) + 1
        return {k: round(sums[k] / counts[k], 3) for k in sums}

    def status(self, now):
        best = self.best_valid_lap()
        cur = None
        if self.current is not None:
            cps = self.current['checkpoints']
            last_t = cps[-1]['t'] if cps else self.current['start_t']
            cur = {
                'lap': self.current['lap'],
                'elapsed_s': round(now - self.current['start_t'], 2),
                'checkpoints': [c['label'] for c in cps],
                'last_checkpoint': cps[-1]['label'] if cps else START,
                'since_last_s': round(now - last_t, 2),
                'flags': self.current['out_of_order'],
            }
        return {
            'segment_avg_s': self.segment_averages(),
            'state': 'finished' if self.done else ('racing' if self.started else 'waiting_for_start'),
            'laps_done': len(self.laps),
            'laps_target': self.laps_target,
            'next_expected': self.next_expected(),
            'current': cur,
            'laps': [{k: lap[k] for k in ('lap', 'lap_time_s', 'valid', 'missing', 'out_of_order')}
                     for lap in self.laps],
            'best_valid_lap': ({'lap': best['lap'], 'lap_time_s': best['lap_time_s']} if best else None),
        }

    def results(self):
        best = self.best_valid_lap()
        return {
            'laps_target': self.laps_target,
            'laps_completed': len(self.laps),
            'valid_laps': sum(1 for lap in self.laps if lap['valid']),
            'finished': self.done,
            'best_valid_lap': best['lap'] if best else None,
            'best_valid_lap_time_s': best['lap_time_s'] if best else None,
            'total_time_s': (round(self.laps[-1]['end_t'] - self.race_start_t, 3) if self.laps else None),
            'laps': self.laps,
            'events': self.events,
        }
