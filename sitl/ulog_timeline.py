"""Read-only views of PX4 ULog topics for the simulator evidence checks.

Compare all parsed fields before selecting the few values used in a replay.
A local repeat is not a new sample and never extends a coverage interval.
"""
import numpy as np


class TopicView:
    """One view per analysis. Preserve the underlying ULog and its row order."""

    def __init__(self, log, *, window_us=None):
        self._log = log
        # A fixed inclusive interval is useful for the preflight sensor
        # gate. Never use a window for interpolation or full-flight audits.
        self._window = window_us
        self.removed = {}
        self._data = {}

    def has(self, name):
        return any(d.name == name and getattr(d, 'multi_id', 0) == 0
                   for d in self._log.data_list)

    def read(self, name):
        if name in self._data:
            return self._data[name]
        if sum(d.name == name and getattr(d, 'multi_id', 0) == 0
               for d in getattr(self._log, 'data_list', ())) > 1:
            raise ValueError(f'Ambiguous {name} instance zero')
        data = self._log.get_dataset(name).data
        values = {k: np.asarray(v) for k, v in data.items()}
        t = values.get('timestamp')
        if (t is None or t.ndim != 1 or t.dtype.kind not in 'iu' or not len(t)
                or np.any(t < 0) or np.any(t > np.iinfo(np.int64).max)
                or any(not v.ndim or len(v) != len(t) or v.dtype.kind not in 'biuf'
                       for v in values.values())):
            raise ValueError(f'Invalid {name} timeline or sample columns')
        # No sorting or unsigned subtraction. In particular a backwards clock
        # must not look like a long positive time interval.
        if np.any(t[1:] < t[:-1]):
            raise ValueError(f'Reversed {name} timeline')
        if self._window is not None:
            begin,end = self._window
            if not 0 <= begin <= end:
                raise ValueError(f'Invalid {name} window')
            span = slice(np.searchsorted(t, begin), np.searchsorted(t, end, side='right'))
            values = {k:v[span] for k,v in values.items()}
            t = values['timestamp']
        repeated = np.flatnonzero(t[1:] == t[:-1]) + 1
        if repeated.size:
            for field, column in values.items():
                if not np.array_equal(column[repeated-1], column[repeated], equal_nan=True):
                    # Preserve the actual publication time for investigations
                    # even if compact logging discards the raw file.
                    i = next(i for i in repeated if not np.array_equal(
                        column[i-1], column[i], equal_nan=True))
                    detail=''
                    if name=='position_setpoint_triplet' and field=='current.alt' and column.ndim==1:
                        detail=f' ({float(column[i-1]):.6f} and {float(column[i]):.6f} m)'
                    raise ValueError(f'Conflicting {name} timestamp in {field} at {int(t[i])} us{detail}')
            keep = np.ones(len(t), dtype=bool)
            keep[repeated] = False
            values = {k: v[keep] for k, v in values.items()}
            self.removed[name] = int(repeated.size)
        self._data[name] = values
        return values
