"""
Write simulated data to G3 stream files, and read G3 stream files back.

``ReadoutClient.receive_stream_g3`` records what the readout server streams.
:func:`write_g3_stream` writes a file in the same layout from arrays you
supply, so code that reads G3 captures can be tested on a known signal::

    import time
    import numpy as np
    from souk_readout_tools import g3_stream

    rate = 2500.0
    t_rel = np.arange(int(10 * rate)) / rate
    t = time.time() + t_rel                                 # unix seconds
    z = 1e5 * np.exp(2j * np.pi * 3.0 * t_rel)              # one tone, 3 Hz
    g3_stream.write_g3_stream('sim.g3', t, z.real, z.imag,
                              tone_frequencies=[1.1e9])

    sim = g3_stream.read_g3_stream('sim.g3')                # sim['t'], sim['i'], ...

A long simulation does not fit in memory at once (an hour of 400 tones at
2.5 kHz is ~58 GB of float64 I and Q), so write it in pieces::

    with g3_stream.G3StreamWriter('sim.g3', sample_rate=rate,
                                  tone_frequencies=freqs) as writer:
        for t, i, q in pieces:
            writer.write(t, i, q)

How the arrays map into the file
--------------------------------
- ``t`` is unix seconds, one per sample, on a ``1/sample_rate`` grid. It is
  the sample times of the ``Scan`` frames, exactly (to G3's 10 ns tick), and
  the start time of the file. A gap in ``t`` reads as dropped packets: the
  packet counter jumps over it.
- ``i`` and ``q`` are ``(n_tones, n_samples)`` (or 1-D for one tone), in raw
  stream counts. They are rounded to integers and must fit the int32 words of
  a real stream. Row ``k`` becomes ``i{k:04}`` / ``q{k:04}``, the ``k``-th
  active tone, as in a real capture.
- The header columns are those of a clean capture unless you pass them:
  ``cnt`` counts samples from ``counter0``, ``err`` and the six flags are 0,
  and ``telescope_time`` counts fabric-clock ticks (``adc_clk_hz / 8``,
  307.2 MHz) from the first sample's ``t``, as the firmware does once its
  telescope time is set: exactly ``clk / sample_rate`` ticks per sample, so
  it jumps over gaps too.

The file has the frames ``receive_stream_g3`` writes (``Observation``,
``Wiring`` with the metadata, 400-sample ``Scan`` frames, ``Observation``)
plus its ``.json`` metadata sidecar. The metadata's ``info`` comes from the
mock readout server set to your tones and sample rate, so it has the shape
of a real server's ``get_info('all')``. The metadata and both
``Observation`` frames carry ``simulated = True``, and the metadata's
``simulation`` entry records who wrote the file and why.
"""

import contextlib
import datetime
import io
import json
import os
import sys
import time
import warnings

import numpy as np

# so3g / spt3g are optional (the [g3] extra); only this module and
# receive_stream_g3() need them.
try:
    import so3g
    import spt3g.core
    _G3_IMPORT_ERROR = None
except ImportError as _e:
    so3g = None
    spt3g = None
    _G3_IMPORT_ERROR = _e


SOSTREAM_VERSION = 1      # as receive_stream_g3 writes
FRAME_LEN = 400           # samples per Scan frame, as receive_stream_g3 writes
NUM_FLAGS = 6
MAX_TONES = 2048
PRIMARY_NAMES = [
    'UnixTime', 'FluxRampIncrement', 'FluxRampOffset', 'Counter0',
    'Counter1', 'Counter2', 'AveragingResetBits', 'FrameCounter',
    'TESRelaySetting']

DEFAULT_ADC_CLK_HZ = 2457.6e6
G3_TICKS_PER_S = 100_000_000          # spt3g.core.G3Units.s: G3 time is in 10 ns ticks

_INT32_MIN, _INT32_MAX = -2**31, 2**31 - 1
_UINT32_MAX = 2**32 - 1
_INT64_MAX = 2**63 - 1
# A sample further than this (in samples) from the 1/sample_rate grid is
# warned about; float64 unix time alone is good to ~0.001 samples at 2.5 kHz.
_GRID_TOLERANCE = 0.1
# Earliest plausible start time: anything before 2001 is relative time.
_MIN_UNIX_S = 1e9


def _require_g3():
    '''Raise a helpful error if the optional so3g/spt3g stack is unavailable.'''
    if _G3_IMPORT_ERROR is not None:
        raise ImportError(
            "The G3 stream format requires the 'so3g' / 'spt3g' packages, which "
            "are not installed. Install with `pip install souk_readout_tools[g3]` "
            "(unavailable on Windows). All other functionality works without them."
        ) from _G3_IMPORT_ERROR


def data_names(num_tones):
    """Row names of a Scan frame's ``data``, as ``receive_stream_g3`` writes them.

    ``i0000, q0000, i0001, q0001, ..., flag0..flag5, telescope_time, cnt, err``.
    """
    return ([f'{part}{tone:0>4}' for tone in range(num_tones) for part in 'iq']
            + [f'flag{k}' for k in range(NUM_FLAGS)]
            + ['telescope_time', 'cnt', 'err'])


def write_g3_stream(filename, t, i, q=None, *, sample_rate=None, tone_frequencies=None,
                    info=None, kid_stream_id='UNSET', counter0=0, description=None,
                    overwrite=False, flags=None, cnt=None, err=None, telescope_time=None):
    """Write simulated samples to a G3 stream file in one go.

    Parameters
    ----------
    filename : str or os.PathLike
        Output file; ``.g3`` is appended if missing. The metadata goes beside
        it with ``.json`` in place of ``.g3``.
    t : array_like, shape (n_samples,)
        Sample times, unix seconds, strictly increasing.
    i, q : array_like, shape (n_tones, n_samples) or (n_samples,)
        I and Q in raw stream counts; rounded to integers, must fit int32.
        Pass a complex ``i`` and leave ``q`` out to give ``i + 1j*q`` instead.
    sample_rate : float, optional
        Samples per second. Default: inferred from ``t``.
    tone_frequencies : array_like, optional
        One frequency (Hz) per tone, for the metadata. Default: placeholders
        spread over 0.5-2 GHz, flagged in ``metadata['simulation']``.
    info : dict, optional
        System info to embed in place of the mock server's (for example a real
        ``client.get_info('all')``). Not with ``tone_frequencies``.
    kid_stream_id : str, optional
        Stream ID written into every frame (``sostream_id``).
    counter0 : int, optional
        Packet counter of the first sample.
    description : str, optional
        What was simulated; stored in ``metadata['simulation']``.
    overwrite : bool, optional
        Replace an existing file. Default False: raise ``FileExistsError``.
    flags, cnt, err, telescope_time : array_like, optional
        Header columns, to simulate faults: ``flags`` is ``(6, n_samples)``,
        the others ``(n_samples,)``; a scalar applies to every sample. See the
        module docstring for the defaults.

    Returns
    -------
    str
        Absolute path of the ``.g3`` file.
    """
    t = _as_times(t)
    if sample_rate is None:
        sample_rate = _infer_sample_rate(t)
    with G3StreamWriter(filename, sample_rate=sample_rate,
                        tone_frequencies=tone_frequencies, info=info,
                        kid_stream_id=kid_stream_id, counter0=counter0,
                        description=description, overwrite=overwrite) as writer:
        writer.write(t, i, q, flags=flags, cnt=cnt, err=err,
                     telescope_time=telescope_time)
    return writer.filename


class G3StreamWriter:
    """Write simulated samples to a G3 stream file, a piece at a time.

    Use it as a context manager, or call :meth:`close` when done: the last,
    partial ``Scan`` frame and the closing ``Observation`` frame are written
    then. Nothing is created until the first :meth:`write`, which fixes the
    number of tones and the start time.

    The arguments are those of :func:`write_g3_stream`, except that
    ``sample_rate`` is required: one piece is too short to infer it from
    precisely enough for the rest of the file.
    """

    def __init__(self, filename, *, sample_rate, tone_frequencies=None, info=None,
                 kid_stream_id='UNSET', counter0=0, description=None, overwrite=False):
        _require_g3()
        filename = os.path.abspath(os.fspath(filename))
        if not filename.endswith('.g3'):
            filename += '.g3'
        self.filename = filename
        self.metadata_filename = filename[:-3] + '.json'
        if not overwrite:
            for path in (self.filename, self.metadata_filename):
                if os.path.exists(path):
                    raise FileExistsError(
                        f'{path} already exists; pass overwrite=True to replace it')

        sample_rate = float(sample_rate)
        if not np.isfinite(sample_rate) or sample_rate <= 0:
            raise ValueError(f'sample_rate must be positive and finite, not {sample_rate}')
        if info is not None and tone_frequencies is not None:
            raise ValueError('pass tone_frequencies or info, not both: info carries the tones')
        if (isinstance(counter0, (bool, np.bool_))
                or not isinstance(counter0, (int, np.integer))
                or not 0 <= counter0 <= _UINT32_MAX):
            raise ValueError('counter0 must be an integer in the 32-bit counter range')

        self.sample_rate = sample_rate
        self.kid_stream_id = str(kid_stream_id)
        self.counter0 = int(counter0)
        self._tone_frequencies = tone_frequencies
        self._info = info
        self._description = description

        self.num_tones = None
        self.metadata = None
        self.session_id = None
        self.num_samples = 0           # samples given to write() so far
        self.frame_count = 0           # G3 frames written so far
        self._tt_clk_hz = None
        self._t_first = None
        self._t_last = None
        self._k_last = None            # sample number (on the grid) of the last sample
        self._names = None
        self._pending_ticks = None     # samples waiting for a full Scan frame
        self._pending_data = None
        self._stack = None             # holds the open G3Writer
        self._g3 = None
        self._closed = False

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()
        return False

    def write(self, t, i, q=None, *, flags=None, cnt=None, err=None, telescope_time=None):
        """Append samples. ``t`` must continue after the previous piece.

        The arguments are those of :func:`write_g3_stream`.
        """
        if self._closed:
            raise ValueError('the writer is closed')
        t = _as_times(t)
        n = t.size
        i_words, q_words = _iq_words(i, q, n)
        num_tones = i_words.shape[0]

        first = self.num_tones is None
        if first:
            if not 1 <= num_tones <= MAX_TONES:
                raise ValueError(f'need 1 to {MAX_TONES} tones, not {num_tones}')
            if t[0] < _MIN_UNIX_S:
                raise ValueError(
                    f't must be unix seconds, but starts at {t[0]:g}: add a start '
                    f'time, for example t + time.time()')
            info, tones_given = self._make_info(num_tones, float(t[0]))
            t_first = float(t[0])
            tt_clk_hz = _adc_clk_hz(info) / 8
            _check_firmware_rate(self.sample_rate, _adc_clk_hz(info))
        else:
            if num_tones != self.num_tones:
                raise ValueError(f'{num_tones} tones given, but the file has {self.num_tones}')
            if t[0] <= self._t_last:
                raise ValueError('t must continue after the last sample already written')
            t_first, tt_clk_hz = self._t_first, self._tt_clk_hz

        k = self._sample_numbers(t, t_first)
        if cnt is None:
            cnt = (self.counter0 + k) % 2**32
        rows = np.empty((2 * num_tones + NUM_FLAGS + 3, n), dtype=np.int64)
        rows[0:2 * num_tones:2] = i_words
        rows[1:2 * num_tones:2] = q_words
        rows[2 * num_tones:2 * num_tones + NUM_FLAGS] = _column(
            flags, (NUM_FLAGS, n), 'flags', _UINT32_MAX)
        tt_row = 2 * num_tones + NUM_FLAGS
        if telescope_time is None:
            # The firmware counter steps by exactly clk/rate per sample; t*clk
            # in float64 would jitter by ~100 ticks.
            tt0 = int(np.rint(t_first * tt_clk_hz))
            rows[tt_row] = tt0 + np.rint(k * (tt_clk_hz / self.sample_rate)).astype(np.int64)
        else:
            rows[tt_row] = _column(telescope_time, (n,), 'telescope_time', _INT64_MAX)
        rows[tt_row + 1] = _column(cnt, (n,), 'cnt', _UINT32_MAX)
        rows[tt_row + 2] = _column(err, (n,), 'err', _UINT32_MAX)
        ticks = np.rint(t * G3_TICKS_PER_S).astype(np.int64)

        if first:     # everything checked: now create the files
            self.num_tones = num_tones
            self._names = data_names(num_tones)
            self._t_first = t_first
            self._tt_clk_hz = tt_clk_hz
            self.session_id = int(t_first)
            self.metadata = self._make_metadata(info, tones_given)
            self._open(ticks[0])
            self._pending_ticks = ticks[:0]
            self._pending_data = rows[:, :0]

        self._t_last = float(t[-1])
        self._k_last = int(k[-1])
        self.num_samples += n
        self._buffer(ticks, rows)

    def write_status(self, payload, t=None):
        """Write a mid-stream ``Wiring`` frame, as a tone update makes one.

        ``payload`` is JSON-encoded into the frame's ``status``. ``t`` (unix
        seconds) is the frame time; default: the last sample written. Like a
        real capture, the frame goes out at once, ahead of the ``Scan`` frame
        still filling.
        """
        if self._g3 is None or self._closed:
            raise ValueError('write some samples first: the file starts with the first sample')
        ticks = int(np.rint((self._t_last if t is None else float(t)) * G3_TICKS_PER_S))
        fr = spt3g.core.G3Frame(spt3g.core.G3FrameType.Wiring)
        fr['status'] = json.dumps(payload, default=_json_default).encode()
        self._emit(fr, ticks)

    def close(self):
        """Write the last ``Scan`` frame and the closing ``Observation`` frame.

        Returns the ``.g3`` path, or None if nothing was written (then no
        file was created). Closing twice does nothing.
        """
        if self._closed:
            return self.filename if self._g3 is not None else None
        self._closed = True
        if self._g3 is None:
            return None
        try:
            if self._pending_ticks.size:
                self._write_scan(self._pending_ticks, self._pending_data)
                self._pending_ticks = self._pending_ticks[:0]
                self._pending_data = self._pending_data[:, :0]
            end = int(np.rint((self._t_last + 1.0 / self.sample_rate) * G3_TICKS_PER_S))
            fr = spt3g.core.G3Frame(spt3g.core.G3FrameType.Observation)
            fr['stream_placement'] = 'end'
            fr['simulated'] = True
            self._emit(fr, end)
        finally:
            self._stack.close()
        return self.filename

    # -- internals ---------------------------------------------------------

    def _make_info(self, num_tones, t0):
        """System info for the metadata, and whether the tone frequencies were given."""
        if self._info is not None:
            return json.loads(json.dumps(self._info, default=_json_default)), None
        if self._tone_frequencies is None:
            freqs = np.linspace(0.5e9, 2.0e9, num_tones)
            tones_given = False
        else:
            freqs = np.atleast_1d(np.asarray(self._tone_frequencies, dtype=float))
            if freqs.shape != (num_tones,) or not np.all(np.isfinite(freqs)):
                raise ValueError(
                    f'tone_frequencies must be {num_tones} finite values, one per tone')
            tones_given = True
        return _mock_info(freqs, self.sample_rate, t0), tones_given

    def _make_metadata(self, info, tones_given):
        """The ``.json`` sidecar / ``Wiring`` status, shaped like receive_stream_g3's."""
        from souk_readout_tools import __version__
        last = 2 * self.num_tones - 1
        metadata = {
            'date': time.strftime('%Y-%m-%d %H:%M:%S UTC%z', time.localtime(self._t_first)),
            'num_tones': self.num_tones,
            'sample_rate': self.sample_rate,
            'format': '<i4',
            'index_err': last + 10,
            'index_cnt': last + 9,
            'index_tt_lsb': last + 8,
            'index_tt_msb': last + 7,
        }
        metadata.update({f'index_flag_{k}': last + 1 + k for k in reversed(range(NUM_FLAGS))})
        metadata['ordering'] = ('I_tone0_sample_0, Q_tone0_sample0, I_tone1_sample0, '
                                'Q_tone1_sample0,..flags, tt_msb, tt_lsb, cnt, err .')
        metadata['info'] = info
        metadata['simulated'] = True
        metadata['simulation'] = {
            'writer': 'souk_readout_tools.g3_stream',
            'version': __version__,
            'written_unix_s': time.time(),
            'description': self._description,
            'info_source': 'given' if tones_given is None else 'mock_readout_server',
            'tone_frequencies_given': tones_given,
            'telescope_time_clk_hz': self._tt_clk_hz,
        }
        return metadata

    def _open(self, first_tick):
        """Create the files and write the header frames."""
        os.makedirs(os.path.dirname(self.filename), exist_ok=True)
        status = json.dumps(self.metadata, default=_json_default)
        with open(self.metadata_filename, 'w') as file:
            json.dump(json.loads(status), file, indent=4)
        stack = contextlib.ExitStack()
        self._g3 = stack.enter_context(spt3g.core.G3Writer(filename=self.filename))
        self._stack = stack

        fr = spt3g.core.G3Frame(spt3g.core.G3FrameType.Observation)
        fr['stream_placement'] = 'start'
        fr['simulated'] = True
        self._emit(fr, first_tick)
        fr = spt3g.core.G3Frame(spt3g.core.G3FrameType.Wiring)
        fr['dump'] = True
        fr['status'] = status.encode()
        self._emit(fr, first_tick)

    def _sample_numbers(self, t, t_first):
        """Each sample's number on the 1/sample_rate grid from the first sample."""
        position = (t - t_first) * self.sample_rate
        k = np.rint(position).astype(np.int64)
        steps = np.diff(np.concatenate(([self._k_last], k)) if self._k_last is not None else k)
        if np.any(steps < 1):
            raise ValueError(
                f'two samples are closer than one sample period (1/{self.sample_rate:g} s): '
                f'is sample_rate right?')
        off_grid = float(np.max(np.abs(position - k)))
        if off_grid > _GRID_TOLERANCE:
            _warn(f't is up to {off_grid:.2f} samples off the 1/sample_rate grid '
                  f'(sample_rate {self.sample_rate:g} Hz); real captures are always on it, '
                  f'and cnt / telescope_time are rounded to it')
        missing = int(np.sum(steps - 1))
        if missing:
            _warn(f't skips {missing} sample(s) in {int(np.sum(steps > 1))} gap(s); cnt jumps '
                  f'over them, as it does for dropped packets')
        return k

    def _buffer(self, ticks, rows):
        """Queue samples and write every full Scan frame."""
        ticks = np.concatenate((self._pending_ticks, ticks))
        rows = np.concatenate((self._pending_data, rows), axis=1)
        full = ticks.size - ticks.size % FRAME_LEN
        for start in range(0, full, FRAME_LEN):
            self._write_scan(ticks[start:start + FRAME_LEN], rows[:, start:start + FRAME_LEN])
        self._pending_ticks = ticks[full:].copy()
        self._pending_data = rows[:, full:].copy()

    def _write_scan(self, ticks, rows):
        n = ticks.size
        times = spt3g.core.G3VectorTime(np.ascontiguousarray(ticks))
        primary = np.zeros((len(PRIMARY_NAMES), n), dtype=np.int64)
        primary[PRIMARY_NAMES.index('UnixTime')] = ticks * (1_000_000_000 // G3_TICKS_PER_S)
        primary[PRIMARY_NAMES.index('FrameCounter')] = np.arange(n)
        fr = spt3g.core.G3Frame(spt3g.core.G3FrameType.Scan)
        fr['data'] = so3g.G3SuperTimestream(self._names, times, np.ascontiguousarray(rows))
        fr['primary'] = so3g.G3SuperTimestream(PRIMARY_NAMES, times, primary)
        fr['timing_paradigm'] = 'High Precision'
        fr['num_samples'] = n
        self._emit(fr, ticks[-1])

    def _emit(self, fr, ticks):
        """Add the fields every frame carries, and write it."""
        fr['frame_num'] = self.frame_count
        fr['session_id'] = self.session_id
        fr['sostream_id'] = self.kid_stream_id
        fr['sostream_version'] = SOSTREAM_VERSION
        fr['time'] = spt3g.core.G3Time(int(ticks))
        self._g3(fr)
        self.frame_count += 1


def read_g3_stream(filename):
    """Read a whole G3 stream file into memory: simulated or a real capture.

    Returns
    -------
    dict
        ``t`` (unix seconds, from the Scan frames' sample times); ``i`` and
        ``q`` ``(n_tones, n_samples)``; ``flags`` ``(6, n_samples)``;
        ``telescope_time``, ``cnt``, ``err``; ``metadata`` (the first Wiring
        frame's status); ``status_updates`` (later Wiring frames, as dicts of
        ``time``, ``frame_num`` and ``status``); ``frame_types`` (in file
        order); ``session_id`` and ``kid_stream_id``.
    """
    _require_g3()
    frame_types, status_updates, ticks, blocks = [], [], [], []
    metadata = names = session_id = kid_stream_id = None
    for fr in spt3g.core.G3File(os.fspath(filename)):
        frame_types.append(str(fr.type))
        if session_id is None and 'session_id' in fr:
            session_id = int(fr['session_id'])
            kid_stream_id = str(fr['sostream_id']) if 'sostream_id' in fr else None
        if fr.type == spt3g.core.G3FrameType.Wiring and 'status' in fr:
            status = fr['status']
            status = json.loads(status.decode() if isinstance(status, bytes) else status)
            if metadata is None and 'dump' in fr:
                metadata = status
            else:
                status_updates.append({
                    'time': fr['time'].time / G3_TICKS_PER_S,
                    'frame_num': int(fr['frame_num']) if 'frame_num' in fr else None,
                    'status': status})
        elif fr.type == spt3g.core.G3FrameType.Scan and 'data' in fr:
            data = fr['data']
            if names is None:
                names = list(data.names)
            elif list(data.names) != names:
                raise ValueError(f'Scan frame {len(frame_types) - 1} has different columns')
            ticks.append(np.array(data.times, dtype=np.int64))
            blocks.append(np.array(data.data))

    if names is None:
        raise ValueError(f'{filename} has no Scan frames with data')
    num_tones = (len(names) - NUM_FLAGS - 3) // 2
    if names != data_names(num_tones):
        raise ValueError(f'{filename} does not have the receive_stream_g3 column layout')
    data = np.concatenate(blocks, axis=1)
    row = 2 * num_tones
    return {
        't': np.concatenate(ticks) / G3_TICKS_PER_S,
        'i': data[0:row:2],
        'q': data[1:row:2],
        'flags': data[row:row + NUM_FLAGS],
        'telescope_time': data[row + NUM_FLAGS],
        'cnt': data[row + NUM_FLAGS + 1],
        'err': data[row + NUM_FLAGS + 2],
        'metadata': metadata,
        'status_updates': status_updates,
        'frame_types': frame_types,
        'session_id': session_id,
        'kid_stream_id': kid_stream_id,
    }


def _as_times(t):
    t = np.asarray(t, dtype=float)
    if t.ndim != 1 or t.size == 0:
        raise ValueError('t must be a non-empty 1-D array of unix seconds')
    if not np.all(np.isfinite(t)):
        raise ValueError('t must be finite')
    if np.any(np.diff(t) <= 0):
        raise ValueError('t must be strictly increasing')
    return t


def _infer_sample_rate(t):
    """Sample rate of ``t``, which may have gaps of whole samples.

    Counting the samples step by step and dividing by the whole span gets the
    rate far more precisely than one step does: float64 unix time is only good
    to ~0.2 us.
    """
    if t.size < 2:
        raise ValueError('pass sample_rate: it cannot be inferred from one sample')
    steps = np.diff(t)
    rough = 1.0 / np.median(steps)
    counts = np.rint(steps * rough)
    if np.any(counts < 1):
        raise ValueError('t is not on an even grid; pass sample_rate')
    span = t[-1] - t[0]
    rate = float(counts.sum() / span)
    # The rate is only known to the precision of t over the span; within
    # that, take the exact firmware rate it must have come from.
    uncertainty = rate * 4 * np.spacing(np.max(np.abs(t))) / span
    nearest, _ = _nearest_firmware_rate(rate, DEFAULT_ADC_CLK_HZ)
    return nearest if abs(nearest - rate) <= uncertainty else rate


def _iq_words(i, q, n):
    """``i`` and ``q`` as int64 stream words, ``(n_tones, n)`` each."""
    if q is None:
        z = np.asarray(i)
        if not np.iscomplexobj(z):
            raise ValueError('q is missing: pass q, or a complex i (i + 1j*q)')
        i, q = z.real, z.imag
    i_words = _words(i, n, 'i')
    q_words = _words(q, n, 'q')
    if i_words.shape != q_words.shape:
        raise ValueError(f'i is {i_words.shape} but q is {q_words.shape}')
    return i_words, q_words


def _words(x, n, name):
    x = np.asarray(x)
    if np.iscomplexobj(x):
        raise ValueError(f'{name} is complex: pass real i and q, or a complex i with no q')
    if x.ndim == 1:
        x = x[None, :]
    if x.ndim != 2 or x.shape[1] != n:
        hint = (' -- transposed? The shape is (n_tones, n_samples)'
                if x.ndim == 2 and x.shape[0] == n else '')
        raise ValueError(f'{name} has shape {x.shape}; expected (n_tones, {n}){hint}')
    if not np.issubdtype(x.dtype, np.integer):
        x = np.asarray(x, dtype=float)
        if not np.all(np.isfinite(x)):
            raise ValueError(f'{name} must be finite')
        x = np.rint(x)
    if x.size and (x.min() < _INT32_MIN or x.max() > _INT32_MAX):
        raise ValueError(
            f'{name} is outside the int32 range of the stream words '
            f'({_INT32_MIN}..{_INT32_MAX}); scale it down')
    return x.astype(np.int64)


def _column(value, shape, name, maximum):
    """A header column: zeros by default, else ``value`` checked against ``shape``."""
    if value is None:
        return np.zeros(shape, dtype=np.int64)
    value = np.asarray(value)
    if value.ndim == 0:
        value = np.full(shape, value)
    if value.shape != shape:
        raise ValueError(f'{name} has shape {value.shape}; expected {shape} or a scalar')
    if not np.issubdtype(value.dtype, np.integer):
        as_float = np.asarray(value, dtype=float)
        if not np.all(np.isfinite(as_float)) or np.any(as_float != np.rint(as_float)):
            raise ValueError(f'{name} must be whole numbers')
        value = as_float
    if value.size and (value.min() < 0 or value.max() > maximum):
        raise ValueError(f'{name} must be in 0..{maximum}')
    return value.astype(np.int64)


def _mock_info(tone_frequencies, sample_rate, t0):
    """``get_info('all')`` from the mock readout server, set up like the simulation."""
    from souk_readout_tools.client.readout_client import ReadoutClient
    with contextlib.redirect_stdout(io.StringIO()):      # it announces itself
        server = ReadoutClient(mock=True)._mock_server
    server.set_parameter('tone_frequencies', list(tone_frequencies))
    server.set_parameter('sample_rate_hz', sample_rate)
    info = server.info('all')
    # The capture starts at t0, not now (stream_file anchors on this time).
    info['server']['current_time_unix_s'] = t0
    info['server']['current_time_iso'] = datetime.datetime.fromtimestamp(
        t0, datetime.timezone.utc).isoformat()
    return json.loads(json.dumps(info, default=_json_default))


def _adc_clk_hz(info):
    fpga = info.get('fpga') if isinstance(info, dict) else None
    clk = fpga.get('adc_clk_hz') if isinstance(fpga, dict) else None
    return float(clk) if clk else DEFAULT_ADC_CLK_HZ


def _nearest_firmware_rate(sample_rate, adc_clk_hz):
    """The nearest rate the firmware streams at, and its acc_len (firmware_lib.set_sample_rate)."""
    fft_bw = adc_clk_hz / (8192 / 2)        # N_RX_FFT / N_RX_OVERSAMPLE
    acc_len = min(max(4 * int(round(fft_bw / sample_rate / 4)), 4), 65532)
    return fft_bw / acc_len, acc_len


def _check_firmware_rate(sample_rate, adc_clk_hz):
    """Warn when no acc_len gives ``sample_rate``: a real capture cannot have it."""
    nearest, acc_len = _nearest_firmware_rate(sample_rate, adc_clk_hz)
    if abs(nearest - sample_rate) > 1e-5 * sample_rate:
        _warn(f'the firmware cannot stream at {sample_rate:g} Hz (it runs at '
              f'{adc_clk_hz / 4096:g} Hz / acc_len, acc_len a multiple of 4); the nearest '
              f'rate is {nearest:g} Hz (acc_len {acc_len})')


def _warn(message):
    """Warn, pointing at the first caller outside this module."""
    frame, level = sys._getframe(1), 2
    while frame is not None and frame.f_code.co_filename == __file__:
        frame, level = frame.f_back, level + 1
    warnings.warn(message, stacklevel=level)


def _json_default(value):
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    raise TypeError(f'{type(value).__name__} is not JSON serialisable')
