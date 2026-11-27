#!/usr/bin/env python3

"""
Client for the SOUK MKID readout server

This client can be used to interact with the SOUK MKID readout server on
the RFSoC ARM to initialize the firmware, get and set parameters,
enable and disable streaming, perform retuning, and receive streamed
samples.

The client can be used as a standalone script or imported as a module.

Example usage to begin triggered streaming:
    python readout_client.py config/config.yaml

Example general usage:
    $ ipython

    In [1]: import readout_client, numpy as np, matplotlib.pyplot as plt

    In [2]: client = readout_client.ReadoutClient()

    In [3]: client.get_info('server')
    Out[3]:
    {'process_name': 'readout_srv_0',
     'ip_addresses': '10.11.11.11 192.168.2.224',
     'pwd': '/home/casper/readout_server',
     ....}
    }

    In [4]: client.get_sample_rate()
    Out[4]: 500.0

    In [5]: num_tones = len(client.get_tone_frequencies())

    In [6]: raw_samples = client.get_samples(500)
    Received 500 samples in ~0.9946386814117432 seconds (~502.6951086301245 samples per second)

    In [7]: data = readout_client.ReadoutClient.parse_samples(raw_samples,num_tones)

    In [8]: print( np.all(np.diff(data['packet_counter']) == 1) )
    True

    In [9]: t = np.arange(len(data['packet_counter'])) / client.get_sample_rate()

    In [10]: z0 = data['i_data']['0000'] + 1j*data['q_data']['0000']

    In [11]: plt.plot(t, np.abs(z0))
    Out[11]: [<matplotlib.lines.Line2D at 0x7f5fda517580>]

    In [12]: plt.show()


Author: Sam Rowe
Date: July 2024
Version: 1.2.0

"""

import socket
import json
import struct
from urllib import response
import copy
import numpy as np
import yaml
import sys
import time
import os
import traceback
import csv
import ast
import base64
import io
import logging
import queue
import threading

# so3g / spt3g provide the G3 (.g3) stream file format. They are not available
# as pre-built wheels on PyPI and are difficult to build on Windows (spt3g needs
# a C++ toolchain / nmake). They are only needed for the receive_stream_g3()
# path, so make them optional and defer any import failure to actual use.
try:
    import so3g
    import spt3g.core
    _G3_IMPORT_ERROR = None
except ImportError as _e:
    so3g = None
    spt3g = None
    _G3_IMPORT_ERROR = _e


def _require_g3():
    '''Raise a helpful error if the optional so3g/spt3g stack is unavailable.'''
    if _G3_IMPORT_ERROR is not None:
        raise ImportError(
            "The G3 stream format requires the 'so3g' / 'spt3g' packages, which "
            "are not installed. Install with `pip install souk_readout_tools[g3]` "
            "(unavailable on Windows). All other functionality works without them."
        ) from _G3_IMPORT_ERROR

from souk_readout_tools.config_utils import copy_template_config
from souk_readout_tools.timing import unix_to_iso, DEFAULT_ALIGN_TOL_S


# Config keys whose string values are calibration file paths.
# Each entry is a path tuple of arbitrary depth into the config dict.
# These fields can also hold scalars, inline [freq, dB] arrays, or None —
# only strings trigger file handling.
CAL_FILE_KEYS = [
    ('firmware', 'dac0_dbfs_to_dbm'),
    ('firmware', 'dac1_dbfs_to_dbm'),
    ('firmware', 'adc_dbm_to_dbfs'),
    ('rf_frontend', 'tx_combiner_loss_db'),
    ('rf_frontend', 'rx_combiner_loss_db'),
    ('rf_frontend', 'tx_if_s21_db'),
    ('rf_frontend', 'rx_if_s21_db'),
    ('rf_frontend', 'tx_rf_s21_db'),
    ('rf_frontend', 'rx_rf_s21_db'),
    ('rf_frontend', 'tx_mixer_conversion_loss_db'),
    ('rf_frontend', 'rx_mixer_conversion_loss_db'),
    ('rf_frontend', 'mixerless_module', 'tx_amp_enabled_s21_db'),
    ('rf_frontend', 'mixerless_module', 'tx_amp_bypassed_s21_db'),
    ('rf_frontend', 'mixerless_module', 'tx_amp_bypass_delta_s21_db'),
    ('rf_frontend', 'mixerless_module', 'rx_amp_enabled_s21_db'),
    ('rf_frontend', 'mixerless_module', 'rx_amp_bypassed_s21_db'),
    ('rf_frontend', 'mixerless_module', 'rx_amp_bypass_delta_s21_db'),
    ('rf_frontend', 'mixerless_module', 'tx_group_delay_ns'),
    ('rf_frontend', 'mixerless_module', 'rx_group_delay_ns'),
    ('rf_frontend', 'path_group_delay_ns'),
    ('cryostat', 'input_s21_db'),
    ('cryostat', 'output_s21_db'),
]


def _cal_path_get(cfg, path):
    """Walk a path tuple into a nested dict; return None if any step is missing."""
    cur = cfg
    for k in path:
        if not isinstance(cur, dict):
            return None
        cur = cur.get(k)
        if cur is None:
            return None
    return cur


def _cal_path_set(cfg, path, value):
    """Walk a path tuple into a nested dict, creating intermediate dicts as needed."""
    cur = cfg
    for k in path[:-1]:
        cur = cur.setdefault(k, {})
    cur[path[-1]] = value


def _cal_path_str(path):
    """Render a path tuple as 'a.b.c' for log/error messages."""
    return '.'.join(path)


def _stream_capture_exists(filename):
    """True if a capture (binary or its ``.json`` metadata) is at ``filename``."""
    return os.path.exists(filename) or os.path.exists(filename + '.json')


def _unused_stream_filename(base):
    """``base`` if no capture is there yet, else the first free ``base_1``, ``base_2``, ..."""
    filename, n = base, 0
    while _stream_capture_exists(filename):
        n += 1
        filename = f'{base}_{n}'
    return filename


def _frame_time_anchor(host_time_unix, frame):
    """The host clock at a stream frame's arrival, with its counter and raw TT.

    Header words are unsigned (see ReadoutServer.prepare_frame): ... tt_msb,
    tt_lsb, cnt, err at the end of the frame.
    """
    tt_msb, tt_lsb, cnt, _ = struct.unpack('<4I', frame[-16:])
    return {'host_time_unix': host_time_unix, 'packet_counter': cnt,
            'telescope_time': (tt_msb << 32) + tt_lsb}


def _stream_output_filename(filename, overwrite):
    """Resolve ``receive_stream``'s output path without clobbering old captures.

    No filename: the first free ``tmp_stream[_N]`` in the cwd. A given filename
    that already holds a capture raises unless ``overwrite`` is True.
    """
    if filename is None:
        filename = _unused_stream_filename(os.path.join(os.getcwd(), 'tmp_stream'))
        print(f"No filename specified, writing to {filename}")
    filename = os.path.abspath(os.fspath(filename))
    if not overwrite and _stream_capture_exists(filename):
        raise FileExistsError(
            f"{filename} (or its .json) already exists; pass overwrite=True to "
            f"replace it, or choose another filename")
    return filename


class _BackgroundWriter:
    """Writes to files from a separate thread, so a slow disk never stalls the socket.

    The server drops a stream client that stops reading for STREAM_DRAIN_TIMEOUT_S;
    with the writes queued here, a disk stall only grows the queue in RAM.
    """

    MAX_BACKLOG_BYTES = 4 * 2**30

    def __init__(self):
        self._queue = queue.SimpleQueue()
        self._lock = threading.Lock()
        self.backlog_bytes = 0
        self.peak_backlog_bytes = 0
        self.error = None
        self._thread = threading.Thread(target=self._run, name='stream-writer', daemon=True)
        self._thread.start()

    def write(self, file, data, flush=False):
        if self.error is not None:
            raise OSError(f"stream file writer failed: {self.error!r}") from self.error
        with self._lock:
            self.backlog_bytes += len(data)
            self.peak_backlog_bytes = max(self.peak_backlog_bytes, self.backlog_bytes)
            backlog = self.backlog_bytes
        if backlog > self.MAX_BACKLOG_BYTES:
            raise OSError(f"disk has fallen {backlog / 2**30:.1f} GiB behind the stream")
        self._queue.put((file, data, flush))

    def close(self):
        """Wait until everything queued has been written."""
        if self._thread.is_alive():
            self._queue.put(None)
            self._thread.join()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def _run(self):
        while True:
            item = self._queue.get()
            if item is None:
                return
            file, data, flush = item
            try:
                if self.error is None:
                    file.write(data)
                    if flush:
                        file.flush()
            except Exception as e:
                self.error = e
            with self._lock:
                self.backlog_bytes -= len(data)


def _check_center_separation(centers, min_separation=1.0):
    """Raise ValueError if any two sweep centers are closer than min_separation (Hz)."""
    centers = np.sort(np.asarray(centers, dtype=float).ravel())
    too_close = np.flatnonzero(np.diff(centers) < min_separation)
    if too_close.size:
        pairs = [(float(centers[i]), float(centers[i + 1])) for i in too_close]
        raise ValueError(
            f"Sweep centers closer than {min_separation:g} Hz: {pairs}. "
            "Each sweep tone must have a distinct center frequency.")


def clip_overlapping_spans(centers, spans, min_gap=0.0, printing=True):
    """
    Shrink per-tone sweep spans so that neighbouring sweep segments do not
    overlap.

    Sweep segments are centered on ``centers`` (see ``perform_sweep``), so
    spans are clipped symmetrically about their center rather than shifted.
    When two neighbouring segments overlap, the frequency gap between their
    centers (less ``min_gap``) is shared in proportion to the requested
    spans, so a broad resonance keeps proportionally more of its span than
    a narrow neighbour. Spans are only ever reduced, never increased.

    Args:
        centers: Center frequencies (Hz). Need not be sorted.
        spans: Per-tone spans (Hz), or a scalar applied to all tones.
        min_gap (float): Minimum frequency gap (Hz) to leave between the
            edges of adjacent segments after clipping. Default 0.0.
        printing (bool): If True (default), print a summary when any spans
            are clipped.

    Returns:
        np.ndarray of clipped spans, same length as ``centers``.
    """
    centers = np.asarray(centers, dtype=float).ravel()
    spans = np.asarray(spans, dtype=float).ravel()
    if spans.size == 1:
        spans = np.full(centers.size, spans[0])
    if spans.size != centers.size:
        raise ValueError("spans must be scalar or have one value per center")

    clipped = spans.copy()
    order = np.argsort(centers)
    for a, b in zip(order[:-1], order[1:]):
        gap = centers[b] - centers[a] - min_gap
        half_sum = (spans[a] + spans[b]) / 2.0
        if half_sum > gap:
            scale = max(gap, 0.0) / half_sum
            clipped[a] = min(clipped[a], spans[a] * scale)
            clipped[b] = min(clipped[b], spans[b] * scale)
    if printing:
        n_clipped = np.count_nonzero(clipped < spans)
        if n_clipped:
            print(f"Info: clipped {n_clipped} sweep spans to avoid "
                  "overlapping segments (pass clip_spans=False to disable).")
    return clipped


class bcolors:
    HEADER = '\033[95m'
    OKBLUE = '\033[94m'
    OKCYAN = '\033[96m'
    OKGREEN = '\033[92m'
    WARNING = '\033[93m'
    FAIL = '\033[91m'
    ENDC = '\033[0m'
    BOLD = '\033[1m'
    UNDERLINE = '\033[4m'

class ReadoutClient:

    def __init__(self, config_file=None, address=None, request_port=None,
                 stream_port=None, mock=False):
        """
        Initialize the ReadoutClient.

        There are two ways to create a client:

        1. With a config file (normal usage):
            client = ReadoutClient(config_file='my_config.yaml')

        2. With connection details (for pulling a config from a running server):
            client = ReadoutClient(address='10.11.11.11', request_port=10000)
            client.pull_config(save_as='my_config.yaml')

        Args:
            config_file: Path to a config YAML file.
            address: RFSoC IP address (used when no config_file is provided).
            request_port: TCP request port (required with address).
                          Pipeline 0 uses 10000, pipeline 1 uses 10001.
            stream_port: TCP stream port. If None, derived as request_port + 10000.
                          Pipeline 0 uses 20000, pipeline 1 uses 20001.
            mock: If True, emulate the readout server locally instead of opening
                  request/stream sockets.  This is intended for OCS/controller
                  testing without RFSoC hardware attached.
        """
        self.mock = bool(mock)
        connect_message = None
        connect_hint = None
        if self.mock and config_file is None and address is None:
            address = '127.0.0.1'
            if request_port is None:
                request_port = 10000

        if config_file is not None:
            # Load config from file
            if not os.path.exists(config_file):
                raise FileNotFoundError(f"Config file not found: {config_file}")

            with open(config_file, 'r') as f:
                self.config = yaml.safe_load(f)

            self.config_file = os.path.abspath(config_file)
            self.config_dir = os.path.dirname(self.config_file)
            self.pipeline_id = self.config.get('firmware', {}).get('pipeline_id', 0)

            self.request_server_address = self.config['rfsoc_host']['address']
            self.request_server_port = self.config['rfsoc_host']['request_port']
            self.stream_server_address = self.config['rfsoc_host']['address']
            self.stream_server_port = self.config['rfsoc_host']['stream_port']

            print(f'Config loaded: {self.config_file} (pipeline {self.pipeline_id})')

        elif address is not None:
            if request_port is None:
                raise ValueError(
                    'request_port is required when connecting by address.\n'
                    'Pipeline 0 uses 10000, pipeline 1 uses 10001.\n'
                    'Example: ReadoutClient(address="10.11.11.11", request_port=10000)'
                )
            if stream_port is None:
                stream_port = request_port + 10000

            # Connect without a config file - user will pull_config from the server
            self.config = None
            self.pipeline_id = None
            self.config_file = None
            self.config_dir = os.getcwd()

            self.request_server_address = address
            self.request_server_port = request_port
            self.stream_server_address = address
            self.stream_server_port = stream_port

            connect_message = f'Connecting to {address}:{request_port} (stream port {stream_port}, no local config)'
            connect_hint = 'Use client.pull_config(save_as="my_config.yaml") to fetch and save the running config.'

        else:
            # No config file, no address - help the user get started
            print(f'{bcolors.FAIL}No config file or server address provided.{bcolors.ENDC}')
            print()
            print('To connect to a running server and pull its config:')
            print(f'  client = ReadoutClient(address="10.11.11.11", request_port=10000)')
            print(f'  client.pull_config(save_as="my_config.yaml")')
            print()
            print('To create a config file from the template:')
            print(f'  from souk_readout_tools.config_utils import copy_template_config')
            print(f'  copy_template_config("my_config.yaml", pipeline_id=0)')
            print()
            raise ValueError('ReadoutClient requires either config_file or address.')

        self.parameters = {}
        self.calibration_files = {}  # basename -> contents, populated by pull_config
        self._mock_server = None
        if self.mock:
            from souk_readout_tools.client.mock_readout import MockReadoutServer
            if self.config is None:
                self.config = MockReadoutServer.default_config(
                    self.request_server_address,
                    self.request_server_port,
                    self.stream_server_port)
                self.pipeline_id = self.config.get('firmware', {}).get('pipeline_id', 0)
            self._mock_server = MockReadoutServer(self)
            print(f'Using mock readout client (pipeline {self.pipeline_id})')
        elif connect_message is not None:
            print(connect_message)
            print(connect_hint)

    @property
    def cal_dir(self):
        """Directory for calibration files (``{config_dir}/calibrations/``)."""
        return os.path.join(self.config_dir, 'calibrations')

    @staticmethod
    def _resolve_export_path(filename, file_format, supported, default=None):
        """Resolve output filepath and format for export functions.

        Args:
            filename: User-provided filename.
            file_format: Explicit format string, or None to infer.
            supported: Tuple of recognised format strings (e.g. ('npy', 'json', 'csv')).
            default: Default format when neither file_format nor a recognised
                     extension is present.  None means raise an error instead.

        Returns:
            (filepath, file_format) tuple.
        """
        import warnings

        if file_format is not None:
            # Check for mismatch with filename extension
            parts = filename.rsplit('.', 1)
            if len(parts) == 2 and parts[1] in supported and parts[1] != file_format:
                warnings.warn(
                    f"Filename has extension '.{parts[1]}' but file_format='{file_format}' "
                    f"was specified. Writing to '{filename}.{file_format}'."
                )
            filepath = filename + '.' + file_format
        else:
            parts = filename.rsplit('.', 1)
            if len(parts) == 2 and parts[1] in supported:
                file_format = parts[1]
                filepath = filename
            elif default is not None:
                file_format = default
                filepath = filename + '.' + default
            else:
                raise ValueError(
                    f"No file_format provided and filename has no recognised "
                    f"extension ({', '.join('.' + s for s in supported)})."
                )
        return filepath, file_format

    @staticmethod
    def _csv_metadata_value(value):
        """Escape embedded newlines so each metadata item stays on one CSV row."""
        if isinstance(value, str):
            return value.replace('\r\n', '\n').replace('\r', '\n').replace('\n', r'\n')
        return value

    @staticmethod
    def _write_csv_info_metadata(writer, info):
        """Write nested info metadata as comment rows in exported CSV files."""
        for section, section_data in info.items():
            if isinstance(section_data, dict):
                for key, value in section_data.items():
                    writer.writerow([f'# {section}.{key}', ReadoutClient._csv_metadata_value(value)])
            else:
                writer.writerow([f'# {section}', ReadoutClient._csv_metadata_value(section_data)])

    @staticmethod
    def _read_csv_comment_metadata(filename):
        """Read leading ``#`` metadata rows from a CSV export."""
        metadata = {}
        header_lines = 0
        with open(filename, mode='r') as file:
            for line in file:
                if not line.startswith('#'):
                    break
                header_lines += 1
                key = line.split(',')[0].lstrip('# ')
                value = line[line.find(',')+1:].strip()
                if value.startswith('"') and value.endswith('"'):
                    value = value[1:-1]
                try:
                    value = ast.literal_eval(value)
                except (ValueError, SyntaxError):
                    pass
                metadata[key] = value
        return metadata, header_lines

    @staticmethod
    def _json_ready(value):
        """Convert nested numpy/complex values into JSON-serialisable data."""
        if isinstance(value, np.ndarray):
            if np.iscomplexobj(value):
                return {
                    '__complex_ndarray__': True,
                    'real': value.real.tolist(),
                    'imag': value.imag.tolist(),
                }
            return value.tolist()
        if isinstance(value, np.generic):
            return value.item()
        if isinstance(value, complex):
            return {
                '__complex__': True,
                'real': float(value.real),
                'imag': float(value.imag),
            }
        if isinstance(value, dict):
            return {
                str(key): ReadoutClient._json_ready(sub_value)
                for key, sub_value in value.items()
            }
        if isinstance(value, (list, tuple)):
            return [ReadoutClient._json_ready(item) for item in value]
        return value

    @staticmethod
    def _restore_json_value(value):
        """Restore values written by ``_json_ready``."""
        if isinstance(value, dict):
            if value.get('__complex_ndarray__'):
                return (np.asarray(value['real'], dtype=float)
                        + 1j*np.asarray(value['imag'], dtype=float))
            if value.get('__complex__'):
                return complex(value['real'], value['imag'])
            return {
                key: ReadoutClient._restore_json_value(sub_value)
                for key, sub_value in value.items()
            }
        if isinstance(value, list):
            restored = [ReadoutClient._restore_json_value(item) for item in value]
            try:
                array = np.asarray(restored)
                if array.dtype != object:
                    return array
            except (TypeError, ValueError):
                pass
            return restored
        return value

    @staticmethod
    def _snapshot_csv_indices(field_names):
        """Return contiguous snapshot indices from snapshot_NNNN_i/q columns."""
        indices = []
        for name in field_names:
            if name.startswith('snapshot_') and name.endswith('_i'):
                suffix = name[len('snapshot_'):-len('_i')]
                if suffix.isdigit():
                    indices.append(int(suffix))

        indices = sorted(indices)
        if not indices:
            raise ValueError("No snapshot_NNNN_i columns found in snapshot CSV.")
        if indices != list(range(len(indices))):
            raise ValueError(
                "Snapshot CSV columns must be contiguous from snapshot_0000.")
        for index in indices:
            if f'snapshot_{index:04d}_q' not in field_names:
                raise ValueError(
                    f"Snapshot CSV missing snapshot_{index:04d}_q column.")
        return indices

    @staticmethod
    def _sweep_csv_indices(field_names, prefix):
        """Return and validate the numeric suffixes for one sweep CSV column family."""
        column_prefix = f'{prefix}_'
        indices = []
        for name in field_names:
            if name.startswith(column_prefix):
                suffix = name[len(column_prefix):]
                if suffix.isdigit():
                    indices.append(int(suffix))

        indices = sorted(indices)
        if not indices:
            raise ValueError(f"No {prefix}_NNNN columns found in sweep CSV.")
        if indices != list(range(len(indices))):
            raise ValueError(
                f"Sweep CSV {prefix}_NNNN columns must be contiguous from 0000.")
        return indices

    @staticmethod
    def _infer_sweep_csv_layout(sweep_dict, field_count, row_count):
        """Infer whether a sweep CSV uses corrected tone columns or legacy point columns."""
        marked_layout = sweep_dict.get('csv_layout')
        if marked_layout is not None:
            marked_layout = str(marked_layout).lower()
            if marked_layout in ('tone_columns', 'point_columns'):
                return marked_layout
            raise ValueError(f"Invalid sweep CSV layout marker {marked_layout!r}.")

        num_tones = int(sweep_dict['num_tones'])
        num_points = int(sweep_dict['num_points'])
        tone_columns_match = (field_count == num_tones and row_count == num_points)
        point_columns_match = (field_count == num_points and row_count == num_tones)

        if tone_columns_match and not point_columns_match:
            return 'tone_columns'
        if point_columns_match and not tone_columns_match:
            return 'point_columns'
        if tone_columns_match and point_columns_match:
            # Unmarked square CSVs are ambiguous. Older exports had no marker,
            # so preserve backward compatibility by treating them as legacy.
            return 'point_columns'

        # Old wideband CSVs were single-trace exports whose metadata still
        # recorded the original multi-tone sweep dimensions.
        if field_count == 1:
            return 'point_columns'

        raise ValueError(
            "Sweep CSV dimensions do not match num_tones/num_points metadata.")

    @staticmethod
    def _read_sweep_csv_columns(data, sweep_indices, prefix, csv_layout,
                                wideband_sweep=False):
        """Load one sweep CSV column family into the internal sweep array shape."""
        columns = np.array([
            np.atleast_1d(data[f'{prefix}_{i:04d}'])
            for i in sweep_indices
        ])
        if csv_layout == 'tone_columns':
            columns = columns.T
            if wideband_sweep and columns.shape[1] == 1:
                columns = columns.T
        return columns

    def send_request(self, message):
        """Send a length-prefixed JSON request to the server and return its response.

        ``message`` is the request ``dict`` (must contain a ``'request'`` key);
        it is JSON-encoded and sent to the server (or the mock).
        """
        if self.mock:
            return self._mock_server.send_request(message)

        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
            try:
                s.connect((self.request_server_address, self.request_server_port))
            except socket.gaierror as e:
                raise ConnectionError(
                    f"Error connecting to request server "
                    f"{(self.request_server_address, self.request_server_port)}: {e}"
                ) from e
            except ConnectionRefusedError as e:
                raise ConnectionError(
                    f"Connection refused connecting to request server "
                    f"{(self.request_server_address, self.request_server_port)}: {e}"
                ) from e
            except OSError as e:
                raise ConnectionError(
                    f"Error connecting to request server "
                    f"{(self.request_server_address, self.request_server_port)}: {e}"
                ) from e
            
            # Send message length + data
            message_data = json.dumps(message).encode()
            message_len = struct.pack('>I', len(message_data))
            s.sendall(message_len + message_data)
            # print(f'sent: {message_data}')

            # Receive message length
            raw_msglen = s.recv(4)
            if not raw_msglen:
                return None
            datalen = struct.unpack('>I', raw_msglen)[0]

            # Pre-allocate bytearray to expected data length and receive the data
            response_data = bytearray(datalen)
            view = memoryview(response_data)
            received_len = 0
            while received_len < datalen:
                packet_len = s.recv_into(view[received_len:], datalen - received_len)
                if packet_len == 0:
                    break
                received_len += packet_len
            if received_len < datalen:
                print(f"Expected {datalen} bytes, but only received {received_len} bytes.")
                return None

            # print(f'received: {response_data}')
            response = json.loads(response_data.decode())
            if isinstance(response, dict) and response.get('adc_overvoltage'):
                print(bcolors.WARNING + f"{message.get('request')}: "
                      f"{response.get('warning', 'ADC over-voltage tripped')}" + bcolors.ENDC)
            return response

    def _initialise_server(self,config_file=None):
        """Ask the server process to initialise itself from a config file."""
        message = {'request': 'initialise_server','config_filename': config_file}
        response = self.send_request(message)
        if response['status'] == 'success':
            self.pull_config()

        return response

    def _initialise_firmware(self,config_file=None):
        """Program and initialise firmware resources for all pipelines."""
        print(bcolors.WARNING + 'Warning: initialize_firmware will reset all pipelines, other clients will be affected.' + bcolors.ENDC)
        message = {'request': 'initialise_firmware', 'config_filename': config_file}
        response = self.send_request(message)
        if response['status'] == 'success':
            self.pull_config()
        return response
    
    def _initialise_pipeline(self,config_file=None):
        """Initialise only this client's configured readout pipeline."""
        message = {'request': 'initialise_pipeline', 'config_filename': config_file}
        response = self.send_request(message)
        if response['status'] == 'success':
            self.pull_config()
        return response

    def ensure_ready(self, config_file=None, level="pipeline"):
        """Ensure the server, firmware, or pipeline is ready before use.

        ``config_file`` is an optional config the server should (re)load first;
        ``level`` selects how much to bring up, one of ``'server'``,
        ``'firmware'``, or ``'pipeline'`` (default).
        """
        message = {'request': 'ensure_ready', 'config_filename': config_file, 'level': level}
        response = self.send_request(message)
        if response['status'] == 'success':
            self.pull_config()
        return response

    def pull_config(self, save_as=None, pull_calibration_files=True):
        """
        Pull the active config file from the server and load it into this client.

        This fetches the desired/applied config file only. Live hardware state
        is not patched into the config; use ``sync_config_from_system()`` when
        you explicitly want to capture current runtime settings into a new
        local config.

        Calibration file paths in the config are detected and the file contents
        are fetched into memory (``self.calibration_files``).  Nothing is written
        to disk until ``save_config()`` is called (or ``save_as`` is provided
        as a convenience shortcut).

        Args:
            save_as: Path to save the config and calibration files to disk.
                     If None, everything stays in memory only.
            pull_calibration_files: If True (default), fetch referenced
                     calibration files from the server into memory.
        """
        message = {'request': 'pull_config'}
        response = self.send_request(message)
        if response['status'] == 'success':
            config_contents = response['config_contents']
            self.config_raw_text = config_contents
            self.config = yaml.safe_load(config_contents)
            self.pipeline_id = self.config.get('firmware', {}).get('pipeline_id', 0)
            print(f'Config pulled from server (pipeline {self.pipeline_id})')

            if pull_calibration_files:
                self._pull_config_cal_files()

            if save_as is not None:
                self.save_config(save_as)
        else:
            return response

    def _pull_config_cal_files(self):
        """
        For each calibration key in the config that holds a string (file path),
        pull the file contents from the server into self.calibration_files.

        Does not write to disk or modify config paths — that happens in
        save_config().
        """
        for path in CAL_FILE_KEYS:
            value = _cal_path_get(self.config, path)
            if not isinstance(value, str):
                continue
            basename = os.path.basename(value)
            if basename in self.calibration_files:
                continue  # already fetched (e.g. shared between keys)
            msg = {'request': 'pull_calibration', 'cal_filename': basename}
            response = self.send_request(msg)
            if response.get('status') == 'success':
                self.calibration_files[basename] = response['cal_contents']
                print(f'  Pulled calibration file: {basename}')
            else:
                print(f'  WARNING: could not pull calibration file {basename} '
                      f'for {_cal_path_str(path)}')

    def save_config(self, filename=None):
        """
        Save the in-memory config dict to a local YAML file.

        If calibration file contents are held in memory (from pull_config),
        they are written to a ``calibrations/`` directory next to the config
        file, and the config paths are rewritten to local relative paths.

        Args:
            filename: Path to write the config file. Defaults to self.config_file.
        """
        if self.config is None:
            raise RuntimeError('No config loaded. Use pull_config() first.')
        if filename is None:
            filename = self.config_file
        if filename is None:
            raise ValueError('No filename specified and no config_file set. Pass a filename.')
        filename = os.path.abspath(filename)
        self.config_file = filename
        self.config_dir = os.path.dirname(filename)

        # Write any in-memory calibration files and rewrite config paths
        config_text = getattr(self, 'config_raw_text', None)
        if self.calibration_files:
            os.makedirs(self.cal_dir, exist_ok=True)
            for basename, contents in self.calibration_files.items():
                dest = os.path.join(self.cal_dir, basename)
                with open(dest, 'w') as f:
                    f.write(contents)
            # Rewrite config paths to local relative form
            for path in CAL_FILE_KEYS:
                value = _cal_path_get(self.config, path)
                if not isinstance(value, str):
                    continue
                basename = os.path.basename(value)
                if basename in self.calibration_files:
                    new_path = os.path.join('calibrations', basename)
                    if config_text is not None:
                        config_text = config_text.replace(value, new_path)
                    _cal_path_set(self.config, path, new_path)

        with open(filename, 'w') as f:
            if config_text is not None:
                f.write(config_text)
            else:
                yaml.dump(self.config, f, default_flow_style=False, sort_keys=False)
        print(f'Config saved to {filename}')

    def push_config(self, push_calibration_files=True, default=True):
        """
        Push the current config to the server.

        If push_calibration_files is True (default), any calibration parameters
        in the config that point to local files are automatically pushed to the
        server's calibrations directory and the paths are rewritten to the
        server-relative form ``pipeline_N/calibrations/filename``.

        The local config is not modified — only the copy sent to the server has
        rewritten paths.

        If default is True (default), make this config the server's persistent
        default for reboot/startup. Set default=False to apply it only to the
        currently running server.
        """
        name = os.path.basename(self.config_file) if self.config_file else 'config.yaml'

        # Deep-copy config so local version is not modified
        import copy
        push_config = copy.deepcopy(self.config)
        pipeline_id = push_config.get('firmware', {}).get('pipeline_id', 0)

        if push_calibration_files:
            for path in CAL_FILE_KEYS:
                value = _cal_path_get(push_config, path)
                if not isinstance(value, str):
                    continue
                # Resolve the local file path
                local_path = self._resolve_local_cal_path(value)
                if local_path is None:
                    print(f'  WARNING: calibration file not found for {_cal_path_str(path)}: {value}')
                    continue
                # Push the file to the server
                self.push_calibration(local_path)
                # Rewrite the config path to server-relative form
                basename = os.path.basename(local_path)
                server_path = f'pipeline_{pipeline_id}/calibrations/{basename}'
                _cal_path_set(push_config, path, server_path)
                print(f'  {_cal_path_str(path)}: pushed {basename}, path -> {server_path}')

        config_contents = yaml.dump(push_config, sort_keys=False)
        message = {
            'request': 'push_config',
            'config_filename': name,
            'config_contents': config_contents,
            'default': bool(default),
        }
        response = self.send_request(message)
        if response['status'] == 'success':
            source = self.config_file or 'memory'
            print(f'Config pushed from {source} to RFSoC')
            for warning in response.get('warnings', []):
                print(f'  WARNING: {warning}')
            return
        else:
            # The server rejected the push (e.g. the config targets a different
            # pipeline than the running server). Surface it loudly rather than
            # silently returning so the caller cannot proceed on a config that
            # was never applied.
            raise ValueError(
                f'Server rejected pushed config: {response.get("message", response)}')

    def _resolve_local_cal_path(self, path_str):
        """
        Resolve a calibration file path string from the config to a local file.

        Tries in order:
          1. As-is (absolute path or cwd-relative)
          2. Relative to the config file directory
          3. Basename only, in a 'calibrations/' subdir next to the config

        Returns the resolved absolute path, or None if not found.
        """
        # 1. As-is
        if os.path.isfile(path_str):
            return os.path.abspath(path_str)
        # 2. Relative to config dir
        rel_to_config = os.path.join(self.config_dir, path_str)
        if os.path.isfile(rel_to_config):
            return os.path.abspath(rel_to_config)
        # 3. Basename in cal_dir
        cal_path = os.path.join(self.cal_dir, os.path.basename(path_str))
        if os.path.isfile(cal_path):
            return os.path.abspath(cal_path)
        return None

    @staticmethod
    def _parse_group_delay_calibration_text(cal_text, source='<memory>'):
        """Parse a path-group-delay CSV into the resonator helper dict format."""
        data = np.genfromtxt(io.StringIO(cal_text), delimiter=',', names=True,
                             autostrip=True)

        if getattr(data, 'dtype', None) is not None and data.dtype.names:
            column_map = {name.lower(): name for name in data.dtype.names}
            freq_key = column_map.get('freq_hz') or column_map.get('frequency_hz')
            tau_key = column_map.get('tau_ns') or column_map.get('group_delay_ns')
            if freq_key is not None and tau_key is not None:
                return {
                    'frequencies': np.asarray(data[freq_key], dtype=float).ravel(),
                    'tau_ns': np.asarray(data[tau_key], dtype=float).ravel(),
                }

        raw = np.loadtxt(io.StringIO(cal_text), delimiter=',', ndmin=2)
        if raw.shape[1] < 2:
            raise ValueError(
                f"Group delay calibration '{source}' must have at least two columns.")
        return {
            'frequencies': np.asarray(raw[:, 0], dtype=float).ravel(),
            'tau_ns': np.asarray(raw[:, 1], dtype=float).ravel(),
        }

    def load_path_group_delay_calibration(self, value=None, pull_if_missing=True):
        """Load ``rf_frontend.path_group_delay_ns`` into an in-memory calibration dict.

        ``value`` is an explicit calibration (dict, array, or file path); when
        ``None`` it is read from the loaded config.  ``pull_if_missing`` pulls
        the config from the server first if none is loaded locally.
        """
        if value is None:
            if self.config is None:
                raise RuntimeError(
                    'No config loaded; pass a calibration entry or load a config first.')
            value = _cal_path_get(self.config, ('rf_frontend', 'path_group_delay_ns'))

        if value is None:
            return None
        if isinstance(value, dict):
            return value
        if not isinstance(value, str):
            arr = np.asarray(value, dtype=float)
            if arr.ndim == 0:
                return float(arr)
            return {
                'frequencies': arr[:, 0].ravel(),
                'tau_ns': arr[:, 1].ravel(),
            }

        basename = os.path.basename(value)
        if basename in self.calibration_files:
            return self._parse_group_delay_calibration_text(
                self.calibration_files[basename], source=basename)

        local_path = self._resolve_local_cal_path(value)
        if local_path is not None:
            with open(local_path, 'r') as file:
                return self._parse_group_delay_calibration_text(
                    file.read(), source=local_path)

        if pull_if_missing:
            response = self.send_request({
                'request': 'pull_calibration',
                'cal_filename': basename,
            })
            if response.get('status') == 'success':
                cal_text = response['cal_contents']
                self.calibration_files[basename] = cal_text
                return self._parse_group_delay_calibration_text(
                    cal_text, source=basename)

        raise FileNotFoundError(
            'Could not resolve path-group-delay calibration entry '
            f"'{value}'. Save the config locally or pull calibration files first.")


    def push_calibration(self, calibration_file):
        """Upload one local calibration file (``calibration_file`` path) to the
        RFSoC server, keyed by its basename."""
        with open(calibration_file,'r') as file:
            cal = file.read()
        cal_filename=os.path.basename(calibration_file)
        message = {'request':'push_calibration',
                   'cal_filename':cal_filename,
                   'cal_contents':cal}
        response = self.send_request(message)
        if response['status'] == 'success':
            print(f'Pushed {cal_filename} to RFSoC')
        else:
            return response

    def pull_calibration(self, remote_file, destination_file=None):
        """Download one calibration file from the RFSoC server.

        ``remote_file`` is the server-side filename; ``destination_file`` is
        the local path to write (defaults to the config dir + basename).
        """
        if destination_file is None:
            destination_file = os.path.join(self.config_dir, os.path.basename(remote_file))
        message = {'request':'pull_calibration',
                   'cal_filename':remote_file}
        response = self.send_request(message)
        if response['status'] == 'success':
            cal = response['cal_contents']
            with open(destination_file,'w') as file:
                file.write(cal)
            print(f'Written calibration {os.path.basename(remote_file)} from RFSoC to {destination_file}')
        else:
            return response

    def hard_reset(self):
        """Request a full firmware reset that affects all pipelines."""
        print(bcolors.WARNING + 'Warning: hard_reset will reset all pipelines, other clients will be affected.' + bcolors.ENDC)
        message = {'request':'hard_reset'}
        return self.send_request(message)

    def cancel_all_tasks(self):
        """Cancel all currently running asynchronous server tasks."""
        message = {'request': 'cancel'}
        return self.send_request(message)

    def get_info(self, sections=None):
        """Get structured system information by section.

        Parameters
        ----------
        sections : str, list of str, ``'all'``, or ``'list'``, optional
            Which sections to include.  ``None`` returns the default set;
            ``'all'`` includes the expensive sections (diagnostics, config,
            calibrations, resonators, registers, ...) as well. Call
            ``get_info('list')`` to discover the available section names (it
            returns ``{'all': [...], 'default': [...]}``) rather than relying on
            this docstring. A string returns that section directly; a list
            returns a list of section dictionaries in the same order.

        Every section describes the *server* (the RFSoC), including
        ``'versions'``: ``souk_readout_tools_version`` there is the board's
        installed version, not this host's. Compare it against the local
        ``souk_readout_tools.__version__`` to check the two are in step.

        Returns
        -------
        dict or list
            With ``None`` or ``'all'``, returns ``{section_name: section_dict}``.
            With ``'list'``, returns the section-name catalogue. With a single
            section string, returns that section dict. With a list, returns a
            list of section dicts in the requested order.
        """
        message = {'request': 'get_info'}
        if sections is not None:
            message['sections'] = sections
        response = self.send_request(message)
        if response['status'] == 'success':
            return response['data']
        else:
            print(f"Error getting info: {response.get('message', 'unknown error')}")
            return response

    def get_timing_status(self):
        """Return PTP/chrony timing status reported by the RFSoC monitor."""
        response = self.send_request({'request': 'get_timing_status'})
        if response['status'] == 'success':
            return response['data']
        else:
            print(f"Error getting timing status: {response.get('message', 'unknown error')}")
            return response

    # ---- v7.10 firmware timed sync (telescope-time-aligned) ----
    # Four building blocks for one-board and (future) multi-board synchronisation.
    # Multi-board flow: timed_sync_ready(T) on every board with a common absolute T,
    # then timed_sync_arm(target_unix_s=T) on each, then timed_sync_check() on each.

    def timed_sync_needed(self, align_tol_s=DEFAULT_ALIGN_TOL_S):
        """Report whether this board needs a firmware timed sync, and whether it can do one.

        Reads the firmware telescope-time (TT) alignment (how far the PPS-latched TT
        sits from the integer-second boundary) and the system readiness (PTP locked +
        TSU 1-PPS strobe healthy). ``needs_sync`` is True if no timed sync has been
        armed since the server started or the TT has drifted off the boundary by more
        than ``align_tol_s``; ``can_sync`` is True only when PTP and the PPS are both
        ready.

        Parameters
        ----------
        align_tol_s : float
            Off-boundary tolerance: |pps_boundary_offset_s| above this marks the TT as
            drifted (needs_sync). Defaults to 1e-4 (0.1 ms); a fresh load is ~1 us.

        Returns
        -------
        dict with keys:
            needs_sync : bool -- True if no timed sync has been armed since the server
                started, or the TT has drifted off the second boundary (> ~50 us).
            reason : str -- human-readable explanation of needs_sync.
            ever_synced : bool -- whether a timed sync has been armed this server session.
            can_sync : bool -- True only when PTP is locked to a grandmaster AND the TSU
                1-PPS strobe is healthy (i.e. ptp_ready and pps_active).
            ptp_ready : bool -- PTP is locked to a grandmaster.
            pps_active : bool -- the TSU 1-PPS strobe is healthy.
            readiness_reasons : list[str] -- why can_sync is False (empty when ready).
            align_tol_s : float -- the off-boundary tolerance used for needs_sync.
            pps_boundary_offset_s : float -- how far the PPS-latched TT sits off the
                integer second, folded to +/-0.5 s. The precise (~us) alignment metric.
            system_offset_s : float -- last_pps_unix_s minus the host Linux clock. COARSE,
                whole-second check only (its sub-second part is just time-since-PPS + read
                latency, NOT a clock error); use pps_boundary_offset_s for precision.
            last_pps_tt : int -- raw TT (fabric clocks since the UNIX epoch) latched at the
                last PPS edge. The firmware exposes no live internal-TT counter, so this is
                the most recent TT readback, not the instantaneous current TT.
            last_pps_unix_s : float -- last_pps_tt as UNIX seconds (sits ~on an integer
                second, so it reads ~N.9999/N.0000).
            last_pps_utc : str -- last_pps_unix_s as an ISO-8601 UTC string.
        """
        response = self.send_request({'request': 'timed_sync_needed',
                                      'align_tol_s': float(align_tol_s)})
        if response['status'] == 'success':
            return response['result']
        print(f"Error checking timed-sync need: {response.get('message', 'unknown error')}")
        return response

    def timed_sync_ready(self, target_unix_s=None, seconds_from_now=None):
        """Check whether the board is ready to fire a timed sync at a target second.

        Verifies PTP is ready, the PPS strobe is active, and the target is in the future
        relative to the server clock, the firmware telescope time, AND your own client
        clock. Pass an absolute ``target_unix_s`` (UNIX seconds) OR a relative
        ``seconds_from_now`` (not both). For a coordinated multi-board sync, call this on
        every board with the SAME absolute ``target_unix_s`` and proceed only if all
        return ready=True. No firmware state is changed.

        Returns
        -------
        dict with keys:
            ready : bool -- can_sync AND the target is in the future on all clocks below.
            checks : dict -- the individual gates:
                ptp_ready, pps_active (as in timed_sync_needed); and
                target_future_server / target_future_firmware / target_future_client --
                target is >1 s ahead of the server clock / firmware TT / your client clock.
            reasons : list[str] -- why ready is False (empty when ready).
            target_tt_unix_s : float -- the resolved target second (quantised to a whole
                second). Default lead is 5 s past the firmware TT if no target is given.
            target_tt_utc : str -- target_tt_unix_s as an ISO-8601 UTC string.
            server_now_unix_s / server_now_utc : the RFSoC server clock at the check.
            client_now_unix_s / client_now_utc : your local clock at the check (added
                client-side so you can compare the target against both ends).
            firmware_last_pps_unix_s / firmware_last_pps_utc : the TT latched at the last
                PPS edge. No live internal-TT readback exists, so the future-vs-firmware
                check has ~1 s resolution.
            pps_boundary_offset_s : float -- PPS-latched TT offset from the integer second
                (the precise alignment metric).
        """
        if target_unix_s is not None and seconds_from_now is not None:
            raise ValueError("give target_unix_s OR seconds_from_now, not both")
        message = {'request': 'timed_sync_ready'}
        if target_unix_s is not None:
            message['target_unix_s'] = target_unix_s
        if seconds_from_now is not None:
            message['seconds_from_now'] = seconds_from_now
        response = self.send_request(message)
        if response['status'] != 'success':
            print(f"Error checking timed-sync readiness: {response.get('message', 'unknown error')}")
            return response
        result = response['result']
        # Also check the target against OUR OWN clock (the user's "relative to client
        # time"): the server returns its clock so we can compare both ends independently.
        client_now = time.time()
        target_future_client = result['target_tt_unix_s'] > client_now + 1
        result['client_now_unix_s'] = client_now
        result['client_now_utc'] = unix_to_iso(client_now)
        result['checks']['target_future_client'] = target_future_client
        if not target_future_client:
            result['reasons'].append(
                f"target {time.ctime(result['target_tt_unix_s'])} is not >1 s ahead of client "
                f"time {time.ctime(client_now)}")
            result['ready'] = False
        return result

    def timed_sync_arm(self, target_unix_s=None, seconds_from_now=None,
                       mrst=False, reload_tt='auto', wait=False, force=False):
        """Perform a firmware timed sync: arm a reset+sync at a chosen future second.

        Arms the firmware to fire a reset+sync when the running telescope-time counter
        reaches the target second; the firmware re-aligns to the PPS at fire (this is the
        low-overhead resync). Returns as soon as it is armed -- the firmware fires
        autonomously -- unless ``wait`` is True. Pass an absolute ``target_unix_s`` OR a
        relative ``seconds_from_now`` (default 5 s if neither). The server refuses unless
        PTP and the PPS strobe are ready; pass ``force=True`` to try anyway.

        The TT counter *value* is reloaded only when needed: ``reload_tt='auto'`` (default)
        reloads only if the TT is unset or has drifted ~1 s from the clock (rare -- ~7 days
        at 1.6 ppm); ``True`` forces it; ``False`` skips it. A reload blocks ~3-4 s on PPS
        edges, so a plain arm is fast. ``mrst=True`` adds an early reset of the DSP timing
        network.

        Returns
        -------
        dict with keys:
            target_tt_unix_s : float -- the resolved target second the sync will fire on
                (quantised to a whole second), UNIX seconds.
            target_tt_utc : str -- target_tt_unix_s as an ISO-8601 UTC string.
            target_tt_value : int -- the target expressed in telescope-time counter units,
                i.e. fabric clock ticks since the UNIX epoch = round(target_tt_unix_s *
                clk_hz). This is the actual value written to the timed_sync_time register,
                NOT int(target_tt_unix_s) -- it is ~3.07e8x larger (clk_hz ticks per second).
            clk_hz : int -- fabric/DSP clock rate (ticks per second), ~307.2e6.
            countdown_remaining_s : float -- fabric clock ticks until the sync fires, as
                seconds, read just after arming. With wait=False this is ~the lead time;
                with wait=True it has elapsed to ~0.
            armed_at_unix_s : float -- the host wall-clock instant the arm registers were
                written (just `time.time()` at arm). It is NOT a second boundary -- it is
                simply "when we armed", whereas target_tt_unix_s is the integer second we
                aim at.
            armed_at_utc : str -- armed_at_unix_s as an ISO-8601 UTC string.
            reloaded_tt : bool -- whether the TT counter *value* was reloaded this call (the
                slow ~3-4 s update_internal_time). 'auto' reloads only if the TT was unset or
                had drifted ~1 s; True forces it; False skips it.
            fired : bool -- whether THIS call blocked until the sync fired. It just reflects
                ``wait``: True only when wait=True (we waited). With wait=False (default) the
                call returns once armed and the firmware fires autonomously later, so fired
                is False -- use timed_sync_check() afterwards to confirm it actually landed.
        """
        if target_unix_s is not None and seconds_from_now is not None:
            raise ValueError("give target_unix_s OR seconds_from_now, not both")
        message = {'request': 'timed_sync_arm', 'mrst': bool(mrst),
                   'reload_tt': reload_tt, 'wait': bool(wait), 'force': bool(force)}
        if target_unix_s is not None:
            message['target_unix_s'] = target_unix_s
        if seconds_from_now is not None:
            message['seconds_from_now'] = seconds_from_now
        response = self.send_request(message)
        if response['status'] == 'success':
            return response['result']
        print(f"Error arming timed sync: {response.get('message', 'unknown error')}")
        return response

    def timed_sync_check(self, resample_drift=False, align_tol_s=DEFAULT_ALIGN_TOL_S):
        """Check whether the firmware telescope time is aligned, and report its drift.

        FAST and non-blocking by default. Reads how far the PPS-latched TT sits from the
        integer-second boundary (``aligned`` if |offset| < ``align_tol_s``) and reports the
        *instant* drift = ``pps_boundary_offset_s / time_since_tt_load_s`` (~1.6 ppm typical,
        fabric clock vs PPS). The reference is the last TT *load* (``set_telescope_time`` or
        an arm that reloaded), NOT the last sync -- a sync does not reload the TT, so the
        offset keeps accumulating across syncs. The server tracks the load time this session,
        so ``drift_ppm`` is None after a restart with no load (use ``resample_drift`` then).
        ``last_sync_*`` (firmware tt_sync register) is reported for "time since last sync"
        only and survives a restart. ``last_armed`` echoes the last timed sync this server armed.

        Parameters
        ----------
        resample_drift : bool
            If True, ALWAYS run the slow multi-second drift sampler (adds ~5 s) and return it
            as ``drift_resampled_ppm``. Even when False, the sampler runs AUTOMATICALLY as a
            fallback whenever the instant drift is unavailable (no TT load cached this
            session) -- so a drift value is returned either way. Default False.
        align_tol_s : float
            Tolerance for the ``aligned`` verdict: |pps_boundary_offset_s| under this
            counts as aligned. Defaults to 1e-4 (0.1 ms); a fresh load is ~1 us.

        Returns
        -------
        dict with keys:
            aligned : bool -- True if |pps_boundary_offset_s| < align_tol_s (a fresh load
                is ~1 us).
            align_tol_s : float -- the tolerance used for the aligned verdict.
            pps_boundary_offset_s : float -- PPS-latched TT offset from the integer second,
                folded to +/-0.5 s. The precise alignment metric; equals drift_offset_s.
            drift_offset_s : float -- the drift in seconds accumulated since the last TT load
                (same value as pps_boundary_offset_s, named for the drift context).
            system_offset_s : float -- last_pps_unix_s minus the host Linux clock; a COARSE
                whole-second sanity check, not a precise offset (see timed_sync_needed).
            last_pps_tt / last_pps_unix_s / last_pps_utc -- the TT latched at the last PPS
                (the firmware exposes no live internal-TT readback).
            last_sync_tt / last_sync_unix_s / last_sync_utc -- the TT of the last firmware
                sync (tt_sync register); None if no sync has fired since the FPGA was loaded.
            time_since_last_sync_s : float | None -- time since the last sync fired (display).
            tt_loaded_unix_s / tt_loaded_utc -- when the server last loaded the TT (the drift
                reference); None if no load this session.
            time_since_tt_load_s : float | None -- elapsed since that load (drift denominator).
            drift_ppm : float | None -- INSTANT TT-vs-PPS drift estimate (None when no load
                this session or too little time has elapsed, ~< 2 s -- then read
                drift_resampled_ppm instead).
            drift_resampled_ppm : float | None -- the slow-sampled drift, present when
                resample_drift=True OR when the instant estimate was unavailable (auto
                fallback); else None.
            strobe_healthy : bool -- the TSU 1-PPS strobe is healthy.
            last_armed : dict | None -- the result dict of the last timed_sync_arm this
                server armed (None if none armed this session).
        """
        response = self.send_request({'request': 'timed_sync_check',
                                      'resample_drift': bool(resample_drift),
                                      'align_tol_s': float(align_tol_s)})
        if response['status'] == 'success':
            return response['result']
        print(f"Error checking timed sync: {response.get('message', 'unknown error')}")
        return response

    def set_telescope_time(self, force=False):
        """Load the firmware telescope time (TT) on the pipeline from the PPS-disciplined clock.

        Stages the next integer second and lets the firmware latch it into the TT counter
        on the next PPS edge, so the TT should read real (PTP-disciplined) UNIX time --
        check ``acc_tt_ok`` in the result: the data carries the accumulator's copy of
        the TT, which has failed to follow a load. BLOCKS a few seconds (it waits on PPS edges). The server refuses unless PTP is
        locked to a grandmaster and the TSU 1-PPS strobe is healthy; pass ``force=True`` to
        try anyway. This is the one-shot "set the clock" you run once the timing system is
        up; to arm a deterministic (multi-board) resync at a chosen future second use
        :meth:`timed_sync_arm`.

        Returns
        -------
        dict with keys:
            loaded : bool -- always True on success (the TT load was staged and latched).
            aligned : bool -- True if the resulting PPS-latched TT is within ~50 us of the
                second boundary.
            pps_boundary_offset_s : float -- PPS-latched TT offset from the integer second
                (the precise alignment metric).
            system_offset_s : float -- last_pps_unix_s minus the host Linux clock; COARSE
                whole-second sanity only.
            last_pps_tt : int -- raw TT (fabric clocks since the epoch) at the last PPS.
            last_pps_unix_s : float -- last_pps_tt as UNIX seconds (sits ~on a second
                boundary; no live internal-TT readback exists).
            last_pps_utc : str -- last_pps_unix_s as an ISO-8601 UTC string.
            clk_hz : int -- fabric/DSP clock rate (ticks per second), ~307.2e6.
            acc_tt_unix_s, acc_tt_offset_s, acc_tt_ok -- the **accumulator's** TT
                (the one the data carries) against the server clock. Everything
                above reads the sync block's copy, which has read correct while
                the accumulator's was days off; ``warning`` says so when it is.
        """
        response = self.send_request({'request': 'set_telescope_time', 'force': bool(force)})
        if response['status'] == 'success':
            return response['result']
        print(f"Error setting telescope time: {response.get('message', 'unknown error')}")
        return response

    def health_check(self):
        """Quick system health summary for intermittent polling.

        Returns
        -------
        dict
            Compact health indicators including initialisation_level,
            clock_locked, timing_state, timing_ready, streaming/sweeping
            state, saturation/overflow bools, tone_count, client_count,
            and resonator tracking status.
        """
        message = {'request': 'health_check'}
        response = self.send_request(message)
        if response['status'] == 'success':
            return response['data']
        else:
            print(f"Error getting health check: {response.get('message', 'unknown error')}")
            return response

    def sync_config_from_system(self, save_as=None):
        """
        Update the in-memory config with live hardware state from the server.

        Fetches system information and writes the current firmware settings
        back into config['firmware']['defaults'], current regular/blind tone
        frequencies/amplitudes/phases into the defaults section, and the
        current RF peripheral state (attenuator dB values, amp bypass
        state) into config['rf_frontend'].  This captures the running
        state so that save_config() or push_config() will persist it.

        Does not write to disk unless ``save_as`` is provided — call
        save_config() afterwards to save.
        Returns the updated config dict; inspect ``self.config`` directly to
        see what was synced.
        """
        if self.config is None:
            raise RuntimeError('No config loaded. Use pull_config() or load a config file first.')

        sections = ['server', 'pipeline', 'rfdc', 'tones', 'clock']
        info_list = self.get_info(sections)
        if not isinstance(info_list, list) or len(info_list) != len(sections):
            raise RuntimeError(f'Failed to get info: {info_list}')
        info = dict(zip(sections, info_list))
        if 'server' not in info:
            raise RuntimeError(f'Failed to get info: {info}')

        pipeline = info.get('pipeline', {})
        rfdc = info.get('rfdc', {})
        tones = info.get('tones', {})

        clock_source = (info.get('clock') or {}).get('source')
        if clock_source in ('internal', 'external'):
            self.config.setdefault('firmware', {})['clock_source'] = clock_source

        defaults = self.config.setdefault('firmware', {}).setdefault('defaults', {})
        # sync_delay can no longer be set (v7.11: the mixer owns RX/TX delay).
        defaults.pop('sync_delay', None)

        # Direct mappings: (source_section, source_key) -> defaults key
        DIRECT_MAPS = [
            (pipeline, 'acc_len',                   'acc_len'),
            (pipeline, 'internal_loopback',         'internal_loopback'),
            (pipeline, 'psb_scale',                 'psb_scale'),
            (pipeline, 'psb_fftshift',              'psb_fftshift'),
            (pipeline, 'pfb_fftshift',              'pfb_fftshift'),
            (rfdc,     'dsa',                       'dsa'),
            (rfdc,     'dac_duc_mixer_frequency_hz', 'dac_duc_mixer_frequency_hz'),
            (rfdc,     'adc_ddc_mixer_frequency_hz', 'adc_ddc_mixer_frequency_hz'),
        ]
        for src, info_key, defaults_key in DIRECT_MAPS:
            if info_key in src and src[info_key] is not None:
                defaults[defaults_key] = src[info_key]

        # VOP — use dac0 value
        if rfdc.get('vop_dac0') is not None and rfdc['vop_dac0'] != 0:
            defaults['vop'] = int(rfdc['vop_dac0'])

        # Mixer scale modes
        if rfdc.get('mixer_scale_1p0_dac0') is not None:
            defaults['dac_mixer_scale_1p0'] = bool(rfdc['mixer_scale_1p0_dac0'])
        if rfdc.get('mixer_scale_1p0_adc') is not None:
            defaults['adc_mixer_scale_1p0'] = bool(rfdc['mixer_scale_1p0_adc'])

        # Nyquist zone — use DAC0 value
        if rfdc.get('nyquist_zone_dac0') is not None:
            defaults['nyquist_zone'] = int(rfdc['nyquist_zone_dac0'])

        # DAC inverse-sinc filter — use DAC0 value
        if rfdc.get('inverse_sinc_filter_enabled_dac0') is not None:
            defaults['dac_inverse_sinc_filter_enabled'] = bool(
                rfdc['inverse_sinc_filter_enabled_dac0'])

        # QMC settings from DAC0
        dac_qmc = rfdc.get('qmc_settings_dac0')
        if dac_qmc is not None:
            if 'GainCorrectionFactor' in dac_qmc:
                defaults['dac_qmc_gain'] = dac_qmc['GainCorrectionFactor']
            if 'OffsetCorrectionFactor' in dac_qmc:
                defaults['dac_qmc_offset'] = dac_qmc['OffsetCorrectionFactor']
            if 'PhaseCorrectionFactor' in dac_qmc:
                defaults['dac_qmc_phase'] = dac_qmc['PhaseCorrectionFactor']

        # QMC settings from ADC
        adc_qmc = rfdc.get('qmc_settings_adc')
        if adc_qmc is not None:
            if 'GainCorrectionFactor' in adc_qmc:
                defaults['adc_qmc_gain'] = adc_qmc['GainCorrectionFactor']
            if 'OffsetCorrectionFactor' in adc_qmc:
                defaults['adc_qmc_offset'] = adc_qmc['OffsetCorrectionFactor']
            if 'PhaseCorrectionFactor' in adc_qmc:
                defaults['adc_qmc_phase'] = adc_qmc['PhaseCorrectionFactor']

        # Tone state.  Preserve the configured regular/blind split when the
        # live tone count still matches the config metadata.
        blind_indices = tones.get('blind_indices') or []
        regular_indices = tones.get('regular_indices') or []
        split_blind = bool(blind_indices) and tones.get('metadata_matches_config', False)

        def _take(values, indices):
            """Select indexed values while preserving None for unavailable state."""
            if values is None:
                return None
            return [values[i] for i in indices]

        if split_blind:
            if tones.get('frequencies_hz') is not None:
                defaults['frequencies'] = _take(tones['frequencies_hz'], regular_indices)
                defaults['blind_frequencies'] = _take(tones['frequencies_hz'], blind_indices)
            if tones.get('amplitudes') is not None:
                defaults['amplitudes'] = _take(tones['amplitudes'], regular_indices)
                defaults['blind_amplitudes'] = _take(tones['amplitudes'], blind_indices)
            if tones.get('phases_rad') is not None:
                defaults['phases'] = _take(tones['phases_rad'], regular_indices)
                defaults['blind_phases'] = _take(tones['phases_rad'], blind_indices)
            if tones.get('blind_spans') is not None:
                defaults['blind_spans'] = tones['blind_spans']
        else:
            if tones.get('frequencies_hz') is not None:
                defaults['frequencies'] = tones['frequencies_hz']
            if tones.get('amplitudes') is not None:
                defaults['amplitudes'] = tones['amplitudes']
            if tones.get('phases_rad') is not None:
                defaults['phases'] = tones['phases_rad']
            defaults['blind_frequencies'] = []
            defaults['blind_amplitudes'] = []
            defaults['blind_phases'] = []
            defaults['blind_spans'] = []

        # RF frontend peripheral state (attenuator, amp bypass)
        rf_response = self.get_rf_peripheral_status()
        rf_status = rf_response.get('result', {}) if isinstance(rf_response, dict) else {}
        rf = self.config.setdefault('rf_frontend', {})
        atten = rf.setdefault('attenuator', {})
        bypass = rf.setdefault('bypass_amps', {})
        rf_enabled = isinstance(rf_status, dict) and rf_status.get('enabled')
        readable_attenuation = rf_enabled and (
            rf_status.get('hardware')
            or rf_status.get('attenuator_backend') == 'fixed'
        )
        if readable_attenuation:
            atten['tx_value_db'] = rf_status.get('tx_attenuation_db')
            atten['rx_value_db'] = rf_status.get('rx_attenuation_db')
            if 'tx_amp_bypass' in rf_status:
                bypass['tx_amp_bypass'] = rf_status['tx_amp_bypass']
            if 'rx_amp_bypass' in rf_status:
                bypass['rx_amp_bypass'] = rf_status['rx_amp_bypass']
            if not rf_status.get('supports_bypass_amps', False):
                bypass['tx_amp_bypass'] = None
                bypass['rx_amp_bypass'] = None
        else:
            atten['tx_value_db'] = None
            atten['rx_value_db'] = None
            bypass['tx_amp_bypass'] = None
            bypass['rx_amp_bypass'] = None

        lna_response = self.get_lna_controller_status()
        lna_status = lna_response.get('result', {}) if isinstance(lna_response, dict) else {}
        if isinstance(lna_status, dict) and lna_status.get('enabled'):
            lna_cfg = self.config.setdefault('cryostat', {}).setdefault('lna_bias', {})
            for src, dst in (
                ('backend', 'backend'),
                ('lna_channel', 'lna_channel'),
                ('bias_voltage_v', 'bias_voltage_v'),
                ('soft_off', 'soft_off'),
                ('method', 'method'),
                ('blind', 'blind'),
            ):
                if src in lna_status and lna_status[src] is not None:
                    lna_cfg[dst] = lna_status[src]

        n_changed = sum(1 for _, _, k in DIRECT_MAPS if k in defaults)
        n_regular_tones = len(defaults.get("frequencies", []))
        n_blind_tones = len(defaults.get("blind_frequencies", []))
        n_tones = n_regular_tones + n_blind_tones
        # The raw text from pull_config() is now stale because this method
        # intentionally creates a new captured config.
        self.config_raw_text = None
        print(f'Config captured from live system state '
              f'({n_changed} parameters, {n_tones} tones, '
              f'{n_blind_tones} blind)')
        if save_as is not None:
            self.save_config(save_as)
        print('Use save_config() to write to disk, or push_config() to persist on the server.')
        return self.config

    def sync_config_to_local(self, save_as=None):
        """Capture current runtime settings into this client's local config.

        ``save_as`` optionally writes the synced config to that path (otherwise
        it is only updated in memory).
        """
        return self.sync_config_from_system(save_as=save_as)

    def set_parameter(self, param_name, param_value, **kwargs):
        """Set a named server/firmware parameter.

        Parameters
        ----------
        param_name : str
            Name of a server-registered parameter, e.g. ``'sample_rate_hz'``,
            ``'tone_frequencies'``, ``'tone_powers'``, ``'tone_amplitudes'``,
            ``'tone_phases'``, ``'fft_shift'``, ``'tx_attenuation_db'``,
            ``'rx_attenuation_db'``.  Most named setters on this client
            (``set_sample_rate`` etc.) are thin wrappers over this.
        param_value
            New value, in the type/shape the server expects for that
            parameter (scalar, array-like, or dict as appropriate).
        **kwargs
            Extra fields merged into the request and interpreted by the
            server's handler for ``param_name``. Tone-setting handlers accept
            ``autosync`` and ``mrst``.
        """
        message = {'request': 'set', 'param': param_name, 'value': param_value}
        message.update(kwargs)
        response = self.send_request(message)
        if response['status'] == 'success':
            return response
        else:
            print(f"Error setting parameter {param_name}: {response['message']}")
            return response

    def get_parameter(self, param_name, **kwargs):
        """Get a named server/firmware parameter, with optional request metadata.

        Parameters
        ----------
        param_name : str
            Name of a server-registered parameter (see
            :py:meth:`set_parameter` for examples).
        **kwargs
            Extra fields merged into the request and interpreted by the
            server's handler for ``param_name``.  For power-related
            parameters this includes ``reference_plane`` (one of ``'dac'``,
            ``'rf_output'``, ``'adc_input'``, ``'detector'``); other handlers
            accept their own qualifiers.
        """
        message = {'request': 'get', 'param': param_name}
        message.update(kwargs)
        response = self.send_request(message)
        if response['status'] == 'success':
            return response['value']
        else:
            print(f"Error getting parameter {param_name}: {response['message']}")
            return response

    def set_sample_rate(self, sample_rate_hz):
        """Set the accumulator rate (Hz).

        On success, return requested_value, applied value, acc_len,
        sample_rate_hz and warnings (empty for an exact setting). Applied
        values come from register readback, not a cadence measurement.
        On failure, return status='error' and a message.
        """
        return self.set_parameter('sample_rate_hz',sample_rate_hz)

    def get_sample_rate(self):
        """Return the accumulator sample rate in Hz."""
        return self.get_parameter('sample_rate_hz')

    def get_time_anchor(self):
        """The server clock, accumulation count and accumulator TT, read together.

        Pairs real (server, PTP-disciplined) time with the packet counter every
        sample carries, so a capture can be placed in time whatever its TT says
        (``stream_file.capture_time_model``). ``get_samples`` takes one before
        and one after each capture. Returns ``None`` if the server cannot
        provide one (older servers, firmware not ready).
        """
        if self.mock:
            return None
        try:
            response = self.send_request({'request': 'get_time_anchor'})
        except ConnectionError:
            return None
        if response.get('status') != 'success':
            return None
        return response.get('result')

    def get_telescope_time(self):
        """Return the accumulator's telescope time (raw fabric ticks), the TT the
        data is stamped with. Not the sync block's PPS-latched copy that
        ``get_info('sync')['last_pps_*']`` reports; the two can disagree, see
        ``get_info('sync')['acc_tt_ok']``."""
        return self.get_parameter('telescope_time')

    def set_tone_frequencies(self, tone_frequencies, autosync=False, mrst=False,
                             compensate_rx_ticks=0, snap=None):
        """Set the active ``tone_frequencies`` (array-like, Hz).

        ``compensate_rx_ticks`` (int): if non-zero, add a per-tone RX phase
        offset to cancel the RX-vs-TX path delay (in 307.2 MHz clock ticks)
        seen when setting tones without a sync (``autosync=False``). Pass 14336
        (the measured ~46.67 us delay) to enable.

        ``snap``: the server moves the tones onto the accumulation-rate grid
        when the config's ``snap_tones_to_acc_grid`` is on (the default; see
        doc/tone_frequency_snapping.md). ``False``/``True`` overrides that for
        this call only, e.g. for an unsnapped A/B comparison.
        """
        tone_frequencies = np.atleast_1d(tone_frequencies).tolist()
        extra = {} if snap is None else {'snap': bool(snap)}
        return self.set_parameter(
            'tone_frequencies', tone_frequencies, autosync=bool(autosync), mrst=bool(mrst),
            compensate_rx_ticks=int(compensate_rx_ticks), **extra)

    def get_tone_frequencies(self,detailed_output=False,refresh_shadow_copy=False):
        """Return active tone frequencies; with ``detailed_output=True`` return
        the per-tone metadata dict instead of the bare frequency array.
        ``refresh_shadow_copy=True`` first re-reads the server's RAM copy of the
        LO control registers from the firmware, so words written outside the
        server are kept by later tone writes rather than put back."""
        if detailed_output:
            return self.get_parameter('tone_frequencies_detailed', refresh_shadow_copy=refresh_shadow_copy)
        else:
            return np.atleast_1d(self.get_parameter('tone_frequencies', refresh_shadow_copy=refresh_shadow_copy))

    def get_tone_metadata(self):
        """Return tone role metadata, including regular/blind indices."""
        return self.get_parameter('tone_metadata')

    def get_blind_tone_indices(self):
        """Return integer indices of tones marked as blind monitors."""
        metadata = self.get_tone_metadata()
        return np.asarray(metadata.get('blind_indices', []), dtype=int)

    def get_regular_tone_indices(self):
        """Return integer indices of tones marked as regular readout tones."""
        metadata = self.get_tone_metadata()
        return np.asarray(metadata.get('regular_indices', []), dtype=int)

    def _update_tone_defaults_from_blind_result(self, result):
        """Patch local config defaults from a blind-tone server operation result."""
        defaults_update = result.get('config_defaults') if isinstance(result, dict) else None
        if defaults_update is None or self.config is None:
            return
        defaults = self.config.setdefault('firmware', {}).setdefault('defaults', {})
        for key, value in defaults_update.items():
            defaults[key] = value
        self.config_raw_text = None

    def get_blind_tones(self, reference_plane='detector'):
        """Return current blind-tone state and user-facing indices.

        ``reference_plane`` ('dac', 'rf_output', 'adc_input', or 'detector')
        sets the plane any reported powers are referred to.
        """
        response = self.send_request({
            'request': 'get_blind_tones',
            'reference_plane': reference_plane,
        })
        if response.get('status') != 'success':
            print(f"Error getting blind tones: {response.get('message')}")
            return response
        return response['result']

    def set_blind_tones(self, frequencies, amplitudes=None, phases=None,
                        spans=None, powers_dbm=None,
                        reference_plane='detector',
                        optimise_dynamic_range=False,
                        rx_policy='protect',
                        autosync=False, mrst=False):
        """Create or replace blind tones interactively.

        The server snapshots the currently active regular tones, appends the
        supplied blind tones, updates its in-memory tone
        metadata, and immediately applies to firmware.

        Parameters
        ----------
        frequencies : array-like
            Blind-tone frequencies (Hz).
        amplitudes : array-like or None, optional
            Per-tone amplitudes; server default used when ``None``.
        phases : array-like or None, optional
            Per-tone phases (radians); server default used when ``None``.
        spans : array-like or None, optional
            Per-tone sweep spans (Hz) recorded with the blind tones.
        powers_dbm : array-like or None, optional
            Per-tone powers (dBm at ``reference_plane``); used instead of
            ``amplitudes`` when given.
        reference_plane : str, optional
            Plane ``powers_dbm`` is specified at (default ``'detector'``).
        optimise_dynamic_range : bool, optional
            Re-optimise DAC bit utilisation when applying (default ``False``).
        rx_policy : str, optional
            RX-path policy when applying, as in :py:meth:`set_tone_powers`
            (default ``'protect'``).
        autosync : bool, optional
            If True, trigger a firmware sync (default False now under v7.10) after applying tone
            frequency/amplitude changes.
        """
        message = {
            'request': 'set_blind_tones',
            'frequencies': np.atleast_1d(frequencies).tolist(),
            'reference_plane': reference_plane,
            'optimise_dynamic_range': optimise_dynamic_range,
            'rx_policy': rx_policy,
            'autosync': bool(autosync),
            'mrst': bool(mrst),
        }
        if amplitudes is not None:
            message['amplitudes'] = np.atleast_1d(amplitudes).tolist()
        if phases is not None:
            message['phases'] = np.atleast_1d(phases).tolist()
        if spans is not None:
            message['spans'] = np.atleast_1d(spans).tolist()
        if powers_dbm is not None:
            message['powers_dbm'] = np.atleast_1d(powers_dbm).tolist()
        response = self.send_request(message)
        if response.get('status') != 'success':
            print(f"Error setting blind tones: {response.get('message')}")
            return response
        self._update_tone_defaults_from_blind_result(response['result'])
        return response

    def remove_blind_tones(self, autosync=False, mrst=False):
        """Remove blind tones and leave the current regular tones active."""
        response = self.send_request({
            'request': 'remove_blind_tones',
            'autosync': bool(autosync),
            'mrst': bool(mrst),
        })
        if response.get('status') != 'success':
            print(f"Error removing blind tones: {response.get('message')}")
            return response
        self._update_tone_defaults_from_blind_result(response['result'])
        return response

    def set_tone_amplitudes(self, tone_amplitudes, autosync=False, mrst=False):
        """Set the per-tone amplitude scale factors from ``tone_amplitudes``."""
        tone_amplitudes = np.atleast_1d(tone_amplitudes).tolist()
        return self.set_parameter(
            'tone_amplitudes', tone_amplitudes, autosync=bool(autosync), mrst=bool(mrst))

    def get_tone_amplitudes(self, refresh_shadow_copy=False):
        """Return per-tone amplitude scale factors.
        ``refresh_shadow_copy=True`` first re-reads the server's RAM copy of the
        LO control registers from the firmware, so words written outside the
        server are kept by later tone writes rather than put back."""
        return np.atleast_1d(self.get_parameter('tone_amplitudes', refresh_shadow_copy=refresh_shadow_copy))

    def set_tone_phases(self, tone_phases, autosync=False, mrst=False):
        """Set the per-tone phase offsets (radians) from ``tone_phases``."""
        tone_phases = np.atleast_1d(tone_phases).tolist()
        return self.set_parameter(
            'tone_phases', tone_phases, autosync=bool(autosync), mrst=bool(mrst))

    def get_tone_phases(self, refresh_shadow_copy=False):
        """Return per-tone phase offsets in radians.
        ``refresh_shadow_copy=True`` first re-reads the server's RAM copy of the
        LO control registers from the firmware, so words written outside the
        server are kept by later tone writes rather than put back."""
        return np.atleast_1d(self.get_parameter('tone_phases', refresh_shadow_copy=refresh_shadow_copy))

    def _warn_zero_phases(self):
        """Check if all tone phases are zero and warn about crest factor.

        When multiple tones all have phase = 0, the first sample of every
        cosine waveform lines up perfectly, giving worst-case crest factor
        and risking DAC saturation / clipping.
        """
        import warnings
        try:
            phases = self.get_tone_phases()
        except Exception:
            return  # can't check — don't block the operation
        if len(phases) > 1 and np.all(phases == 0):
            warnings.warn(
                "\n*** ALL TONE PHASES ARE ZERO ***\n"
                "This produces the worst-case crest factor because every tone's "
                "cosine waveform peaks at the same instant, causing maximum coherent "
                "addition and risking DAC saturation / clipping.\n"
                "Consider calling set_tone_phases() with generate_newman_phases(freqs), "
                "generate_random_phases(freqs) or generate_optimised_phases() before proceeding.",
                stacklevel=3
            )

    @staticmethod
    def _modulation_warning_messages_from_state(state):
        """Return client-side warnings for modulation points past half a bin."""
        if not isinstance(state, dict):
            return []

        existing = state.get('warnings')
        if existing:
            return [str(w) for w in existing]

        half = state.get('tones_beyond_half_bin')
        beyond = state.get('tones_beyond_coverage')

        # Backward-compatible fallback for older servers/mocks: derive the same
        # flags from each tone's occupancy vector.
        if half is None:
            half_set = set()
            beyond_set = set(int(i) for i in (beyond or []))
            tones = state.get('tones', [])
            if isinstance(tones, list):
                for tone in tones:
                    if not isinstance(tone, dict):
                        continue
                    try:
                        idx = int(tone.get('index'))
                    except (TypeError, ValueError):
                        continue
                    occ = set(str(o) for o in tone.get('occupancy', []))
                    if {'second', 'beyond'} & occ:
                        half_set.add(idx)
                    if 'beyond' in occ:
                        beyond_set.add(idx)
            half = sorted(half_set)
            beyond = sorted(beyond_set)

        half = [int(i) for i in (half or [])]
        beyond = [int(i) for i in (beyond or [])]
        if not half:
            return []

        msg = (
            'modulation point(s) for tone(s) '
            f'{half} are more than half an FFT bin from their armed bin; '
            'channel maps remain fixed, so those points ride the overlapping '
            'channel response (occupancy "second").'
        )
        if beyond:
            msg += (
                ' Tone(s) '
                f'{beyond} are more than one FFT bin away and need '
                'recenter_modulation() or smaller offsets; otherwise they '
                'wrap to the other end of the bin.'
            )
        return [msg]

    @classmethod
    def _warn_modulation_state(cls, state, stacklevel=3):
        import warnings
        for message in cls._modulation_warning_messages_from_state(state):
            warnings.warn(message, stacklevel=stacklevel)

    @classmethod
    def _warn_modulation_response(cls, response, stacklevel=3):
        if not isinstance(response, dict):
            return
        messages = response.get('warnings') or []
        if not messages:
            messages = cls._modulation_warning_messages_from_state(
                response.get('result'))
        if not messages:
            return
        import warnings
        for message in messages:
            warnings.warn(str(message), stacklevel=stacklevel)

    # -- Pipeline DSP parameters --

    def set_sync_delay(self, value):
        """Set the sync delay to integer ``value``.

        Deprecated under firmware v7.11: the RX/TX delay moved into the mixer and
        is configured automatically during initialisation, so this is now a no-op
        (the server warns). Kept for backward compatibility.
        """
        return self.set_parameter('sync_delay', int(value))

    def get_sync_delay(self):
        """Get the current sync delay (v7.11: the mixer's live applied RX delay)."""
        return self.get_parameter('sync_delay')

    def set_acc_len(self, value):
        """Set a positive integer accumulation length, rounded up to a multiple
        of four parallel samples and clamped to 4..65532.

        Return the same status/readback/warnings fields as set_sample_rate;
        value and requested_value are accumulation lengths in this response.
        """
        return self.set_parameter('acc_len', value)

    def get_acc_len(self):
        """Get the current accumulation length."""
        return self.get_parameter('acc_len')

    def set_internal_loopback(self, enabled):
        """Enable (``enabled=True``) or disable (``False``) the internal loopback."""
        return self.set_parameter('internal_loopback', bool(enabled))

    def get_internal_loopback(self):
        """Get the internal loopback state."""
        return self.get_parameter('internal_loopback')

    def set_psb_scale(self, value):
        """Set the PSB scale factor to ``value``.

        The scale is a UFix16_8 hardware value: resolution 1/256, maximum
        ~255.996.  An ``int()`` here silently truncated fractional requests
        (e.g. ``4 * 0.99`` -> 3), which turns a 0.09 dB adjustment into 2.5 dB.

        Verified end to end on a v7.11 board (2026-07-29): 3.5, 3.25 and
        2.828125 all round-trip exactly through :py:meth:`get_psb_scale`.
        """
        return self.set_parameter('psb_scale', float(value))

    def get_psb_scale(self):
        """Get the current PSB scale factor."""
        return self.get_parameter('psb_scale')

    def set_psb_fftshift(self, value):
        """Set the PSB FFT shift pattern to integer bitmask ``value``."""
        return self.set_parameter('psb_fftshift', int(value))

    def get_psb_fftshift(self):
        """Get the current PSB FFT shift pattern."""
        return self.get_parameter('psb_fftshift')

    def set_pfb_fftshift(self, value):
        """Set the PFB FFT shift pattern to integer bitmask ``value``."""
        return self.set_parameter('pfb_fftshift', int(value))

    def get_pfb_fftshift(self):
        """Get the current PFB FFT shift pattern."""
        return self.get_parameter('pfb_fftshift')

    @staticmethod
    def _add_power_headroom_controls(message, **headroom):
        """Add margin/step controls to a request message.

        Only keys the caller actually set are sent, so the single copy of each
        default lives in ``firmware_lib`` on the server rather than being
        duplicated in every client signature.
        """
        for key, value in headroom.items():
            if value is not None:
                message[key] = value
        return message

    @staticmethod
    def _add_power_force_controls(
            message, force_tx_amp_bypass=None, force_rx_amp_bypass=None,
            force_tx_attenuation_db=None, force_rx_attenuation_db=None,
            force_adc_dsa_db=None, force_tone_amplitudes=None,
            force_tone_amplitude=None, force_psb_fftshift=None,
            force_psb_shift=None, force_psb_scale=None,
            force_pfb_fftshift=None, force_pfb_shift=None):
        """Add fixed-value power optimisation controls to a request message."""
        if force_tone_amplitudes is not None and force_tone_amplitude is not None:
            raise ValueError(
                'Specify only one of force_tone_amplitudes or force_tone_amplitude')
        if force_psb_fftshift is not None and force_psb_shift is not None:
            raise ValueError(
                'Specify only one of force_psb_fftshift or force_psb_shift')
        if force_pfb_fftshift is not None and force_pfb_shift is not None:
            raise ValueError(
                'Specify only one of force_pfb_fftshift or force_pfb_shift')

        if force_tone_amplitudes is None:
            force_tone_amplitudes = force_tone_amplitude
        if force_psb_fftshift is None:
            force_psb_fftshift = force_psb_shift
        if force_pfb_fftshift is None:
            force_pfb_fftshift = force_pfb_shift

        controls = {
            'force_tx_amp_bypass': force_tx_amp_bypass,
            'force_rx_amp_bypass': force_rx_amp_bypass,
            'force_tx_attenuation_db': force_tx_attenuation_db,
            'force_rx_attenuation_db': force_rx_attenuation_db,
            'force_adc_dsa_db': force_adc_dsa_db,
            'force_tone_amplitudes': force_tone_amplitudes,
            'force_psb_fftshift': force_psb_fftshift,
            'force_psb_scale': force_psb_scale,
            'force_pfb_fftshift': force_pfb_fftshift,
        }
        for key, value in controls.items():
            if value is None:
                continue
            if key in ('force_tx_amp_bypass', 'force_rx_amp_bypass'):
                message[key] = bool(value)
            elif key == 'force_tone_amplitudes':
                message[key] = np.atleast_1d(value).astype(float).tolist()
            elif key in ('force_psb_fftshift', 'force_pfb_fftshift'):
                message[key] = int(value)
            else:
                message[key] = float(value)
        return message

    def set_tone_powers(self, tone_powers_dbm, reference_plane='detector',
                        optimise_dynamic_range=True, rx_policy='protect',
                        headroom_db=None, dac_saturation_threshold=None,
                        filterbank_headroom_db=None,
                        adc_headroom_db=None,
                        verbose=True, autosync=False, mrst=False,
                        optimise_phases=False, *,
                        force_tx_amp_bypass=None,
                        force_rx_amp_bypass=None,
                        force_tx_attenuation_db=None,
                        force_rx_attenuation_db=None,
                        force_adc_dsa_db=None, force_tone_amplitudes=None,
                        force_tone_amplitude=None, force_psb_fftshift=None,
                        force_psb_shift=None, force_psb_scale=None,
                        force_pfb_fftshift=None, force_pfb_shift=None):
        """Set tone powers to specified levels in dBm.

        Parameters
        ----------
        tone_powers_dbm : array-like
            Target power per tone in dBm.
        reference_plane : str
            Where the target power is specified: 'dac', 'rf_output', or
            'detector' (default).
        optimise_dynamic_range : bool
            If True (default), maximise DAC bit utilisation, adjust available
            TX RF controls (programmable attenuator and amp bypass), and
            reduce PSB scale if those controls cannot absorb enough excess
            power.  Set to False to skip optimisation for speed.
        rx_policy : str
            How to manage the RX path when the TX power change risks
            saturating the ADC.  One of:

            - ``'protect'`` (default) — if ADC saturates, increase RX
              attenuation or DSA to clear it and warn.
            - ``'compensate'`` — mirror TX power changes onto the RX
              path to keep round-trip power constant.
            - ``'maximise'`` — run ``maximise_rx_power()`` after the TX
              change to optimise RX attenuation, DSA, RX amp, and PFB
              FFT shift.
            - ``'raise'`` — raise error if ADC saturates.
            - ``'none'`` — don't touch the RX path.
        headroom_db : float or None
            Margin in dB below **true DAC full scale**, used only when
            ``optimise_dynamic_range`` is True.  ``None`` (default) uses the
            server's ``firmware_lib.DEFAULT_DAC_HEADROOM_DB``.  It caps the
            maximum achievable output; a target below that cap satisfies the
            headroom automatically, and one above it is reported rather than
            silently missed.
        dac_saturation_threshold : float or None
            Fraction of DAC full scale the saturation detector trips at.
            ``None`` (default) uses the server's
            ``firmware_lib.SATURATION_THRESHOLD_FRAC`` (0.90), which is itself
            0.92 dB below full scale — so even ``headroom_db=0`` cannot reach
            the last ~1 dB, and a target within that of the DAC calibration
            comes back as "exceeds maximum achievable".  Pass e.g. 0.999 to run
            the DAC up to clipping.
        filterbank_headroom_db : float or None
            Amplitude-word margin in dB for the modulation TX drive restore --
            a separate margin from ``headroom_db``.  See
            :py:meth:`maximise_tx_power`.
        adc_headroom_db : float or None
            Margin passed to the RX path when ``rx_policy='maximise'``.
        verbose : bool
            If False, suppress client-side informational summaries.  Warnings
            and errors are still printed.
        autosync : bool
            If True, trigger a firmware sync (default False now under v7.10) after tone-amplitude writes.
        optimise_phases : bool, optional
            If True, size the drive with Newman phases, then switch to
            optimised phases (:py:meth:`generate_optimised_phases`, ~4 s,
            written with a sync). The gain is margin on the parked comb, not
            more drive: a sweep at this drive still peaks like the Newman
            comb. Default False.
        force_tx_amp_bypass, force_rx_amp_bypass : bool or None, optional
            Pin the TX/RX amplifier bypass state instead of letting the
            optimiser choose it.
        force_tx_attenuation_db, force_rx_attenuation_db : float or None, optional
            Pin the TX/RX programmable-attenuator values (dB).
        force_adc_dsa_db : float or None, optional
            Pin the ADC digital step-attenuator value (dB).
        force_tone_amplitudes : array-like or None, optional
            Pin the per-tone digital amplitudes.
        force_tone_amplitude : float or None, optional
            Pin a single amplitude for all tones (mutually exclusive with
            ``force_tone_amplitudes``).
        force_psb_fftshift : int or None, optional
            Pin the PSB FFT-shift schedule (``force_psb_shift`` is an accepted
            alias).
        force_psb_shift : int or None, optional
            Alias for ``force_psb_fftshift``.
        force_psb_scale : float or None, optional
            Pin the PSB output scale.
        force_pfb_fftshift : int or None, optional
            Pin the PFB FFT-shift schedule (``force_pfb_shift`` is an accepted
            alias).
        force_pfb_shift : int or None, optional
            Alias for ``force_pfb_fftshift``.

        Notes
        -----
        The ``force_*`` overrides pin individual power-chain controls instead
        of letting ``optimise_dynamic_range`` choose them; any left ``None``
        are optimised as usual.  The same set is accepted by
        :py:meth:`maximise_tx_power`, :py:meth:`maximise_rx_power`,
        :py:meth:`optimise_tx_snr`, and :py:meth:`optimise_rx_snr`.
        """
        tone_powers_dbm = np.atleast_1d(tone_powers_dbm).tolist()
        message = {'request': 'set', 'param': 'tone_powers',
                   'value': tone_powers_dbm,
                   'reference_plane': reference_plane,
                   'optimise_dynamic_range': optimise_dynamic_range,
                   'rx_policy': rx_policy,
                   'autosync': bool(autosync),
                   'mrst': bool(mrst)}
        self._add_power_headroom_controls(
            message,
            headroom_db=headroom_db,
            dac_saturation_threshold=dac_saturation_threshold,
            filterbank_headroom_db=filterbank_headroom_db,
            adc_headroom_db=adc_headroom_db)
        self._add_power_force_controls(
            message,
            force_tx_amp_bypass=force_tx_amp_bypass,
            force_rx_amp_bypass=force_rx_amp_bypass,
            force_tx_attenuation_db=force_tx_attenuation_db,
            force_rx_attenuation_db=force_rx_attenuation_db,
            force_adc_dsa_db=force_adc_dsa_db,
            force_tone_amplitudes=force_tone_amplitudes,
            force_tone_amplitude=force_tone_amplitude,
            force_psb_fftshift=force_psb_fftshift,
            force_psb_shift=force_psb_shift,
            force_psb_scale=force_psb_scale,
            force_pfb_fftshift=force_pfb_fftshift,
            force_pfb_shift=force_pfb_shift)
        if optimise_phases:
            self._phases_for_drive_sizing()
        response = self.send_request(message)
        if response.get('status') != 'success':
            print(f"Error setting tone powers: {response.get('message')}")
            return response
        if optimise_phases:
            self._apply_optimised_phases(response)
        if response.get('result'):
            r = response['result']
            for w in r.get('warnings', []):
                print(f'  WARNING: {w}')
            if r.get('effective_bits_per_tone'):
                bits = np.array(r['effective_bits_per_tone'])
                valid = bits[np.isfinite(bits)]
                if len(valid) > 0:
                    if np.max(valid) > 16:
                        print(f'  WARNING: DAC overdriven ({np.max(valid):.1f} effective bits, '
                              f'max is 16)')
                    elif verbose:
                        print(f'  Effective DAC bits per tone: '
                              f'{np.min(valid):.1f} — {np.max(valid):.1f} (of 16)')
        return response

    def get_tone_powers(self,detailed_output=False,reference_plane='detector',
                        refresh_shadow_copy=False):
        """Get current tone powers at the specified reference plane.

        Parameters
        ----------
        detailed_output : bool
            If True, return a dict with power at every stage in the signal
            chain (both TX and RX).
        reference_plane : str
            TX chain (DAC -> detector):
                'dac'              - DAC output (after VOP, before analog frontend)
                'rf_output'        - RF frontend output (after amp, before cryostat)
                'detector'         - cryogenic focal plane (default)
            RX chain, modelled forward from the configured TX endpoint:
                'cryostat_output'  - cryostat output (before RX frontend)
                'adc_input'        - ADC input (after RX frontend)
                'accumulator'      - modelled accumulated IQ magnitude in dB

            RX reference planes are predictions from current TX settings and
            calibration, useful for configured loopback or known-through paths.
            If a detector/resonator is present, include its per-tone S21 in the
            configured model or apply it separately. This method does not
            acquire accumulator samples.
        refresh_shadow_copy : bool
            Re-read the server's RAM copy of the LO control registers from the
            firmware first, so words written outside the server are kept by
            later tone writes rather than put back (default False).

        Returns
        -------
        numpy.ndarray or tuple
            Tone powers in dBm (or dB for 'accumulator'). If detailed_output
            is True, returns (powers, details) where details is a dict of
            per-stage values across the full TX and RX chain.
        """
        if detailed_output:
            return self.get_parameter('tone_powers_detailed', reference_plane=reference_plane,
                                      refresh_shadow_copy=refresh_shadow_copy)
        else:
            return np.atleast_1d(self.get_parameter('tone_powers', reference_plane=reference_plane,
                                                    refresh_shadow_copy=refresh_shadow_copy))

    def check_input_saturation(self,iterations=250):
        """Check whether the ADC/input path is saturating.

        ``iterations`` is the number of samples checked (default 250).
        """
        message = {'request': 'check_input_saturation','iterations':iterations}
        return self.send_request(message)

    def check_output_saturation(self,iterations=250):
        """Check whether the DAC/output path is saturating.

        ``iterations`` is the number of samples checked (default 250).
        """
        message = {'request': 'check_output_saturation','iterations':iterations}
        return self.send_request(message)

    def check_dsp_overflow(self,duration_s=0.2):
        """Check whether DSP overflow flags occur during a short interval.

        ``duration_s`` is how long to watch the overflow flags (seconds).
        """
        message = {'request': 'check_dsp_overflow','duration_s':duration_s}
        return self.send_request(message)
    
    # TODO: Add option to save the resulting parameters to the config file after
    #       maximise/optimise/fix operations (requires save_config, see push_config TODO).
    def maximise_tx_power(self, dac_headroom_db=None, reference_plane='detector',
                          dac_saturation_threshold=None,
                          power_limit_dbm=None, compression_headroom_db=None,
                          filterbank_headroom_db=None, adc_headroom_db=None,
                          atten_step_db=None,
                          rx_policy='protect', digital_only=False, rf_only=False,
                          compression_check=None, optimise_phases=False,
                          *, force_tx_amp_bypass=None,
                          force_rx_amp_bypass=None,
                          force_tx_attenuation_db=None,
                          force_rx_attenuation_db=None,
                          force_adc_dsa_db=None, force_tone_amplitudes=None,
                          force_tone_amplitude=None, force_psb_fftshift=None,
                          force_psb_shift=None, force_psb_scale=None,
                          force_pfb_fftshift=None, force_pfb_shift=None):
        """Maximise TX output power at the chosen reference plane.

        Parameters
        ----------
        dac_headroom_db : float or None
            Margin in dB below **true DAC full scale**.  ``None`` (default)
            uses the server's ``firmware_lib.DEFAULT_DAC_HEADROOM_DB``.

            The psb_scale ramp stops where the saturation detector trips, which
            is already ~0.92 dB below full scale, so only the excess is applied
            on top -- ask for 1 dB and you get 1 dB, not 1.9 dB.  Requests
            inside that ~0.92 dB floor clamp to it.
        dac_saturation_threshold : float or None
            Fraction of DAC full scale the saturation detector trips at.
            ``None`` (default) uses the server's 0.90, which is why
            ``dac_headroom_db=0`` lands ~0.92 dB below full scale rather than at
            it.  Raise towards 1.0 (e.g. 0.999) to drive the DAC to true full
            scale for a maximum-output bench test; this gives up the detector's
            built-in safety margin, so the output can genuinely clip.
        filterbank_headroom_db : float or None
            Amplitude-word margin in dB reserved so the modulation TX drive
            restore has room when a probe moves out towards half a bin
            separation.  A *separate* margin from ``dac_headroom_db``: it caps
            the amplitude words rather than psb_scale.  ``None`` (default) follows
            the filterbank-compensation config; an explicit value applies
            whether or not compensation is enabled.
        adc_headroom_db : float or None
            Margin passed to the RX path when ``rx_policy='maximise'``.
        atten_step_db : float or None
            Attenuator ramp increment in dB.
        reference_plane : str
            'detector' (default), 'rf_output', or 'dac'.  Only 'dac' stops
            at the digital chain; the other two also minimise the TX
            attenuator and enable the TX amplifier, so the default puts
            full available power on the device.  Use `reference_plane='dac'`
            (or `digital_only=True`) to leave the RF frontend untouched.
        power_limit_dbm : float or None
            Maximum allowed tone power in dBm at the reference plane.
        compression_headroom_db : float or None
            Optional margin below the RF frontend TX input 1 dB compression
            point.  For example, pass 10.0 to keep total TX input power
            at least 10 dB below the modelled P1dB.  Disabled by default.
        rx_policy : str
            How to manage the RX path when TX power increases risk
            saturating the ADC.  One of:

            - ``'protect'`` (default) — if ADC saturates, increase RX
              attenuation or DSA to clear it and warn.
            - ``'compensate'`` — mirror TX power changes onto the RX
              path to keep round-trip power constant.
            - ``'maximise'`` — run ``maximise_rx_power()`` once the TX side
              is at its final level, optimising RX attenuation, DSA, RX amp,
              and PFB FFT shift.  Intermediate TX steps only get the cheap
              ``'protect'`` saturation check.
            - ``'raise'`` — raise error if ADC saturates.
            - ``'none'`` — don't touch the RX path.
        digital_only : bool
            If True, only firmware/RFDC parameters are adjusted.
        rf_only : bool
            If True, only RF frontend attenuators and bypass amps are adjusted.
        compression_check : bool or None
            ``None`` (default) uses the server default, which is on: each
            chain's margin to its input 1 dB compression point is reported in
            the server log and returned as ``result['tx_compression']`` /
            ``result['rx_compression']``, and the check is enforced on the RX
            side under ``rx_policy='maximise'``.  It never limits TX power on
            its own -- that is ``compression_headroom_db``.  Set False to
            ignore compression entirely.
        optimise_phases : bool, optional
            If True, size the drive with Newman phases, then switch to
            optimised phases (:py:meth:`generate_optimised_phases`, ~4 s,
            written with a sync). The gain is margin on the parked comb, not
            more drive: a sweep at this drive still peaks like the Newman
            comb. Default False.
        force_tx_amp_bypass, force_rx_amp_bypass, force_tx_attenuation_db, force_rx_attenuation_db, force_adc_dsa_db, force_tone_amplitudes, force_tone_amplitude, force_psb_fftshift, force_psb_shift, force_psb_scale, force_pfb_fftshift, force_pfb_shift : optional
            Pin individual power-chain controls instead of optimising them; see
            :py:meth:`set_tone_powers` for the full description of each.
        """
        msg = {'request': 'maximise_tx_power',
               'reference_plane': reference_plane, 'rx_policy': rx_policy,
               'digital_only': digital_only, 'rf_only': rf_only}
        self._add_power_headroom_controls(
            msg,
            dac_headroom_db=dac_headroom_db,
            dac_saturation_threshold=dac_saturation_threshold,
            filterbank_headroom_db=filterbank_headroom_db,
            adc_headroom_db=adc_headroom_db,
            atten_step_db=atten_step_db,
            compression_check=compression_check)
        self._add_power_force_controls(
            msg,
            force_tx_amp_bypass=force_tx_amp_bypass,
            force_rx_amp_bypass=force_rx_amp_bypass,
            force_tx_attenuation_db=force_tx_attenuation_db,
            force_rx_attenuation_db=force_rx_attenuation_db,
            force_adc_dsa_db=force_adc_dsa_db,
            force_tone_amplitudes=force_tone_amplitudes,
            force_tone_amplitude=force_tone_amplitude,
            force_psb_fftshift=force_psb_fftshift,
            force_psb_shift=force_psb_shift,
            force_psb_scale=force_psb_scale,
            force_pfb_fftshift=force_pfb_fftshift,
            force_pfb_shift=force_pfb_shift)
        if power_limit_dbm is not None:
            msg['power_limit_dbm'] = power_limit_dbm
        if compression_headroom_db is not None:
            msg['compression_headroom_db'] = compression_headroom_db
        if optimise_phases:
            self._phases_for_drive_sizing()
            return self._apply_optimised_phases(self.send_request(msg))
        return self.send_request(msg)

    def maximise_rx_power(self, headroom_db=None, digital_only=False, rf_only=False,
                          atten_step_db=None, rts_as_saturation=None,
                          compression_check=None, compression_headroom_db=None,
                          *, force_tx_amp_bypass=None,
                          force_rx_amp_bypass=None,
                          force_tx_attenuation_db=None,
                          force_rx_attenuation_db=None,
                          force_adc_dsa_db=None, force_tone_amplitudes=None,
                          force_tone_amplitude=None, force_psb_fftshift=None,
                          force_psb_shift=None, force_psb_scale=None,
                          force_pfb_fftshift=None, force_pfb_shift=None):
        """Maximise RX chain power while retaining the requested headroom.

        Parameters
        ----------
        headroom_db : float or None
            Margin in dB below **ADC full scale** to retain.  ``None``
            (default) uses the server's ``firmware_lib.DEFAULT_ADC_HEADROOM_DB``.
            Measured directly from the ADC snapshot, so it is used as-is; the
            saturation detector still floors the achievable margin at ~0.92 dB.
        atten_step_db : float or None
            RX attenuator ramp and step-back increment in dB.
        rts_as_saturation : bool or None
            If True (server default), a latched RFDC RTS over-range flag counts
            as saturation even when the snapshot levels look clean -- RTS
            watches the full band continuously while the snapshot is a short
            capture, so it catches transients the levels never show.  This is
            the usual reason the DSA moves when the ADC looks far from
            clipping; the step logs now name which condition fired.  Set False
            to drive purely off the measured levels.
        digital_only : bool, optional
            If True, only firmware/RFDC parameters are adjusted.
        rf_only : bool, optional
            If True, only RF frontend attenuators and bypass amps are adjusted.
        compression_check : bool or None
            ``None`` (default) uses the server default, which is on: the RX
            chain's margin to its input 1 dB compression point is reported at
            each stage and returned as ``result['rx_compression']``, and
            settings that would run the frontend within
            *compression_headroom_db* of P1dB are refused -- the RX amp stays
            bypassed, or the attenuator stops coming down.  ADC levels cannot
            see this: a compressed amplifier feeding a clean-looking -1 dBFS is
            exactly what it catches.  Set False to optimise purely on ADC
            levels.  Skipped silently when the RF frontend model provides no
            compression point.
        compression_headroom_db : float or None
            Margin in dB to keep below the RX input P1dB.  ``None`` (default)
            uses the server's ``firmware_lib.DEFAULT_COMPRESSION_HEADROOM_DB``.
        force_tx_amp_bypass, force_rx_amp_bypass, force_tx_attenuation_db, force_rx_attenuation_db, force_adc_dsa_db, force_tone_amplitudes, force_tone_amplitude, force_psb_fftshift, force_psb_shift, force_psb_scale, force_pfb_fftshift, force_pfb_shift : optional
            Pin individual power-chain controls instead of optimising them; see
            :py:meth:`set_tone_powers` for the full description of each.
        """
        msg = {'request': 'maximise_rx_power',
               'digital_only': digital_only,
               'rf_only': rf_only}
        self._add_power_headroom_controls(
            msg,
            headroom_db=headroom_db,
            atten_step_db=atten_step_db,
            rts_as_saturation=rts_as_saturation,
            compression_check=compression_check,
            compression_headroom_db=compression_headroom_db)
        self._add_power_force_controls(
            msg,
            force_tx_amp_bypass=force_tx_amp_bypass,
            force_rx_amp_bypass=force_rx_amp_bypass,
            force_tx_attenuation_db=force_tx_attenuation_db,
            force_rx_attenuation_db=force_rx_attenuation_db,
            force_adc_dsa_db=force_adc_dsa_db,
            force_tone_amplitudes=force_tone_amplitudes,
            force_tone_amplitude=force_tone_amplitude,
            force_psb_fftshift=force_psb_fftshift,
            force_psb_shift=force_psb_shift,
            force_psb_scale=force_psb_scale,
            force_pfb_fftshift=force_pfb_fftshift,
            force_pfb_shift=force_pfb_shift)
        return self.send_request(msg)

    def maximise_rx_dsp_gain(self):
        """Maximise post-ADC RX DSP gain without changing RF or RFDC controls.

        Optimises the PFB FFT-shift schedule against the live DSP overflow
        flags. This is suitable for internal loopback, where ADC snapshots and
        ADC-level controls such as DSA do not describe the active data path.
        """
        return self.send_request({'request': 'maximise_rx_dsp_gain'})

    def optimise_tx_snr(self, reference_plane='detector', headroom_db=None,
                        filterbank_headroom_db=None,
                        digital_only=False, rf_only=False, optimise_phases=False, *,
                        force_tx_amp_bypass=None,
                        force_rx_amp_bypass=None,
                        force_tx_attenuation_db=None,
                        force_rx_attenuation_db=None,
                        force_adc_dsa_db=None, force_tone_amplitudes=None,
                        force_tone_amplitude=None, force_psb_fftshift=None,
                        force_psb_shift=None, force_psb_scale=None,
                        force_pfb_fftshift=None, force_pfb_shift=None):
        """Optimise TX settings for SNR at the requested reference plane.

        Parameters
        ----------
        reference_plane : str, optional
            Plane the optimisation targets: 'dac', 'rf_output', or 'detector'
            (default).
        headroom_db : float or None
            Margin in dB below **true DAC full scale** to retain.  ``None``
            (default) uses the server's ``firmware_lib.DEFAULT_DAC_HEADROOM_DB``.
            See :py:meth:`maximise_tx_power` for how it combines with the
            saturation detector's own ~0.92 dB.
        filterbank_headroom_db : float or None
            Amplitude-word margin in dB for the modulation TX drive restore --
            a separate margin from ``headroom_db``.  See
            :py:meth:`maximise_tx_power`.
        digital_only : bool, optional
            If True, only firmware/RFDC parameters are adjusted.
        rf_only : bool, optional
            If True, only RF frontend attenuators and bypass amps are adjusted.
        optimise_phases : bool, optional
            If True, size the drive with Newman phases, then switch to
            optimised phases (:py:meth:`generate_optimised_phases`, ~4 s,
            written with a sync). The gain is margin on the parked comb, not
            more drive: a sweep at this drive still peaks like the Newman
            comb. Default False.
        force_tx_amp_bypass, force_rx_amp_bypass, force_tx_attenuation_db, force_rx_attenuation_db, force_adc_dsa_db, force_tone_amplitudes, force_tone_amplitude, force_psb_fftshift, force_psb_shift, force_psb_scale, force_pfb_fftshift, force_pfb_shift : optional
            Pin individual power-chain controls instead of optimising them; see
            :py:meth:`set_tone_powers` for the full description of each.
        """
        msg = {'request': 'optimise_tx_snr',
               'reference_plane': reference_plane,
               'digital_only': digital_only,
               'rf_only': rf_only}
        self._add_power_headroom_controls(
            msg,
            headroom_db=headroom_db,
            filterbank_headroom_db=filterbank_headroom_db)
        self._add_power_force_controls(
            msg,
            force_tx_amp_bypass=force_tx_amp_bypass,
            force_rx_amp_bypass=force_rx_amp_bypass,
            force_tx_attenuation_db=force_tx_attenuation_db,
            force_rx_attenuation_db=force_rx_attenuation_db,
            force_adc_dsa_db=force_adc_dsa_db,
            force_tone_amplitudes=force_tone_amplitudes,
            force_tone_amplitude=force_tone_amplitude,
            force_psb_fftshift=force_psb_fftshift,
            force_psb_shift=force_psb_shift,
            force_psb_scale=force_psb_scale,
            force_pfb_fftshift=force_pfb_fftshift,
            force_pfb_shift=force_pfb_shift)
        if optimise_phases:
            self._phases_for_drive_sizing()
            return self._apply_optimised_phases(self.send_request(msg))
        return self.send_request(msg)

    def optimise_rx_snr(self, headroom_db=None, digital_only=False, rf_only=False,
                        atten_step_db=None, dsa_step_db=None,
                        rts_as_saturation=None, *,
                        force_tx_amp_bypass=None,
                        force_rx_amp_bypass=None,
                        force_tx_attenuation_db=None,
                        force_rx_attenuation_db=None,
                        force_adc_dsa_db=None, force_tone_amplitudes=None,
                        force_tone_amplitude=None, force_psb_fftshift=None,
                        force_psb_shift=None, force_psb_scale=None,
                        force_pfb_fftshift=None, force_pfb_shift=None):
        """Optimise RX settings for SNR.

        Parameters
        ----------
        headroom_db : float or None
            Attenuation in dB added back once the saturation point is found.
            ``None`` (default) uses the server's
            ``firmware_lib.DEFAULT_ADC_HEADROOM_DB``.
        atten_step_db, dsa_step_db : float or None
            RX attenuator / ADC DSA increments in dB for the saturation loops.
        rts_as_saturation : bool or None
            Whether a latched RFDC RTS flag counts as saturation; see
            :py:meth:`maximise_rx_power`.
        digital_only : bool, optional
            If True, only firmware/RFDC parameters are adjusted.
        rf_only : bool, optional
            If True, only RF frontend attenuators and bypass amps are adjusted.
        force_tx_amp_bypass, force_rx_amp_bypass, force_tx_attenuation_db, force_rx_attenuation_db, force_adc_dsa_db, force_tone_amplitudes, force_tone_amplitude, force_psb_fftshift, force_psb_shift, force_psb_scale, force_pfb_fftshift, force_pfb_shift : optional
            Pin individual power-chain controls instead of optimising them; see
            :py:meth:`set_tone_powers` for the full description of each.
        """
        msg = {'request': 'optimise_rx_snr',
               'digital_only': digital_only,
               'rf_only': rf_only}
        self._add_power_headroom_controls(
            msg,
            headroom_db=headroom_db,
            atten_step_db=atten_step_db,
            dsa_step_db=dsa_step_db,
            rts_as_saturation=rts_as_saturation)
        self._add_power_force_controls(
            msg,
            force_tx_amp_bypass=force_tx_amp_bypass,
            force_rx_amp_bypass=force_rx_amp_bypass,
            force_tx_attenuation_db=force_tx_attenuation_db,
            force_rx_attenuation_db=force_rx_attenuation_db,
            force_adc_dsa_db=force_adc_dsa_db,
            force_tone_amplitudes=force_tone_amplitudes,
            force_tone_amplitude=force_tone_amplitude,
            force_psb_fftshift=force_psb_fftshift,
            force_psb_shift=force_psb_shift,
            force_psb_scale=force_psb_scale,
            force_pfb_fftshift=force_pfb_fftshift,
            force_pfb_shift=force_pfb_shift)
        return self.send_request(msg)

    def fix_dac_saturation(self, headroom_db=None, intermittent_backoff_db=None,
                           backoff_step_db=None):
        """Ask the server to reduce output drive until DAC saturation clears.

        Parameters
        ----------
        headroom_db : float or None
            Margin in dB below true DAC full scale to back off to once the
            saturation clears.  ``None`` (default) uses the server's
            ``firmware_lib.DEFAULT_DAC_HEADROOM_DB``.
        intermittent_backoff_db : float or None
            Ceiling on the total reduction applied when saturation was reported
            but the standard capture comes back clean (server default 3.0 dB).
            The server re-checks over twice the span and steps down only until
            that comes back clean, so a DAC well below full scale is left
            alone.
        backoff_step_db : float or None
            Increment those steps are taken in.  ``None`` (default) uses the
            server's ``firmware_lib.DEFAULT_BACKOFF_STEP_DB``.
        """
        msg = {'request': 'fix_dac_saturation'}
        self._add_power_headroom_controls(
            msg,
            headroom_db=headroom_db,
            intermittent_backoff_db=intermittent_backoff_db,
            backoff_step_db=backoff_step_db)
        return self.send_request(msg)

    def fix_adc_saturation(self, atten_step_db=None, dsa_step_db=None,
                           rts_as_saturation=None):
        """Ask the server to reduce input gain until ADC saturation clears.

        Parameters
        ----------
        atten_step_db, dsa_step_db : float or None
            RX attenuator / ADC DSA increments in dB (server defaults 3.0 and
            2.0).
        rts_as_saturation : bool or None
            Whether a latched RFDC RTS flag counts as saturation; see
            :py:meth:`maximise_rx_power`.
        """
        msg = {'request': 'fix_adc_saturation'}
        self._add_power_headroom_controls(
            msg,
            atten_step_db=atten_step_db,
            dsa_step_db=dsa_step_db,
            rts_as_saturation=rts_as_saturation)
        return self.send_request(msg)

    def fix_dsp_overflow(self, duration_s=0.5, max_iterations=10):
        """Ask the server to adjust DSP settings until overflow clears.

        ``duration_s`` is the overflow-watch interval per attempt (seconds);
        ``max_iterations`` caps the number of adjustment attempts.
        """
        return self.send_request({'request': 'fix_dsp_overflow',
                                  'duration_s': duration_s,
                                  'max_iterations': max_iterations})

    # -- RF peripheral (attenuator / amp bypass) control --

    def get_rf_peripheral_status(self):
        """Return status for configured RF attenuator and amplifier-bypass hardware."""
        return self.send_request({'request': 'get_rf_peripheral_status'})

    def set_tx_attenuation(self, value_db):
        """Set the TX programmable attenuation to ``value_db`` (dB)."""
        return self.send_request({'request': 'set_tx_attenuation', 'value': float(value_db)})

    def get_tx_attenuation(self):
        """Return current TX attenuation in dB."""
        return self.send_request({'request': 'get_tx_attenuation'})

    def set_rx_attenuation(self, value_db):
        """Set the RX programmable attenuation to ``value_db`` (dB)."""
        return self.send_request({'request': 'set_rx_attenuation', 'value': float(value_db)})

    def get_rx_attenuation(self):
        """Return current RX attenuation in dB."""
        return self.send_request({'request': 'get_rx_attenuation'})

    def set_adc_dsa(self, value_db):
        """Set the ADC digital step attenuator to ``value_db`` dB.

        0-27 dB in 1 dB steps, applied at the ADC input.  It sits downstream of
        the RF frontend attenuator (:py:meth:`set_rx_attenuation`), so stepping
        one and then the other brackets the RF gain stages and separates noise
        entering before the frontend from noise entering at the converter.

        Note the power optimisers treat the DSA as part of the digital chain, so
        ``maximise_rx_power(digital_only=True)`` may move it; pin it with
        ``force_adc_dsa_db`` if you need it held.
        """
        return self.send_request({'request': 'set_adc_dsa', 'value': float(value_db)})

    def get_adc_dsa(self):
        """Return the ADC DSA: programmed and effective (dB), and whether an
        over-voltage trip is latched -- a trip holds the DSA at 15 dB, which the
        programmed value does not show."""
        return self.send_request({'request': 'get_adc_dsa'})

    def release_adc_overvoltage(self):
        """Release a latched ADC over-voltage trip, and say whether it recurs.

        A trip holds the ADC DSA at 15 dB until released; ``health_check()``
        and ``get_info('rfdc')`` report it (``adc_overvoltage``) but leave it
        latched. The response has ``released`` and, if there was a trip, the
        logged event (``adc_overvoltage``, with ``still_over_voltage`` when the
        input is still too hot and the hardware protection is back on).
        """
        return self.send_request({'request': 'release_adc_overvoltage'})

    def set_tx_amp_bypass(self, bypass=True):
        """Enable or disable the TX amplifier bypass path."""
        return self.send_request({'request': 'set_tx_amp_bypass', 'bypass': bool(bypass)})

    def get_tx_amp_bypass(self):
        """Return whether the TX amplifier bypass path is enabled."""
        return self.send_request({'request': 'get_tx_amp_bypass'})

    def set_rx_amp_bypass(self, bypass=True):
        """Enable or disable the RX amplifier bypass path."""
        return self.send_request({'request': 'set_rx_amp_bypass', 'bypass': bool(bypass)})

    def get_rx_amp_bypass(self):
        """Return whether the RX amplifier bypass path is enabled."""
        return self.send_request({'request': 'get_rx_amp_bypass'})

    # --- LNA bias control ---

    def get_lna_controller_status(self):
        """Get LNA bias controller status and configured soft-off state."""
        return self.send_request({'request': 'get_lna_controller_status'})

    def get_lna_bias_status(self, channel=None):
        """Read LNA bias voltage and current for a single channel.

        Args:
            channel: LNA channel index (1-14). Defaults to this pipeline's configured channel.

        Returns:
            dict with remote_voltage_v, local_voltage_v, bias_current_a.
        """
        msg = {'request': 'get_lna_bias_status'}
        if channel is not None:
            msg['channel'] = int(channel)
        return self.send_request(msg)

    def get_lna_bias_status_all(self):
        """Read LNA bias voltage and current for all 14 channels."""
        return self.send_request({'request': 'get_lna_bias_status_all'})

    def set_lna_bias_voltage(self, voltage_v, channel=None,
                             method='remote', blind=False):
        """Set LNA bias voltage.

        Args:
            voltage_v: Target voltage in volts.
            channel: LNA channel index (1-14). Defaults to this pipeline's configured channel.
            method: 'remote' (iterative feedback, default) or 'local' (direct DAC).
            blind: If True and method='remote', skip the LNA voltage sanity
                check (``v_remote > v_lna > 0``).  Use this if the iterative
                feedback algorithm rejects valid setpoints because the
                downstream LNA is not yet powered or drawing current.

        Returns:
            On success: ``{'status': 'success', 'result': {...}}`` where
            ``result`` includes ``channel``, ``voltage_v`` (achieved), ``method``,
            ``message``, and ``success: True``.

            On failure (remote-feedback rejection): ``{'status': 'error',
            'message': ..., 'result': {..., 'success': False}}``.
        """
        msg = {
            'request': 'set_lna_bias_voltage',
            'voltage_v': float(voltage_v),
            'method': method,
            'blind': blind,
        }
        if channel is not None:
            msg['channel'] = int(channel)
        return self.send_request(msg)

    def soft_off_lna_bias(self, channel=None):
        """Drive one LNA bias channel to its minimum local voltage.

        This is a soft off only: the LNA rail is not fully disabled because
        the bias board does not expose a software shutdown pin.

        Args:
            channel: LNA channel index (1-14). Defaults to this pipeline's
                configured channel.

        Returns:
            ``{'status': 'success', 'result': {...}}`` on success. The result
            includes ``soft_off: True`` and a message noting that this is not a
            hard power cut.
        """
        msg = {'request': 'soft_off_lna_bias'}
        if channel is not None:
            msg['channel'] = int(channel)
        return self.send_request(msg)

    def set_lna_bias_voltage_all(self, voltage_v, method='remote', blind=False):
        """Set LNA bias voltage for all 14 channels.

        Args:
            voltage_v: Target voltage in volts.
            method: 'remote' (default) or 'local'.
            blind: If True and method='remote', skip the LNA voltage sanity
                check (``v_remote > v_lna > 0``).

        Returns:
            On full success: ``{'status': 'success', 'result': {chn: {...}, ...}}``.

            If any channel fails: ``{'status': 'error', 'message': ...,
            'result': {chn: {..., 'success': bool}, ...}}``.  Channels that
            did succeed still have their per-channel results populated.
        """
        return self.send_request({
            'request': 'set_lna_bias_voltage_all',
            'voltage_v': float(voltage_v),
            'method': method,
            'blind': blind,
        })

    def soft_off_lna_bias_all(self):
        """Drive all LNA bias channels to their minimum local voltage.

        Returns:
            ``{'status': 'success', 'result': {chn: {...}, ...}}`` if every
            channel succeeds. If unconfigured channels are present the response
            is ``status: error`` with per-channel results.
        """
        return self.send_request({'request': 'soft_off_lna_bias_all'})

    def set_lna_output_enabled(self, enabled, channel=None):
        """Hard-enable or disable the bias output for one LNA channel.

        v2 bias boards have a per-channel output switch, so this genuinely
        removes power from the LNA rather than driving it to its minimum
        voltage. v1 boards have no such switch and return ``status: error``
        pointing at :meth:`soft_off_lna_bias` instead.

        Args:
            enabled: True to power the channel, False to cut it.
            channel: LNA channel index (1-14). Defaults to this pipeline's
                configured channel.

        Returns:
            ``{'status': 'success', 'result': {..., 'output_enabled': bool}}``.
        """
        msg = {'request': 'set_lna_output_enabled', 'enabled': bool(enabled)}
        if channel is not None:
            msg['channel'] = int(channel)
        return self.send_request(msg)

    def set_lna_output_enabled_all(self, enabled):
        """Hard-enable or disable the bias output for all 14 LNA channels.

        Channels are switched together, so the rail settling delay is paid
        once rather than once per channel. v2 bias boards only.

        Args:
            enabled: True to power every channel, False to cut them.

        Returns:
            ``{'status': 'success', 'result': {chn: {...}, ...}}``.
        """
        return self.send_request({
            'request': 'set_lna_output_enabled_all',
            'enabled': bool(enabled),
        })

    def enable_stream(self, sparse_read=None):
        """Enable continuous sample streaming on the server."""
        self._warn_zero_phases()
        message = {'request': 'enable_stream', 'sparse_read': sparse_read}
        return self.send_request(message)

    def disable_stream(self):
        """Disable continuous sample streaming on the server."""
        message = {'request': 'disable_stream'}
        return self.send_request(message)

    def enable_modulation(self, center=None, offsets=None, mod_indices=None,
                          samples_per_point=None, n_settle=None, engine='fw',
                          mode='auto', compensate_rx_ticks=0, force=False,
                          autosync=False, setup_sync=True, mrst=False, setup_mrst=False,
                          buffer_reuse_delay_accs=3, compensate_filterbank=None,
                          linewidth_hz=None):
        """
        Enable frequency modulation. ``engine`` selects the modulation engine and
        **defaults to** ``'fw'`` (firmware-slot: the mixer switches between LO
        slots in hardware); pass ``engine='sw'`` for the software engine (the two
        ping-pong control buffers stepped from software). The two are mutually
        exclusive.

        Common parameters (both engines): ``center`` (per-tone centre RF freqs
        Hz; ``None`` = current comb), ``offsets`` (probe offsets Hz -- per LO slot
        for fw, per point for sw), ``mod_indices``, ``samples_per_point``
        (accumulations per slot/point; the fw ``n_dwell``; defaults 4),
        ``n_settle`` (leading settling accumulations per slot/point; defaults 0 for
        fw, 1 for sw), ``compensate_rx_ticks``, ``force``.

        ``engine='fw'`` also: ``mode`` (``'auto'`` round-robin | ``'manual'``).
        ``engine='sw'`` also: ``autosync``, ``setup_sync``, ``mrst``, ``setup_mrst``,
        ``buffer_reuse_delay_accs``.

        ``compensate_filterbank`` (both engines): per-request override of the
        filterbank rolloff compensation. ``None`` (default) follows the server
        config (``filterbank_compensation``, default on); ``False`` disables it
        for this modulation run (e.g. to measure the raw channel response in
        loopback); ``True`` forces it on. The choice sticks for subsequent
        update/recenter calls until the next enable.

        ``linewidth_hz`` (both engines): optional per-tone resonator
        linewidths in Hz — one entry per modulated tone (as produced by
        :func:`souk_readout_tools.modulation.params_from_sweep`, key
        ``'linewidth_hz'``) or per active tone. Pure metadata carried in the
        armed config, used by demodulation consumers and required by the
        server-side tone-tracking loop (:meth:`enable_tracking`) unless
        supplied there instead (note the tracking loop itself currently
        runs on ``engine='sw'``).

        Returns the server ack. Poll :meth:`get_modulation_state` for the unified
        state (it carries an ``engine`` field). See :meth:`_enable_sw_modulation`
        for the full software-mode detail.
        """
        if engine == 'fw':
            return self._enable_fw_modulation(
                center=center, offsets=offsets, mod_indices=mod_indices,
                n_dwell=(4 if samples_per_point is None else samples_per_point),
                n_settle=(0 if n_settle is None else n_settle),
                mode=mode, compensate_rx_ticks=compensate_rx_ticks, force=force,
                compensate_filterbank=compensate_filterbank,
                linewidth_hz=linewidth_hz)
        if engine == 'sw':
            return self._enable_sw_modulation(
                center=center, offsets=offsets, mod_indices=mod_indices,
                samples_per_point=(4 if samples_per_point is None else samples_per_point),
                n_settle=(1 if n_settle is None else n_settle),
                autosync=autosync, setup_sync=setup_sync, mrst=mrst, setup_mrst=setup_mrst,
                compensate_rx_ticks=compensate_rx_ticks,
                buffer_reuse_delay_accs=buffer_reuse_delay_accs, force=force,
                compensate_filterbank=compensate_filterbank,
                linewidth_hz=linewidth_hz)
        raise ValueError(f"engine must be 'fw' or 'sw', not {engine!r}")

    def _enable_sw_modulation(self, center=None, offsets=None, mod_indices=None,
                              samples_per_point=4, n_settle=1, autosync=False,
                              setup_sync=True, mrst=False, setup_mrst=False,
                              compensate_rx_ticks=0, buffer_reuse_delay_accs=3,
                              force=False, compensate_filterbank=None,
                              linewidth_hz=None):
        """
        Arm software (ping-pong) tone-frequency modulation. This only **arms**
        (loads the config on the server); it does not start output. Call
        :meth:`enable_stream` for continuous modulated streaming, or
        :meth:`get_samples` for a finite modulated capture — both return frames
        tagged with the active point.

        Parameters
        ----------
        center : array-like or None
            Per-tone centre RF frequencies in Hz (user-facing tone order).
            ``None`` uses the current live comb. With no args at all (and a
            previously-armed config) this re-arms that config.
        offsets : array-like or None
            Probe offsets in Hz: shape ``(n_points,)`` (broadcast across the
            modulated tones) or ``(n_points, len(mod_indices))`` (per tone).
        mod_indices : array-like or None
            User-facing indices of tones to modulate. ``None`` = all regular
            (resonator) tones. Blind tones are rejected by the server.
        samples_per_point : int, optional
            Dwell: accumulations per point per cycle (default 4).
        n_settle : int, optional
            Leading samples per point flagged as settling (default 1).
        autosync : bool, optional
            Whether each modulation buffer flip should pulse firmware sync
            (default ``False`` under v7.10). Set ``True`` to force a per-step sync.
        setup_sync : bool, optional
            Whether to pulse one firmware sync at arm time to establish the
            TX/RX phase reference before any buffer flips (default ``True``).
            Independent of ``autosync``: with ``setup_sync=True, autosync=False``
            the LO is aligned once and then rides continuous accumulation across
            buffer flips with no per-step sync.
        mrst : bool, optional
            Whether the per-step (``autosync``) sync also pulses master-reset
            (v7.10). Default ``False`` (light re-reference). ``setup_mrst``
            (default ``False``) is the same knob for the arm-time ``setup_sync``.
        compensate_rx_ticks : int, optional
            If non-zero, add a per-tone, per-point RX phase offset to cancel the
            RX-vs-TX path delay (in 307.2 MHz clock ticks) seen when modulating
            without a per-step sync (``autosync=False``). Pass 14336 (the
            measured ~46.67 us delay) to enable. Default 0 (off).
        buffer_reuse_delay_accs : int, optional
            For N>2 modulation, wait this many emitted/read accumulations after
            a buffer flip before rewriting the just-vacated control buffer with
            the following point (a firmware double-buffer rewrite-timing
            workaround). Default 3; must stay below ``samples_per_point`` for N>2.
            Set 0 for the original immediate-preload behaviour.
        force : bool, optional
            By default arming is rejected if the offsets push any tone more than
            one filterbank channel from its armed bin (``needs_recenter`` — the
            tone is no longer covered and would wrap to the other end of the
            bin).
            Set ``True`` to arm anyway; the response still reports
            ``result.tones_beyond_coverage`` and a warning. Default ``False``.

        Returns
        -------
        dict
            Server ack, including ``result.revision`` and
            ``result.needs_recenter``.
        """
        self._warn_zero_phases()
        message = {'request': 'enable_modulation',
                   'samples_per_point': int(samples_per_point),
                   'n_settle': int(n_settle),
                   'autosync': bool(autosync),
                   'setup_sync': bool(setup_sync),
                   'mrst': bool(mrst),
                   'setup_mrst': bool(setup_mrst),
                   'compensate_rx_ticks': int(compensate_rx_ticks),
                   'buffer_reuse_delay_accs': int(buffer_reuse_delay_accs),
                   'force': bool(force)}
        if compensate_filterbank is not None:
            message['compensate_filterbank'] = bool(compensate_filterbank)
        if center is not None:
            message['center'] = np.asarray(center, dtype=float).tolist()
        if offsets is not None:
            message['offsets'] = np.asarray(offsets, dtype=float).tolist()
        if mod_indices is not None:
            message['mod_indices'] = [int(i) for i in np.atleast_1d(mod_indices)]
        if linewidth_hz is not None:
            message['linewidth_hz'] = np.atleast_1d(
                np.asarray(linewidth_hz, dtype=float)).tolist()
        response = self.send_request(message)
        self._warn_modulation_response(response)
        return response

    def update_modulation(self, center=None, offsets=None, samples_per_point=None,
                          n_settle=None, engine=None, mode=None, force=False,
                          compensate_rx_ticks=None, on_map_change='continue',
                          autosync=None, mrst=None, buffer_reuse_delay_accs=None):
        """
        Seamlessly update the modulation centre and/or offsets while armed, with no
        dropped frames — riding the existing armed channel maps. ``engine=None``
        (default) updates whichever engine is active.

        With no requested settings change, ask the RFSoC server to take one
        bounded step toward zero calibrated phase curvature from its live I/Q
        window, centred with the calibration pushed by
        :meth:`set_resonator_calibrations` (the server does no fitting).

        Firmware-slot (``engine='fw'``): loads the new slot combs into the inactive
        ping-pong buffer and flips to them in one step (glitch-free). Software
        (``engine='sw'``): swaps the new per-point words in place.

        Common: ``center`` / ``offsets`` (``None`` keeps current), ``force`` (arm
        even if a tone leaves fixed-bin coverage). fw also: ``samples_per_point``
        (n_dwell), ``n_settle``, ``mode``. sw also: ``on_map_change``, ``autosync``,
        ``mrst``, ``buffer_reuse_delay_accs``. An update that would push a tone
        beyond bin coverage is rejected (use ``force``/``on_map_change='recenter'``
        or disable+enable).
        """
        auto_inflection = (center is None and offsets is None
                           and samples_per_point is None and n_settle is None
                           and mode is None and not force
                           and compensate_rx_ticks is None
                           and on_map_change == 'continue' and autosync is None
                           and mrst is None and buffer_reuse_delay_accs is None)
        if auto_inflection:
            message = {'request': 'update_modulation_to_inflection'}
            if engine is not None:
                message['engine'] = engine
            response = self.send_request(message)
            self._warn_modulation_response(response)
            return response
        if engine is None:
            state = self.get_modulation_state()
            engine = state.get('engine') if isinstance(state, dict) else None
        if engine == 'fw':
            message = {'request': 'update_fw_modulation', 'force': bool(force)}
            if center is not None:
                message['center'] = np.asarray(center, dtype=float).tolist()
            if offsets is not None:
                message['offsets'] = np.asarray(offsets, dtype=float).tolist()
            if samples_per_point is not None:
                message['n_dwell'] = int(samples_per_point)
            if n_settle is not None:
                message['n_settle'] = int(n_settle)
            if mode is not None:
                message['mode'] = str(mode)
            if compensate_rx_ticks is not None:
                message['compensate_rx_ticks'] = int(compensate_rx_ticks)
            response = self.send_request(message)
            self._warn_modulation_response(response)
            return response
        message = {'request': 'update_modulation', 'on_map_change': on_map_change}
        if center is not None:
            message['center'] = np.asarray(center, dtype=float).tolist()
        if offsets is not None:
            message['offsets'] = np.asarray(offsets, dtype=float).tolist()
        if autosync is not None:
            message['autosync'] = bool(autosync)
        if mrst is not None:
            message['mrst'] = bool(mrst)
        if compensate_rx_ticks is not None:
            message['compensate_rx_ticks'] = int(compensate_rx_ticks)
        if buffer_reuse_delay_accs is not None:
            message['buffer_reuse_delay_accs'] = int(buffer_reuse_delay_accs)
        response = self.send_request(message)
        self._warn_modulation_response(response)
        return response

    def recenter_modulation(self, center=None, offsets=None, engine=None,
                            samples_per_point=None, n_settle=None, mode=None,
                            autosync=None, mrst=None,
                            compensate_rx_ticks=None,
                            buffer_reuse_delay_accs=None):
        """
        Recenter modulation: reload the channel maps with **fresh** armed bins for
        the centre and re-apply (a deliberate brief break). Use when
        :meth:`update_modulation` reports tones beyond bin coverage — the one case
        the seamless in-bin update cannot cover, on either engine. ``engine=None``
        (default) recenters whichever engine is active.

        **Firmware-slot** (``engine='fw'``): reloads all four slot combs against
        fresh bins and restarts switching. Optional ``center`` / ``offsets`` /
        ``samples_per_point`` / ``n_settle`` / ``mode`` override the resident config
        (so you can recenter straight onto the new offsets that an update rejected);
        omitted keeps the current value.

        **Software** (``engine='sw'``): recenters the current config;
        ``autosync`` / ``mrst`` / ``compensate_rx_ticks`` /
        ``buffer_reuse_delay_accs`` override the armed values (``None`` preserves).
        """
        if engine is None:
            st = self.get_modulation_state()
            engine = st.get('engine') if isinstance(st, dict) else None
        if engine == 'fw':
            message = {'request': 'recenter_fw_modulation'}
            if center is not None:
                message['center'] = np.asarray(center, dtype=float).tolist()
            if offsets is not None:
                message['offsets'] = np.asarray(offsets, dtype=float).tolist()
            if samples_per_point is not None:
                message['n_dwell'] = int(samples_per_point)
            if n_settle is not None:
                message['n_settle'] = int(n_settle)
            if mode is not None:
                message['mode'] = str(mode)
            if compensate_rx_ticks is not None:
                message['compensate_rx_ticks'] = int(compensate_rx_ticks)
            response = self.send_request(message)
            self._warn_modulation_response(response)
            return response
        message = {'request': 'recenter_modulation'}
        if autosync is not None:
            message['autosync'] = bool(autosync)
        if mrst is not None:
            message['mrst'] = bool(mrst)
        if compensate_rx_ticks is not None:
            message['compensate_rx_ticks'] = int(compensate_rx_ticks)
        if buffer_reuse_delay_accs is not None:
            message['buffer_reuse_delay_accs'] = int(buffer_reuse_delay_accs)
        response = self.send_request(message)
        self._warn_modulation_response(response)
        return response

    def disable_modulation(self, engine=None):
        """
        Disable modulation. ``engine=None`` (default) disables whichever engine is
        active (queried from the unified state); pass ``'fw'`` or ``'sw'`` to force
        one. Tones rest at their centre comb; the armed config stays resident so
        :meth:`enable_modulation` re-arms it quickly. Use :meth:`disable_stream`
        to stop output entirely.
        """
        if engine is None:
            state = self.get_modulation_state()
            engine = state.get('engine') if isinstance(state, dict) else None
        if engine == 'fw':
            return self._disable_fw_modulation()
        return self._disable_sw_modulation()

    def _disable_sw_modulation(self):
        """Disable software modulation; tones rest at their centres."""
        return self.send_request({'request': 'disable_modulation'})

    def set_modulation_slot(self, slot):
        """
        Firmware-slot modulation, manual mode: select the live LO slot (active
        after the next accumulation). Requires
        ``enable_modulation(engine='fw', mode='manual')``.

        :param slot: LO slot to make live (0..n_slots-1).
        """
        return self._set_fw_modulation_slot(slot)

    def get_modulation_slot(self):
        """
        Firmware-slot modulation, manual mode: return the live LO slot.

        The full server ack; ``result.slot`` is the selected slot (``None`` in
        ``'auto'`` mode, where the firmware round-robins the slots and the live
        slot rides in each frame's ``modulation_point`` tag instead) and
        ``result.mode`` is the switching mode. Requires firmware-slot modulation
        enabled (see :meth:`enable_modulation` with ``engine='fw'``).
        """
        return self.send_request({'request': 'get_fw_modulation_slot'})

    def purge_modulation_revisions(self):
        """
        Clear the accumulated revision history and reset the revision counter to
        0 for a clean slate between experiments.

        Each ``enable_modulation`` / :meth:`update_modulation` /
        :meth:`recenter_modulation` bumps the config revision and records the
        centre/offsets under it (so captured frames can be decoded offline). That
        map only ever grows and is shipped in every :meth:`get_modulation_state`.
        Purge it once you have finished decoding the captured frames.

        The server **refuses** this while modulation is enabled: an armed config
        may still be pending (un-applied) and carries its own frozen copy of the
        revision history, which the next capture/stream would re-apply, silently
        resurrecting the purged entries. Call :meth:`disable_modulation` first,
        then purge.

        Returns
        -------
        dict
            Server ack with ``result.purged`` (entries removed) and
            ``result.revision`` (0). Returns an ``error`` status if modulation is
            still enabled.
        """
        return self.send_request({'request': 'purge_modulation_revisions'})

    def get_modulation_state(self):
        """
        Return the unified modulation state (the ``get_info('modulation')``
        section) for whichever engine is active: an ``engine`` field
        (``'fw'``/``'sw'``/``None``), the armed flag, per-tone centres + offsets,
        ``num_points`` / ``samples_per_point`` / ``n_settle``, bin occupancy and
        warnings. A pure server-side read (no hardware access), safe to poll while
        streaming. Drop-in as the ``tone_modulation_state`` argument of
        :func:`souk_readout_tools.modulation.group_cycles` for **either** engine.
        """
        return self.get_info('modulation')

    # ----- Resonator calibrations on the server --------------------------------

    def set_resonator_calibrations(self, calibrations, sweep_data=None, **provenance):
        """
        Give the server the resonator calibrations to work with and record.

        The record (``resonator.calibration_record``) goes into
        ``get_info('resonators')``, so every stream recorded from now on
        carries the calibration its analysis needs, and tracking centres its
        I/Q with the same calibration as the analysis (instead of fitting the
        server's sweep again on the ARM). The server reports it invalid, and
        tracking stops using it, once a calibrated tone is gone or over five
        linewidths from its resonance. ``calibrations=None`` clears it.

        Parameters
        ----------
        calibrations : mapping, sequence, record or None
            Fit results (``fitting.batch_fit``), ``ResonatorCalibration``
            objects (e.g. ``params_from_sweep(...)['calibration']``) or a
            record.
        sweep_data : dict or None, optional
            The sweep they were fitted to. Pass it: its traces give each tone
            a sweep table (``resonator.sweep_frequency_correction``), so
            tracking and the analysis read frequencies off the sweep itself
            rather than the fitted shape (which is ~2% out near the operating
            point and stepped the tracked resonance at every commit), and its
            RX chain state lets them correct a later RX gain change.
        **provenance
            Anything else to keep with the record.

        Returns
        -------
        dict
            Server ack; ``result`` is the new ``get_info('resonators')``.
        """
        record = None
        if calibrations is not None:
            from souk_readout_tools.resonator import calibration_record
            record = calibration_record(calibrations, sweep_data=sweep_data, **provenance)
        return self.send_request({'request': 'set_resonator_calibrations',
                                  'record': record})

    def get_resonator_calibrations(self):
        """The server's ``get_info('resonators')``: the pushed record and its validity."""
        return self.get_info('resonators')

    # ----- FFM tone tracking (server-side auto-recentering) -----------------

    def enable_tracking(self, linewidth_hz=None, dry_run=True,
                        threshold_linewidths=None, confirm_windows=None,
                        gain=None, max_step_linewidths=None, enable_mask=None,
                        filter=None, filter_window=None, filter_tau_s=None,
                        poll_interval_s=None, ring_depth=None,
                        lo_auto_commit=None, lo_min_commit_interval_s=None,
                        bin_auto_commit=None, bin_min_commit_interval_s=None,
                        commit_threshold_count=None, commit_interval_s=None,
                        detuning_estimator=None, **options):
        """
        Start the server-side FFM tone-tracking loop (see doc/tone_tracking.md).

        With modulation armed (fw or sw), the server circle-centres the
        streamed cycles with the calibrations pushed by
        :meth:`set_resonator_calibrations` -- required: the server does no
        fitting, and tones they do not cover are left alone -- filters the
        per-tone centre detuning -- resonance minus centre -- and stages small
        centre corrections. Seamless LO-word updates (``'lo'`` class) and
        FFT-bin/map changes (``'bin'`` class) have independent commit
        policies; every committed correction bumps the modulation revision
        (stamped into each frame's flag5 tag) and is announced in-band as a
        typed ``TONE_UPDATE`` stream frame. ``None`` parameters keep the
        server defaults.

        Parameters
        ----------
        linewidth_hz : array-like or None, optional
            Per-tone resonator linewidths (Hz): one entry per modulated tone
            (``params_from_sweep(...)['linewidth_hz']``) or per active tone.
            If omitted, the server uses armed linewidth metadata, else fr/Ql
            of its calibrations.
        dry_run : bool, optional
            Full estimate/decide/log/announce pipeline with **no** hardware
            applies (default True). Disable once the behaviour is trusted.
        threshold_linewidths : float, optional
            Deadband on the *filtered* detuning (server default 0.05).
        confirm_windows : int, optional
            Consecutive decision windows over threshold before staging a
            correction (server default 3).
        gain : float, optional
            ``new_center = center + gain * center_detuning_hz``, the detuning
            being resonance minus centre (server default 1.0).
        max_step_linewidths : float, optional
            Per-decision correction clamp (server default 0.5).
        enable_mask : array-like of int or None, optional
            Tones allowed to receive corrections (default: all modulated).
        filter : {'boxcar', 'ewma'}, optional
            Averaging filter on the per-cycle detunings (server default
            'boxcar'). Boxcar of W cycles has a sinc response (first null at
            cycle_rate/W); EWMA is a single real pole at 1/(2*pi*tau).
        filter_window : int, optional
            Boxcar length in cycles (server default 10).
        filter_tau_s : float, optional
            EWMA time constant in seconds (server default 1.0).
        poll_interval_s : float, optional
            Consumer-task poll period (server default 0.2 s).
        ring_depth : int, optional
            Producer->consumer ring depth in frames (default ~2 s of samples).
        lo_auto_commit : bool, optional
            Auto-commit seamless LO-word corrections (server default True).
        lo_min_commit_interval_s : float, optional
            Minimum interval between lo commits (server default 5 s).
        bin_auto_commit : bool, optional
            Auto-commit bin/map re-arms (server default **False**: staged,
            flagged and logged, applied only on demand).
        bin_min_commit_interval_s : float, optional
            Minimum interval between bin commits (server default 30 s).
        commit_threshold_count : int or None, optional
            Commit policy: commit a class when >= M tones are staged.
        commit_interval_s : float or None, optional
            Commit policy: commit every T seconds if anything is staged.
        detuning_estimator : {'curvature', 'mobius'} or None, optional
            ``'curvature'``: the three-point slope/curvature of the centred
            phase (rotation-free; needs three distinct offsets). ``'mobius'``:
            the calibration's exact inversion of the averaged centred I/Q,
            which also tracks unmodulated tones (arm a zero-offset modulation
            so corrections stay revision-stamped). ``None`` (default) picks
            curvature when it can.
        **options
            Any other server tracking parameter
            (``ReadoutServer.TRACKING_DEFAULTS``), e.g. ``iq_average_s``,
            ``min_detuning_snr`` or ``unlock_detuning_linewidths``.

        Returns
        -------
        dict
            Server ack; ``result`` is the initial ``get_info('tracking')``
            payload.
        """
        message = {'request': 'enable_tracking', 'dry_run': bool(dry_run)}
        message.update(options)
        if linewidth_hz is not None:
            message['linewidth_hz'] = np.asarray(
                linewidth_hz, dtype=float).tolist()
        if enable_mask is not None:
            message['enable_mask'] = [int(i) for i in np.atleast_1d(enable_mask)]
        for key, value in (('threshold_linewidths', threshold_linewidths),
                           ('confirm_windows', confirm_windows),
                           ('gain', gain),
                           ('max_step_linewidths', max_step_linewidths),
                           ('filter', filter),
                           ('filter_window', filter_window),
                           ('filter_tau_s', filter_tau_s),
                           ('poll_interval_s', poll_interval_s),
                           ('ring_depth', ring_depth),
                           ('lo_auto_commit', lo_auto_commit),
                           ('lo_min_commit_interval_s', lo_min_commit_interval_s),
                           ('bin_auto_commit', bin_auto_commit),
                           ('bin_min_commit_interval_s', bin_min_commit_interval_s),
                           ('commit_threshold_count', commit_threshold_count),
                           ('commit_interval_s', commit_interval_s),
                           ('detuning_estimator', detuning_estimator)):
            if value is not None:
                message[key] = value
        return self.send_request(message)

    def disable_tracking(self):
        """Stop the tone-tracking loop (staged, uncommitted corrections are
        dropped; the modulation itself is untouched)."""
        return self.send_request({'request': 'disable_tracking'})

    def hold_tracking(self):
        """Pause tracking decisions/commits without tearing the loop down
        (e.g. around a critical dwell). Buffered data is discarded while
        held, so confirmation restarts on :meth:`resume_tracking`."""
        return self.send_request({'request': 'hold_tracking'})

    def resume_tracking(self):
        """Resume a held tracking loop (see :meth:`hold_tracking`)."""
        return self.send_request({'request': 'resume_tracking'})

    def commit_tracking_updates(self, classes=None, tones=None):
        """
        Immediately commit staged tracking corrections (on-demand policy).

        Parameters
        ----------
        classes : str, list of str, or None, optional
            Restrict to ``'lo'`` (seamless LO-word updates) and/or ``'bin'``
            (bin/map re-arms). ``None`` commits both classes.
        tones : array-like of int or None, optional
            Restrict to these tone indices; ``None`` commits every staged
            tone of the selected classes.

        Returns
        -------
        dict
            Server ack; ``result.commits`` lists one entry per committed
            class with the new revision and tone list (or ``dry_run: true``).
        """
        message = {'request': 'commit_tracking_updates'}
        if classes is not None:
            message['classes'] = classes
        if tones is not None:
            message['tones'] = [int(t) for t in np.atleast_1d(tones)]
        return self.send_request(message)

    def get_tracking_state(self):
        """
        Return the ``get_info('tracking')`` section for health monitoring.

        Three blocks:

        - ``summary`` — lean, array-wide health for frequent polling:
          per-state tone counts (``n_locked`` / ``n_drifting`` /
          ``n_recenter_pending`` / ``n_unlocked`` / ``n_no_data``),
          ``n_over_threshold``, drift extrema
          (``max_abs_center_detuning_linewidths`` / ``_hz``,
          ``median_abs_center_detuning_linewidths``), staged/commit/back-off counts
          and loop liveness (``filter_settled``, ``held``, ``dry_run``,
          ``last_estimate_age_s``). The same block appears in
          :meth:`health_check`.
        - ``tones`` — per-tone ``{state, center_detuning_linewidths,
          center_detuning_std_linewidths, slope_ratio, invalid_fraction,
          staged_center_hz}``. A **lost resonance** (tracking noise) shows
          ``state='unlocked'``, a low ``slope_ratio`` (the phase slope over
          the fit's on-resonance ``4 / linewidth``) and a large, noisy
          detuning.
        - ``controller`` — the full parameter/staged/counter detail.

        A pure server-side read, safe to poll while streaming.
        """
        return self.get_info('tracking')

    def _enable_fw_modulation(self, center=None, offsets=None, mod_indices=None,
                              n_dwell=4, n_settle=0, mode='auto', compensate_rx_ticks=0,
                              force=False, compensate_filterbank=None,
                              linewidth_hz=None):
        """
        Enable firmware-slot frequency modulation (``enable_modulation`` engine
        ``'fw'``). Loads up to ``n_slots`` combs
        (centre + per-slot offset) into the mixer LO slots and starts switching
        between them; the firmware stamps each accumulation with its live slot,
        which arrives as ``modulation_point = slot + 1`` in captured/streamed
        frames. Requires continuous streaming disabled and software modulation
        disabled (the two schemes share the frame[-5] tag word).

        Unlike :meth:`enable_modulation`, this starts switching immediately (no
        separate arm/stream split): follow with :meth:`get_samples` for a finite
        capture or :meth:`enable_stream` for a continuous tagged stream.

        Parameters
        ----------
        center : array-like or None
            Per-tone centre RF frequencies in Hz (user order). ``None`` uses the
            current live comb. With no args (and a previously-armed config) this
            re-enables that config.
        offsets : array-like or None
            Per-slot probe offsets in Hz: shape ``(n_slots,)`` (broadcast across
            the modulated tones) or ``(n_slots, len(mod_indices))`` (per tone).
            ``n_slots`` must be 1..mixer n_slots (4). Slot ``i`` holds the comb at
            ``centre + offsets[i]``; repeat a value to dwell a slot twice per cycle.
        mod_indices : array-like or None
            User-facing indices of tones to modulate. ``None`` = all regular
            (resonator) tones. Blind tones are rejected by the server.
        n_dwell : int, optional
            Accumulations per slot before the firmware advances (auto mode).
            Default 4.
        n_settle : int, optional
            Leading accumulations after each slot switch flagged as settling
            (``modulation_settling``), so consumers can drop the switch edge. The
            PSB 8-tap filter smears the switch over ~8 *pre-accumulation spectra*
            -- far less than one accumulation at a typical ``acc_len`` (~1000) --
            so this counts accumulations and is normally 0 or 1, not ~8. Must
            satisfy ``0 <= n_settle < n_dwell``. Default 0.
            ``group_cycles(..., include_settling=False)`` drops them.
        mode : {'auto', 'manual'}, optional
            'auto' (default): the firmware round-robins the slots every ``n_dwell``
            accumulations. 'manual': the firmware holds slot 0 until you call
            :meth:`set_modulation_slot` to switch (software-timed switching).
        compensate_rx_ticks : int, optional
            Per-slot RX phase compensation (307.2 MHz clock ticks) for the
            RX-vs-TX path delay, as in :meth:`enable_modulation`. Default 0.
        force : bool, optional
            Arm even if a slot offset pushes a tone beyond one filterbank channel
            from its armed bin (``needs_recenter``). Default ``False``.

        Returns
        -------
        dict
            Server ack (``result.revision``, ``result.mode``, ``result.n_slots``,
            ``result.n_dwell``, ``result.needs_recenter``).
        """
        self._warn_zero_phases()
        message = {'request': 'enable_fw_modulation',
                   'n_dwell': int(n_dwell),
                   'n_settle': int(n_settle),
                   'mode': str(mode),
                   'compensate_rx_ticks': int(compensate_rx_ticks),
                   'force': bool(force)}
        if compensate_filterbank is not None:
            message['compensate_filterbank'] = bool(compensate_filterbank)
        if center is not None:
            message['center'] = np.asarray(center, dtype=float).tolist()
        if offsets is not None:
            message['offsets'] = np.asarray(offsets, dtype=float).tolist()
        if mod_indices is not None:
            message['mod_indices'] = [int(i) for i in np.atleast_1d(mod_indices)]
        if linewidth_hz is not None:
            message['linewidth_hz'] = np.atleast_1d(
                np.asarray(linewidth_hz, dtype=float)).tolist()
        response = self.send_request(message)
        self._warn_modulation_response(response)
        return response

    def _set_fw_modulation_slot(self, slot):
        """Firmware-slot manual switch (see :meth:`set_modulation_slot`)."""
        return self.send_request({'request': 'set_fw_modulation_slot', 'slot': int(slot)})

    def _disable_fw_modulation(self):
        """Stop firmware-slot switching; tones rest at the centre comb (slot 0)."""
        return self.send_request({'request': 'disable_fw_modulation'})

    def enable_triggered_stream(self):
        """Enable triggered sample streaming on the server."""
        self._warn_zero_phases()
        message = {'request': 'enable_triggered_stream'}
        return self.send_request(message)

    def disable_triggered_stream(self):
        """Disable triggered sample streaming on the server."""
        message = {'request': 'disable_triggered_stream'}
        return self.send_request(message)

    def send_fake_trigger(self):
        """Send a software trigger for testing triggered streaming."""
        message = {'request': 'send_fake_trigger'}
        return self.send_request(message)

    def get_cal_freeze(self):
        """Return whether ADC calibration is currently frozen."""
        return self.get_parameter('cal_freeze')

    def set_cal_freeze(self,freeze):
        """Freeze (``freeze=True``) or unfreeze (``False``) the ADC background
        calibration."""
        return self.set_parameter('cal_freeze',freeze)

    def refresh_adc_cal(self, adc_cal_settle_time=2.0):
        """
        Refresh the ADC calibration by unfreezing, waiting for it to settle,
        then freezing again.

        Args:
            adc_cal_settle_time (float): Seconds to wait for calibration to
                settle after unfreezing. Default 2.0.
        """
        message = {'request': 'refresh_adc_cal', 'adc_cal_settle_time': adc_cal_settle_time}
        return self.send_request(message)

    def get_clock_source(self):
        """Get the current reference clock source ('internal' or 'external')."""
        return self.get_parameter('clock_source')

    def _set_clock_source(self, source):
        """Change the reference clock source. DISRUPTIVE - use sparingly.

        Private on purpose: changing the clock source runs ``krc-utils init``,
        which is only safe on a blank PL (issue #14 - running it while the PL is
        loaded with tones collapses the PL power rail and hangs the board). The
        server therefore applies it via a full deprogram -> clock-init ->
        reprogram cycle, which **resets BOTH pipelines** on the shared dual-
        pipeline firmware (all tones are dropped and resources re-initialised).

        For normal use, set the desired source in the config file
        (``firmware.clock_source``); it is applied safely at (re)program time.

        Parameters
        ----------
        source : str
            'internal' for the on-board 12.8 MHz oscillator, or
            'external' for a 10 MHz reference on clk0.

        Returns
        -------
        dict
            Server response including clock lock status after applying.
        """
        return self.set_parameter('clock_source', source)

    def get_clock_status(self):
        """Get PLL lock status of all clock chips.

        Returns
        -------
        dict
            Keys: 'all_locked' (bool), 'chips' (list of dicts with
            'name' and 'status' per chip).
        """
        return self.get_parameter('clock_status')

    def get_samples(self, num_samples,incl_system_info=True,burst=False,sparse_read=None,warmup=None):
        """
        Acquire num_samples samples from the readout server and return concatenated raw data.

        The server sends only active tones in user order, so the frame
        size depends on the number of active tones. The per-frame byte
        count is stored in sample_data['frame_bytes'] for parse_samples.

        Parameters
        ----------
        num_samples : int
            Number of accumulator samples to acquire.
        incl_system_info : bool, optional
            Include a system-info block in the returned data (default ``True``).
        burst : bool, optional
            Use a single burst transfer instead of streaming frames (default
            ``False``).
        sparse_read : bool or None, optional
            How the server reads the accumulator. ``None`` (default) lets it
            read only the active channels when that is cheaper than the whole
            buffer and fall back automatically when it is not -- which is the
            right choice essentially always. ``False`` forces the full-buffer
            read, ``True`` forces the partial one; both exist to diagnose a
            suspected read problem rather than to be set routinely.
        warmup : int or None, optional
            Accumulations the server reads and discards before the first sample
            (default ``None``: the server's 50). For diagnosing start-up loss.
        """
        if self.mock:
            return self._mock_server.get_samples(num_samples, incl_system_info, burst)

        self._warn_zero_phases()
        # Real time for the capture: server clock + counter before and after.
        time_anchors = [self.get_time_anchor()]
        # Pre-allocate the receive buffer (conservative upper bound) BEFORE
        # sending the request. Filling it takes ~190 ms for 30 000 samples;
        # done after the request, the server's send buffer (capped by
        # net.core.wmem_max, ~50 frames) filled meanwhile and it dropped
        # accumulations at the start of every capture above ~600 Hz.
        max_frame_bytes = 2048*2*4 + 10*4
        data_raw = bytearray(max_frame_bytes*num_samples)
        view = memoryview(data_raw)
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
            s.connect((self.request_server_address, self.request_server_port))
            message = {'request': 'get_samples', 'num_samples': num_samples, 'burst': burst,
                       'sparse_read': sparse_read}
            if warmup is not None:
                message['warmup'] = int(warmup)
            # Send message length
            message_data = json.dumps(message).encode()
            message_len = struct.pack('>I', len(message_data))
            s.sendall(message_len + message_data)

            def recv_exact(nbytes):
                buf = bytearray(nbytes)
                view = memoryview(buf)
                received = 0
                while received < nbytes:
                    n = s.recv_into(view[received:], nbytes - received)
                    if n == 0:
                        if received == 0:
                            return None
                        raise RuntimeError(
                            f'get_samples socket closed mid-frame '
                            f'({received}/{nbytes} bytes received)')
                    received += n
                return buf

            t0=time.time()
            frame_bytes = 0
            write_offset = 0
            frames_received = 0
            for j in range(num_samples):
                # Read data length
                raw_datalen = recv_exact(4)
                if raw_datalen is None:
                    break
                frame_bytes = struct.unpack('>I', raw_datalen)[0]
                frame = recv_exact(frame_bytes)
                if frame is None:
                    break
                if write_offset + frame_bytes > len(data_raw):
                    raise RuntimeError(
                        f'get_samples frame buffer too small for frame of '
                        f'{frame_bytes} bytes')
                view[write_offset:write_offset + frame_bytes] = frame
                write_offset += frame_bytes
                frames_received += 1
            t1=time.time()
            elapsed = max(t1 - t0, 1e-12)
            print(f"Received {frames_received}/{num_samples} samples in ~{elapsed} seconds "
                  f"(~{frames_received/elapsed} samples per second)")
            if frames_received != num_samples:
                raise RuntimeError(
                    f'get_samples received {frames_received}/{num_samples} frames. '
                    'The server likely rejected or closed the capture; check the server log.')
            time_anchors.append(self.get_time_anchor())
            revisions = [a.get('modulation_revision') for a in time_anchors if a]
            if len(set(revisions)) > 1:
                import warnings
                warnings.warn(
                    f'the modulation revision changed during this capture ({revisions[0]} -> '
                    f'{revisions[-1]}; a tracking commit?): frames are tagged with their '
                    "revision, and get_info('modulation') after the capture has the states",
                    stacklevel=2)
            if incl_system_info:
                info = self.get_info('all')
                self._warn_modulation_state(info.get('modulation'), stacklevel=2)
            else:
                info = {}
            sample_rate = self.get_sample_rate()
            # Trim buffer to actual data received
            data_raw = data_raw[:write_offset]
            sample_data = {'data_raw':data_raw,'sample_rate':sample_rate,
                           'info':info,'frame_bytes':frame_bytes,
                           'time_anchors':[a for a in time_anchors if a is not None]}
            return sample_data

    def get_stream(self, num_samples, incl_system_info=True, warmup=50, timeout=5.0):
        """
        Acquire num_samples samples from the continuous stream, returned in the
        same form as :meth:`get_samples`, so ``parse_samples`` reads it unchanged.

        Use this for noise captures. ``get_samples`` reads the accumulator in
        the server's request process, which shares its CPUs with ptp4l, journald
        and the network interrupts, and loses an accumulation whenever one of
        them holds it up for too long (about one a minute at 586 Hz on krm4-mcr,
        2026-11-02). The stream is read by the stream process on its own core.

        If the stream is off it is turned on for the capture and off again
        afterwards. If it is already on (another client is recording), the
        capture joins it and leaves it running.

        Unlike ``get_samples``:

        - frames are not aligned to the start of a modulation cycle, so the
          first cycle can be partial (``modulation.group_cycles`` drops it);
        - while the stream runs, a running tracker is fed and can commit, which
          the revision warning below reports.

        Parameters
        ----------
        num_samples : int
            Number of accumulator samples to return.
        incl_system_info : bool, optional
            Include ``get_info('all')`` in the returned data (default ``True``).
        warmup : int, optional
            Frames received and discarded before the first one returned
            (default 50, as ``get_samples``).
        timeout : float, optional
            Seconds to wait for a frame before giving up (default 5).

        Returns
        -------
        dict
            ``data_raw``, ``sample_rate``, ``info``, ``frame_bytes`` and
            ``time_anchors``, as ``get_samples``.
        """
        if self.mock:
            return self._mock_server.get_samples(num_samples, incl_system_info)

        self._warn_zero_phases()
        time_anchors = [self.get_time_anchor()]
        frames = []
        enabled_here = False
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
            s.settimeout(timeout)
            s.connect((self.stream_server_address, self.stream_server_port))
            stream = s.makefile('rb', buffering=1 << 20)
            try:
                # Connected first, so no frame of the capture is sent before
                # this client is there to receive it.
                if not self.get_info('server').get('streaming'):
                    reply = self.enable_stream()
                    if reply.get('status') != 'success':
                        raise RuntimeError(f'enable_stream failed: {reply}')
                    enabled_here = True
                t0 = time.time()
                while len(frames) < warmup + num_samples:
                    header = stream.read(4)
                    if len(header) < 4:
                        raise RuntimeError(
                            f'stream closed after {max(0, len(frames) - warmup)}/{num_samples} frames')
                    prefix = struct.unpack('>I', header)[0]
                    frame_type, datalen = prefix >> 24, prefix & 0xFFFFFF
                    frame = stream.read(datalen) if datalen else b''
                    if frame_type or not datalen:
                        continue        # a typed frame or the idle heartbeat
                    frames.append(frame)
                t1 = time.time()
            finally:
                if enabled_here:
                    self.disable_stream()
                stream.close()
        frames = frames[warmup:]
        print(f"Received {len(frames)} stream samples in ~{t1 - t0:.2f} seconds "
              f"(~{(len(frames) + warmup) / max(t1 - t0, 1e-12):.1f} samples per second)")
        if len({len(f) for f in frames}) > 1:
            raise RuntimeError('the tone count changed during this capture')
        time_anchors.append(self.get_time_anchor())
        revisions = [a.get('modulation_revision') for a in time_anchors if a]
        if len(set(revisions)) > 1:
            import warnings
            warnings.warn(
                f'the modulation revision changed during this capture ({revisions[0]} -> '
                f'{revisions[-1]}; a tracking commit?): frames are tagged with their '
                "revision, and get_info('modulation') after the capture has the states",
                stacklevel=2)
        if incl_system_info:
            info = self.get_info('all')
            self._warn_modulation_state(info.get('modulation'), stacklevel=2)
        else:
            info = {}
        return {'data_raw': bytearray(b''.join(frames)), 'sample_rate': self.get_sample_rate(),
                'info': info, 'frame_bytes': len(frames[0]) if frames else 0,
                'time_anchors': [a for a in time_anchors if a is not None]}


    @staticmethod
    def _modulation_center_frequencies_from_info(info, num_tones):
        """Return per-tone modulation centres from a ``get_info`` payload."""
        if not isinstance(info, dict):
            return None
        from souk_readout_tools.modulation import active_modulation_state
        state = active_modulation_state(info)   # software OR firmware-slot state
        if not isinstance(state, dict):
            return None
        state_tones = state.get('tones')
        if not isinstance(state_tones, list):
            return None

        centers = np.full(int(num_tones), np.nan, dtype=float)
        existing = info.get('tones', {}).get('frequencies_hz')
        if existing is not None:
            try:
                existing = np.asarray(existing, dtype=float)
                centers[:min(len(existing), len(centers))] = existing[:len(centers)]
            except (TypeError, ValueError):
                pass

        found = False
        for tone in state_tones:
            if not isinstance(tone, dict):
                continue
            try:
                idx = int(tone.get('index'))
                center_hz = float(tone['center_hz'])
            except (KeyError, TypeError, ValueError):
                continue
            if 0 <= idx < len(centers):
                centers[idx] = center_hz
                found = True
        if not found:
            return None
        return centers

    @staticmethod
    def _readout_correction_factors(info, num_tones):
        """Per-(point, tone) software readout-flattening factors from a
        ``get_info`` payload (see :func:`modulation.readout_correction_factors`)."""
        from souk_readout_tools.modulation import readout_correction_factors
        return readout_correction_factors(info, num_tones)

    @staticmethod
    def _normalise_modulated_sample_info(info, modulation_point, num_tones):
        """
        For modulated captures, expose centre frequencies in the standard
        ``info['tones']['frequencies_hz']`` slot used by plotting helpers.
        """
        if not isinstance(info, dict):
            return info
        if not np.any(np.asarray(modulation_point, dtype=int) > 0):
            return info

        centers = ReadoutClient._modulation_center_frequencies_from_info(
            info, num_tones)
        if centers is None:
            return info

        info = copy.deepcopy(info)
        tones = info.setdefault('tones', {})
        if 'frequencies_hz' in tones and 'post_capture_frequencies_hz' not in tones:
            tones['post_capture_frequencies_hz'] = copy.deepcopy(tones['frequencies_hz'])
        centers_list = centers.tolist()
        tones['frequencies_hz'] = centers_list
        tones['modulation_center_frequencies_hz'] = centers_list
        tones['frequencies_source'] = 'modulation.center_hz'
        tones['modulation_active_during_capture'] = True
        return info

    @staticmethod
    def _warn_on_dropped_accumulations(cnt, source):
        """
        Warn when the accumulation counter skips.

        A gap means the server missed accumulations at the source, so the
        returned samples are **not uniformly spaced**. Nothing downstream reads
        ``packet_counter`` -- a PSD will happily treat a gapped record as a
        continuous timebase -- so an unflagged gap is silently wrong rather
        than obviously wrong.
        """
        import warnings
        cnt = np.asarray(cnt)
        if cnt.size < 2:
            return
        d = np.diff(cnt.astype(np.int64))
        gaps = np.flatnonzero(d > 1)
        if not gaps.size:
            return
        lost = int((d[gaps] - 1).sum())
        total = cnt.size + lost
        first = int(gaps[0])
        warnings.warn(
            f"{source}: {lost} of {total} accumulations missing "
            f"({100.0 * lost / total:.3f}%) in {gaps.size} gap(s), first at "
            f"sample {first}. Samples are NOT uniformly spaced; inspect "
            f"np.diff(packet_counter) before computing a PSD.",
            stacklevel=3)

    @staticmethod
    def parse_samples(sample_data, num_tones=None, apply_readout_correction=True):
        """
        Parse raw sample data into per-tone I/Q arrays.

        The server sends only active tones in user order, so the data
        is already correctly ordered. Frame size is determined from
        sample_data['frame_bytes'] (set by get_samples) or derived
        from firmware_indices in the info['tones'] section.

        Falls back to 2048 channels for data from older servers that
        send all channels.

        Parameters
        ----------
        sample_data : dict
            Raw sample data returned by :py:meth:`get_samples`.
        num_tones : int or None, optional
            Override the tone count; ``None`` (default) infers it from the
            frame size / tone metadata.
        apply_readout_correction : bool, optional
            For modulated captures, apply the filterbank compensation's
            software readout-flattening factors (the modulation state's
            per-(point, tone) ``readout_correction``; the RX scale word is
            inert in current firmware, so this half of the compensation
            cannot land in hardware) to the parsed I/Q, so plots and
            downstream consumers see a flat channel without needing
            :func:`modulation.group_cycles`. Default ``True``. The output is
            marked with ``readout_correction_applied`` and ``group_cycles``
            skips its own application accordingly. Pass ``False`` for the
            raw accumulator values.
        """
        data_raw = sample_data['data_raw']
        sample_rate = sample_data['sample_rate']
        info = sample_data['info']
        num_headers = 10

        # Determine frame size and num_tones
        if 'frame_bytes' in sample_data:
            frame_bytes = sample_data['frame_bytes']
            num_tones = (frame_bytes // 4 - num_headers) // 2
        elif num_tones is None:
            tone_indices = info.get('tones', {}).get('firmware_indices')
            if tone_indices is not None:
                num_tones = len(tone_indices)
            else:
                num_tones = 2048

        datalen = num_tones * 2 * 4 + num_headers * 4
        num_samples = len(data_raw) // datalen
        i_data = np.zeros((num_samples, num_tones), dtype='<i4')
        q_data = np.zeros((num_samples, num_tones), dtype='<i4')
        cnt = np.zeros(num_samples, dtype=int)
        err = np.zeros(num_samples, dtype=int)
        tt = np.zeros(num_samples, dtype=np.uint64)
        flags = np.zeros((num_samples, 6), dtype=int)
        for j in range(num_samples):
            packet_offset = j * datalen
            all_data = np.frombuffer(data_raw[packet_offset:packet_offset+datalen], dtype='<i4')
            i_data[j] = all_data[::2][:num_tones]
            q_data[j] = all_data[1::2][:num_tones]
            # Header words are unsigned 32-bit on the wire (see
            # ReadoutServer.prepare_frame), so read them through an unsigned
            # view: no masking, and acc_cnt stays correct past 2**31.
            hdr = all_data[-num_headers:].view('<u4')
            err[j] = hdr[-1]
            cnt[j] = hdr[-2]
            tt[j] = (int(hdr[-4]) << 32) + int(hdr[-3])
            flags[j] = hdr[-10:-4]
        ReadoutClient._warn_on_dropped_accumulations(cnt, 'parse_samples')
        result = ReadoutClient._parsed_timestream(
            i_data, q_data, cnt, err, tt, flags, sample_rate, info,
            time.strftime('%Y-%m-%d %H:%M:%S UTC%z'), apply_readout_correction)
        # No event log for a sample capture: the state recorded in its info.
        from souk_readout_tools.stream_file import capture_adc_overvoltage
        result['adc_overvoltage'], result['adc_overvoltage_events'] = \
            capture_adc_overvoltage({'info': info}, cnt)
        if 'time_anchors' in sample_data:
            # Server clock + counter around the capture: stream_file.capture_time_model.
            result['time_anchors'] = sample_data['time_anchors']
        return result

    @staticmethod
    def _decode_modulation_flag(flag5):
        """``(point, settling, revision)`` int arrays from the flag5 words.

        The fast-modulation tag lives in flag5 (frame[-5]); decode it as
        UNSIGNED because the revision (bits 17..31) can set the int32 sign bit:
          bits 0..15  = active point (0 = modulation off, 1..N = the point)
          bit 16      = settling/transient marker
          bits 17..31 = config revision
        Plain (non-modulated) streams leave flag5 = 0, so these decode to
        zeros and remain fully backward compatible.
        """
        f5 = np.asarray(flag5).astype(np.uint32)
        return ((f5 & 0xFFFF).astype(int),
                ((f5 >> 16) & 0x1).astype(int),
                ((f5 >> 17) & 0x7FFF).astype(int))

    @staticmethod
    def _parsed_timestream(i_data, q_data, cnt, err, tt, flags, sample_rate,
                          info, date, apply_readout_correction,
                          tone_indices=None, total_tones=None):
        """Build a common parsed result from sample-major I/Q and header arrays.

        By default column ``j`` holds tone ``j``. A subset (the live viewer's
        displayed tones) passes ``tone_indices`` -- the tone of each column --
        and ``total_tones``, which the info and readout correction refer to.
        """
        num_samples, num_tones = i_data.shape
        if tone_indices is None:
            tone_indices, total_tones = np.arange(num_tones), num_tones
        tone_indices = np.asarray(tone_indices, dtype=int)
        modulation_point, modulation_settling, modulation_revision = \
            ReadoutClient._decode_modulation_flag(flags[:, 5])
        info = ReadoutClient._normalise_modulated_sample_info(
            info, modulation_point, total_tones)

        # Software readout flattening (filterbank compensation, RX half): the
        # RX scale word is inert in current firmware, so the server reports
        # per-(point, tone) linear gain factors in the modulation state and
        # they are applied here, per sample via the point tag. Downstream
        # consumers (plots, group_cycles, demod) then see a flat channel;
        # group_cycles skips its own application when it sees the marker.
        readout_correction_applied = False
        if apply_readout_correction and np.any(modulation_point > 0):
            factors = ReadoutClient._readout_correction_factors(info, total_tones)
            if factors is not None:
                factors = factors[:, tone_indices]
                n_points = factors.shape[0]
                valid = (modulation_point >= 1) & (modulation_point <= n_points)
                gain = np.ones((num_samples, num_tones), dtype=float)
                gain[valid] = factors[modulation_point[valid] - 1]
                i_data = i_data * gain
                q_data = q_data * gain
                readout_correction_applied = True

        data_dict = {'date': date,
                    'num_tones':num_tones,
                    'num_samples':num_samples,
                    'sample_rate':sample_rate,
                    'info':info,
                    'i_data':{f'{t:04d}':i_data[:,i] for i, t in enumerate(tone_indices)},
                    'q_data':{f'{t:04d}':q_data[:,i] for i, t in enumerate(tone_indices)},
                    'packet_counter':cnt,
                    'packet_error':err,
                    'telescope_time':tt,
                    'stream_flags':{f'flag{i}':flags[:,i] for i in range(flags.shape[1])},
                    'modulation_point': modulation_point,
                    'modulation_settling': modulation_settling,
                    'modulation_revision': modulation_revision,
                    'readout_correction_applied': readout_correction_applied,
                    }

        return data_dict

    @staticmethod
    def export_samples(filename, sample_data, num_tones_to_save=None,file_format=None):
        """Export raw or parsed sample captures to npy, json, or CSV.

        Parameters
        ----------
        filename : str
            Output path; its extension selects the format if ``file_format``
            is not given.
        sample_data : dict
            Raw (from :py:meth:`get_samples`) or already-parsed sample data.
        num_tones_to_save : int or None, optional
            Limit the number of tones written when parsing raw data; ``None``
            saves all.
        file_format : {'npy', 'json', 'csv'} or None, optional
            Output format; ``None`` (default) infers it from ``filename``.
        """
        filepath, file_format = ReadoutClient._resolve_export_path(
            filename, file_format, ('npy', 'json', 'csv'))

        if 'data_raw' in sample_data.keys():
            data_dict = ReadoutClient.parse_samples(sample_data,num_tones=num_tones_to_save)
        else:
            data_dict = sample_data

        if file_format == 'npy':
            np.save(filepath, data_dict)

        elif file_format == 'json':
            # Convert numpy arrays to lists for JSON serialization, including nested arrays
            json_data_dict = {}
            for key, value in data_dict.items():
                if isinstance(value, dict):
                    json_data_dict[key] = {
                        sub_key: sub_value.tolist() if isinstance(sub_value, np.ndarray) else sub_value
                        for sub_key, sub_value in value.items()
                    }
                elif isinstance(value, np.ndarray):
                    json_data_dict[key] = value.tolist()
                else:
                    json_data_dict[key] = value

            with open(filepath, 'w') as file:
                json.dump(json_data_dict, file, indent=4)

        elif file_format == 'csv':
            with open(filepath, mode='w', newline='') as file:
                writer = csv.writer(file)
                # Write the metadata
                writer.writerow(['# date', data_dict['date']])
                writer.writerow(['# num_tones', data_dict['num_tones']])
                writer.writerow(['# num_samples', data_dict['num_samples']])
                writer.writerow(['# sample_rate', data_dict['sample_rate']])
                ReadoutClient._write_csv_info_metadata(writer, data_dict['info'])
                # Write the header for i_data, q_data, packet_counter, packet_error, and stream_flags
                header = []
                for i in range(data_dict['num_tones']):
                    header.extend([f'i_data_{i:04d}', f'q_data_{i:04d}'])
                header.extend(['packet_counter', 'packet_error', 'telescope_time'])
                num_flags = len(data_dict['stream_flags'])
                header.extend([f'flag{i}' for i in range(num_flags)])
                writer.writerow(header)
                # Write the data rows
                for j in range(data_dict['num_samples']):
                    row = []
                    for i in range(data_dict['num_tones']):
                        row.extend([data_dict['i_data'][f'{i:04d}'][j], data_dict['q_data'][f'{i:04d}'][j]])
                    row.append(data_dict['packet_counter'][j])
                    row.append(data_dict['packet_error'][j])
                    row.append(int(data_dict['telescope_time'][j]))
                    row.extend([data_dict['stream_flags'][f'flag{k}'][j] for k in range(num_flags)])
                    writer.writerow(row)

        elif file_format == 'dirfile':
            raise NotImplementedError("dirfile format not yet implemented.")

        elif file_format == 'hdf5':
            raise NotImplementedError("hdf5 format not yet implemented.")

        else:
            raise ValueError(f"Invalid file_format {file_format}. Must be one of 'npy', 'json', 'csv', 'dirfile', or 'hdf5'.")

    @staticmethod
    def import_samples(filename):
        """Import sample captures from ``filename`` (written by
        ``export_samples``); the format is inferred from its extension."""
        data_dict={}
        if filename.endswith('.npy'):
            data_dict = np.load(filename,allow_pickle=True).item()

        elif filename.endswith('.json'):
            with open(filename,'r') as file:
                data_dict = json.load(file)
                for item in data_dict:
                    if isinstance(data_dict[item],list):
                        data_dict[item] = np.array(data_dict[item])
                    if isinstance(data_dict[item],dict):
                        for sub_item in data_dict[item]:
                            if isinstance(data_dict[item][sub_item],list):
                                data_dict[item][sub_item] = np.array(data_dict[item][sub_item])
                            if isinstance(data_dict[item][sub_item],dict):
                                for sub_sub_item in data_dict[item][sub_item]:
                                    if isinstance(data_dict[item][sub_item][sub_sub_item],list):
                                        data_dict[item][sub_item][sub_sub_item] = np.array(data_dict[item][sub_item][sub_sub_item])

        elif filename.endswith('.csv'):
            with open(filename, mode='r') as file:
                lines=file.readlines()
                header_lines=0
                for line in lines:
                    if line.startswith('#'):
                        header_lines+=1
                        key = line.split(',')[0].lstrip('# ')
                        value = line[line.find(',')+1:].strip()
                        if value.startswith('"') and value.endswith('"'):
                            value = value[1:-1]
                        try:
                            value = ast.literal_eval(value)
                        except (ValueError, SyntaxError):
                            pass
                        data_dict[key] = value

            data = np.genfromtxt(filename, delimiter=',',names=True,skip_header=header_lines)
            data_dict['i_data'] = {f'{i:04d}':data[f'i_data_{i:04d}'].astype(int) for i in range(data_dict['num_tones'])}
            data_dict['q_data'] = {f'{i:04d}':data[f'q_data_{i:04d}'].astype(int) for i in range(data_dict['num_tones'])}
            data_dict['packet_counter'] = data['packet_counter'].astype(int)
            data_dict['packet_error'] = data['packet_error'].astype(int)
            if 'telescope_time' in data.dtype.names:
                data_dict['telescope_time'] = data['telescope_time'].astype(np.uint64)
            else:
                data_dict['telescope_time'] = np.zeros(len(data['packet_counter']), dtype=np.uint64)
            num_flags = sum(1 for name in data.dtype.names if name.startswith('flag'))
            data_dict['stream_flags'] = {f'flag{i}':data[f'flag{i}'].astype(int) for i in range(num_flags)}

        elif filename.endswith('.hdf5'):
            raise NotImplementedError("hdf5 format not yet implemented.")
        elif os.path.endswith('.dirfile'):
            raise NotImplementedError("dirfile format not yet implemented.")
        else:
            raise ValueError(f"Invalid file format {filename.split('.')[-1]}")
        return data_dict

    def get_accumulator_snapshots(self, tone_index, num_snapshots, fast=False):
        """
        Acquire num_snapshots pre-accumulation snapshots for a single tone.

        Each snapshot contains 1024 complex samples at the FFT output rate
        (before accumulation).

        Args:
            tone_index (int): Tone index to snapshot.
            num_snapshots (int): Number of snapshots to acquire.
            fast (bool): If True, use the server's manual devmem path.
                         Default False uses the standard CASPER snapshot API.

        Returns:
            dict with keys:
                'snapshots': Complex array of shape (num_snapshots, 1024).
                'tone_index': The tone index that was snapshotted.
                'sample_rate': The pre-accumulation sample rate in Hz
                               (FFT output rate = accumulated rate * acc_len).
        """
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
            s.connect((self.request_server_address, self.request_server_port))
            message = {'request': 'get_accumulator_snapshots',
                       'tone_index': tone_index,
                       'num_snapshots': num_snapshots,
                       'fast': bool(fast)}
            message_data = json.dumps(message).encode()
            message_len = struct.pack('>I', len(message_data))
            s.sendall(message_len + message_data)

            result = None
            t0 = time.time()
            for j in range(num_snapshots):
                # Read data length
                raw_datalen = s.recv(4)
                if not raw_datalen:
                    break
                datalen = struct.unpack('>I', raw_datalen)[0]

                # Receive the snapshot data
                data_buf = bytearray(datalen)
                view = memoryview(data_buf)
                received_len = 0
                while received_len < datalen:
                    packet_len = s.recv_into(view[received_len:], datalen - received_len)
                    if packet_len == 0:
                        break
                    received_len += packet_len
                if received_len < datalen:
                    print(f"Expected {datalen} bytes, but only received {received_len} bytes.")
                    break

                snapshot = np.frombuffer(data_buf, dtype=np.complex128)
                if result is None:
                    result = np.zeros((num_snapshots, len(snapshot)), dtype=np.complex128)
                result[j] = snapshot

            t1 = time.time()
            print(f"Received {num_snapshots} snapshots in {t1-t0:.3f}s "
                  f"({num_snapshots/(t1-t0):.1f} snapshots/s)")

        acc_len = self.get_info('pipeline')['acc_len']
        accumulated_rate = self.get_sample_rate()
        snapshot_rate = accumulated_rate * acc_len

        return {'snapshots': result,
                'tone_index': tone_index,
                'sample_rate': snapshot_rate,
                'num_snapshots': num_snapshots,
                'len_snapshot': result.shape[1] if result is not None else 0,
                'fast': bool(fast)}

    @staticmethod
    def _normalise_snapshot_data(snapshot_data):
        """Return accumulator snapshot data with consistent array metadata."""
        if 'snapshots' not in snapshot_data:
            raise ValueError(
                "Accumulator snapshot data must contain a 'snapshots' array.")

        data_dict = dict(snapshot_data)
        snapshots = np.asarray(data_dict['snapshots'], dtype=np.complex128)
        if snapshots.ndim == 1:
            snapshots = snapshots[np.newaxis, :]
        if snapshots.ndim != 2:
            raise ValueError(
                "snapshots must be a 2D array of shape "
                "(num_snapshots, len_snapshot).")

        data_dict['snapshots'] = snapshots
        data_dict.setdefault('num_snapshots', snapshots.shape[0])
        data_dict.setdefault('len_snapshot', snapshots.shape[1])
        return data_dict

    @staticmethod
    def export_snapshot(filename, snapshot_data, file_format=None):
        """
        Export accumulator snapshot data to npy, json, or CSV.

        This is for pre-accumulation snapshots returned by
        ``get_accumulator_snapshots()``, not ADC/DAC snapshots.

        Parameters
        ----------
        filename : str
            Output path; its extension selects the format when ``file_format``
            is not given.
        snapshot_data : dict
            Snapshot data to export.
        file_format : {'npy', 'json', 'csv'} or None, optional
            Output format; ``None`` (default) infers it from ``filename``
            (falling back to ``'npy'``).
        """
        filepath, file_format = ReadoutClient._resolve_export_path(
            filename, file_format, ('npy', 'json', 'csv'), default='npy')
        data_dict = ReadoutClient._normalise_snapshot_data(snapshot_data)

        dirpath = os.path.dirname(filepath)
        if dirpath and not os.path.exists(dirpath):
            os.makedirs(dirpath)

        if file_format == 'npy':
            np.save(filepath, data_dict)

        elif file_format == 'json':
            with open(filepath, 'w') as file:
                json.dump(ReadoutClient._json_ready(data_dict), file, indent=4)

        elif file_format == 'csv':
            snapshots = data_dict['snapshots']
            with open(filepath, mode='w', newline='') as file:
                writer = csv.writer(file)
                if 'date' in data_dict:
                    writer.writerow(['# date', data_dict['date']])
                if 'tone_index' in data_dict:
                    writer.writerow(['# tone_index', data_dict['tone_index']])
                writer.writerow(['# sample_rate', data_dict.get('sample_rate', '')])
                writer.writerow(['# num_snapshots', snapshots.shape[0]])
                writer.writerow(['# len_snapshot', snapshots.shape[1]])
                if 'fast' in data_dict:
                    writer.writerow(['# fast', data_dict['fast']])
                writer.writerow(['# csv_layout', 'snapshot_columns'])
                if isinstance(data_dict.get('info'), dict):
                    ReadoutClient._write_csv_info_metadata(
                        writer, data_dict['info'])

                header = ['sample_index']
                for snap_index in range(snapshots.shape[0]):
                    header.extend([
                        f'snapshot_{snap_index:04d}_i',
                        f'snapshot_{snap_index:04d}_q',
                    ])
                writer.writerow(header)
                for sample_index in range(snapshots.shape[1]):
                    row = [sample_index]
                    for snap_index in range(snapshots.shape[0]):
                        value = snapshots[snap_index, sample_index]
                        row.extend([value.real, value.imag])
                    writer.writerow(row)

        else:
            raise ValueError(
                f"Invalid file_format {file_format}. Must be one of "
                "'npy', 'json', or 'csv'.")

    @staticmethod
    def import_snapshot(filename):
        """Import accumulator snapshot data from ``filename`` (written by
        ``export_snapshot``)."""
        if filename.endswith('.npy'):
            data_dict = np.load(filename, allow_pickle=True).item()
            return ReadoutClient._normalise_snapshot_data(data_dict)

        if filename.endswith('.json'):
            with open(filename, 'r') as file:
                data_dict = ReadoutClient._restore_json_value(json.load(file))
            return ReadoutClient._normalise_snapshot_data(data_dict)

        if filename.endswith('.csv'):
            data_dict, header_lines = ReadoutClient._read_csv_comment_metadata(
                filename)
            data = np.genfromtxt(
                filename, delimiter=',', names=True, skip_header=header_lines)
            data = np.atleast_1d(data)
            snapshot_indices = ReadoutClient._snapshot_csv_indices(
                data.dtype.names)
            snapshots = np.vstack([
                np.atleast_1d(data[f'snapshot_{index:04d}_i'])
                + 1j*np.atleast_1d(data[f'snapshot_{index:04d}_q'])
                for index in snapshot_indices
            ])
            data_dict['snapshots'] = snapshots
            data_dict.setdefault('num_snapshots', snapshots.shape[0])
            data_dict.setdefault('len_snapshot', snapshots.shape[1])
            return ReadoutClient._normalise_snapshot_data(data_dict)

        if filename.endswith('.hdf5'):
            raise NotImplementedError("hdf5 format not yet implemented.")
        if filename.endswith('.dirfile'):
            raise NotImplementedError("dirfile format not yet implemented.")
        raise ValueError(f"Invalid file format {filename.split('.')[-1]}")

    @staticmethod
    def analyse_accumulator_snapshots(snapshot_data, threshold=6.0):
        """
        Summarise per-frame changes in pre-accumulator snapshots.

        Frames are flagged using a robust (MAD-based) z-score on each
        per-frame metric: |mean|, real/imag mean, noise RMS, I std, Q std.
        A frame is suspect if any metric's |z| exceeds ``threshold``. The
        MAD is scaled by 1.4826 so ``threshold`` is in units of equivalent
        Gaussian sigma.

        Args:
            snapshot_data: Dict returned by get_accumulator_snapshots(), or a
                           2D complex array with shape (frames, samples).
            threshold: MAD z-score above which frames are flagged. Typical
                       values are 5-6. Lower flags more frames; higher
                       flags fewer.

        Returns:
            Dict of per-frame arrays, per-metric z-scores (``*_z``), and
            ``suspect_indices``.
        """
        if isinstance(snapshot_data, dict):
            snapshots = snapshot_data.get('snapshots')
        else:
            snapshots = snapshot_data

        snapshots = np.asarray(snapshots)
        if snapshots.ndim != 2:
            raise ValueError('snapshots must be a 2D array of shape '
                             '(num_snapshots, len_snapshot)')
        if snapshots.shape[0] == 0:
            raise ValueError('snapshots array is empty')

        eps = np.finfo(float).tiny
        threshold = float(threshold)
        if threshold <= 0.0:
            raise ValueError('threshold must be positive')

        frame_mean = np.mean(snapshots, axis=1)
        centered = snapshots - frame_mean[:, None]
        noise_rms = np.sqrt(np.mean(np.abs(centered) ** 2, axis=1))
        i_std = np.std(snapshots.real, axis=1)
        q_std = np.std(snapshots.imag, axis=1)
        abs_mean = np.abs(frame_mean)

        reference_mean = (np.median(frame_mean.real)
                          + 1j * np.median(frame_mean.imag))
        reference_abs_mean = max(float(np.median(abs_mean)), eps)
        reference_noise_rms = max(float(np.median(noise_rms)), eps)
        reference_i_std = max(float(np.median(i_std)), eps)
        reference_q_std = max(float(np.median(q_std)), eps)
        reference_i_mean = float(np.median(frame_mean.real))
        reference_q_mean = float(np.median(frame_mean.imag))

        if abs(reference_mean) > eps:
            complex_mean_ratio = frame_mean / reference_mean
            phase_offset_rad = np.angle(complex_mean_ratio)
        else:
            complex_mean_ratio = np.full(frame_mean.shape, np.nan + 1j*np.nan)
            phase_offset_rad = np.full(frame_mean.shape, np.nan)

        abs_mean_ratio = abs_mean / reference_abs_mean
        noise_rms_ratio = noise_rms / reference_noise_rms
        i_std_ratio = i_std / reference_i_std
        q_std_ratio = q_std / reference_q_std
        if abs(reference_i_mean) > eps:
            i_mean_ratio = frame_mean.real / reference_i_mean
        else:
            i_mean_ratio = np.full(frame_mean.shape, np.nan)
        if abs(reference_q_mean) > eps:
            q_mean_ratio = frame_mean.imag / reference_q_mean
        else:
            q_mean_ratio = np.full(frame_mean.shape, np.nan)

        def _mad_z(values):
            """Robust z-scores via the median absolute deviation (0 if no spread)."""
            v = np.asarray(values, dtype=float)
            med = np.median(v)
            scale = 1.4826 * np.median(np.abs(v - med))
            if scale <= eps:
                return np.zeros_like(v)
            return (v - med) / scale

        abs_mean_z = _mad_z(abs_mean)
        noise_rms_z = _mad_z(noise_rms)
        i_std_z = _mad_z(i_std)
        q_std_z = _mad_z(q_std)
        i_mean_z = _mad_z(frame_mean.real)
        q_mean_z = _mad_z(frame_mean.imag)

        suspect_mask = (
            (np.abs(abs_mean_z) > threshold) |
            (np.abs(noise_rms_z) > threshold) |
            (np.abs(i_std_z) > threshold) |
            (np.abs(q_std_z) > threshold) |
            (np.abs(i_mean_z) > threshold) |
            (np.abs(q_mean_z) > threshold)
        )

        return {
            'frame_mean': frame_mean,
            'complex_mean_ratio': complex_mean_ratio,
            'abs_mean_ratio': abs_mean_ratio,
            'i_mean_ratio': i_mean_ratio,
            'q_mean_ratio': q_mean_ratio,
            'phase_offset_rad': phase_offset_rad,
            'noise_rms': noise_rms,
            'noise_rms_ratio': noise_rms_ratio,
            'i_std': i_std,
            'q_std': q_std,
            'i_std_ratio': i_std_ratio,
            'q_std_ratio': q_std_ratio,
            'abs_mean_z': abs_mean_z,
            'noise_rms_z': noise_rms_z,
            'i_std_z': i_std_z,
            'q_std_z': q_std_z,
            'i_mean_z': i_mean_z,
            'q_mean_z': q_mean_z,
            'reference_mean': reference_mean,
            'reference_abs_mean': reference_abs_mean,
            'reference_i_mean': reference_i_mean,
            'reference_q_mean': reference_q_mean,
            'reference_noise_rms': reference_noise_rms,
            'suspect_indices': np.flatnonzero(suspect_mask),
        }

    def batch_snapshots(self, tone_indices=None, num_snapshots=10,
                        export_file=None, plot=False, verbose=True):
        """
        Acquire pre-accumulator snapshots for multiple tones in a single
        server request.

        Uses batch_accumulator_snapshots on the server so the
        tone-to-firmware-channel lookup happens once, and all data streams
        over a single TCP connection.

        Note on indexing: tone_indices are user-facing ordinal indices
        (0, 1, 2, ...) corresponding to the order tones were set, not
        firmware LO channel indices (which may be non-contiguous due to
        VACC constraints). The translation to firmware channels happens
        server-side.

        Args:
            tone_indices: List of user-facing tone indices to snapshot,
                          or None for all active tones.
            num_snapshots (int): Number of 1024-sample snapshots per tone.
            export_file (str): Path to save results. Defaults to .npz when
                               no recognised extension is supplied. None to skip.
            plot (bool): If True, plot time-domain and power spectrum for
                         each tone.
            verbose (bool): Print progress.

        Returns:
            dict with keys:
                'results': dict mapping tone_index -> snapshot dict (as
                           returned by get_accumulator_snapshots).
                'sample_rate': Pre-accumulator sample rate in Hz.
                'num_snapshots': Snapshots per tone.
                'len_snapshot': Samples per snapshot.
                'tone_frequencies': Array of tone frequencies in Hz.
                'firmware_indices': Firmware LO channel indices for each
                                    tone (from detailed tone frequency query).
                'info': Structured info dict at time of capture, also copied
                        into each per-tone dict in 'results' so a single tone
                        stays self-describing. ``format='freq_diss'`` needs the
                        parked tone frequencies and ``acc_len`` from here.
                'date': Capture time.
        """
        freqs = self.get_tone_frequencies()
        n_tones = len(freqs)

        # Get firmware-level tone index mapping for reference
        freq_details = self.get_tone_frequencies(detailed_output=True)
        fw_indices = freq_details.get('rx', {}).get('tone_indices', list(range(n_tones)))

        if tone_indices is None:
            tone_indices = list(range(n_tones))
        else:
            tone_indices = list(tone_indices)
            for idx in tone_indices:
                if idx < 0 or idx >= n_tones:
                    raise ValueError(
                        f"Tone index {idx} out of range (0 to {n_tones - 1})")

        # One structured info snapshot for the whole batch, taken at capture
        # time. The freq/diss conversion reads the parked tone frequencies and
        # acc_len from here; without it the conversion falls back to the
        # midpoint of the sweep range, which is not where the tone sat.
        info = self.get_info('all')
        acc_len = info['pipeline']['acc_len']
        accumulated_rate = self.get_sample_rate()
        snapshot_rate = accumulated_rate * acc_len

        # Single server request for all tones
        results = {}
        total_frames = len(tone_indices) * num_snapshots
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
            s.connect((self.request_server_address, self.request_server_port))
            message = {'request': 'batch_accumulator_snapshots',
                       'tone_indices': tone_indices,
                       'num_snapshots': num_snapshots}
            message_data = json.dumps(message).encode()
            message_len = struct.pack('>I', len(message_data))
            s.sendall(message_len + message_data)

            t0 = time.time()
            for i, tidx in enumerate(tone_indices):
                if verbose:
                    fw_idx = fw_indices[tidx] if tidx < len(fw_indices) else '?'
                    print(f"Snapshotting tone {tidx} (fw chan {fw_idx}, "
                          f"{i+1}/{len(tone_indices)}, "
                          f"{freqs[tidx]/1e6:.3f} MHz)...")
                tone_data = None
                for j in range(num_snapshots):
                    raw_datalen = s.recv(4)
                    if not raw_datalen:
                        raise RuntimeError("Server closed connection unexpectedly")
                    datalen = struct.unpack('>I', raw_datalen)[0]
                    data_buf = bytearray(datalen)
                    view = memoryview(data_buf)
                    received_len = 0
                    while received_len < datalen:
                        packet_len = s.recv_into(view[received_len:], datalen - received_len)
                        if packet_len == 0:
                            break
                        received_len += packet_len
                    if received_len < datalen:
                        raise RuntimeError(f"Expected {datalen} bytes, got {received_len}")
                    snapshot = np.frombuffer(data_buf, dtype=np.complex128)
                    if tone_data is None:
                        tone_data = np.zeros((num_snapshots, len(snapshot)), dtype=np.complex128)
                    tone_data[j] = snapshot
                results[tidx] = {
                    'snapshots': tone_data,
                    'tone_index': tidx,
                    'sample_rate': snapshot_rate,
                    'num_snapshots': num_snapshots,
                    'len_snapshot': (
                        tone_data.shape[1] if tone_data is not None else 0),
                }
            t1 = time.time()
            if verbose:
                print(f"Received {total_frames} snapshots for {len(tone_indices)} tones "
                      f"in {t1-t0:.3f}s ({total_frames/(t1-t0):.1f} snapshots/s)")

        output = {
            'results': results,
            'sample_rate': snapshot_rate,
            'num_snapshots': num_snapshots,
            'tone_indices': np.asarray(tone_indices, dtype=int),
            'tone_frequencies': freqs,
            'firmware_indices': fw_indices,
            'info': info,
            'date': time.strftime('%Y-%m-%d %H:%M:%S UTC%z'),
        }
        output = self._normalise_batch_snapshot_data(output)

        if export_file is not None:
            self._export_batch_snapshots(output, export_file, verbose)

        if plot:
            self._plot_batch_snapshots(output)

        return output

    def batch_snapshot(self, *args, **kwargs):
        """Alias for :py:meth:`batch_snapshots` using singular naming.

        ``*args`` and ``**kwargs`` are forwarded unchanged; see
        :py:meth:`batch_snapshots` for the accepted parameters.
        """
        return self.batch_snapshots(*args, **kwargs)

    @staticmethod
    def _normalise_batch_snapshot_data(batch_data):
        """Return batch accumulator snapshot data with consistent metadata."""
        if 'results' not in batch_data:
            raise ValueError("Batch snapshot data must contain 'results'.")

        data_dict = dict(batch_data)
        results = {}
        for tone_index, snap_data in data_dict['results'].items():
            tone_index = int(tone_index)
            snap_dict = dict(snap_data)
            snap_dict.setdefault('tone_index', tone_index)
            if 'sample_rate' not in snap_dict and 'sample_rate' in data_dict:
                snap_dict['sample_rate'] = data_dict['sample_rate']
            # A single tone's dict is routinely used on its own, so it needs
            # the batch's info to stay self-describing for the freq/diss
            # conversion and for acc_len.
            if 'info' not in snap_dict and data_dict.get('info') is not None:
                snap_dict['info'] = data_dict['info']
            results[tone_index] = ReadoutClient._normalise_snapshot_data(
                snap_dict)

        tone_indices = np.asarray(list(results.keys()), dtype=int)
        data_dict['results'] = results
        data_dict['tone_indices'] = np.asarray(
            data_dict.get('tone_indices', tone_indices), dtype=int)
        data_dict['num_snapshots'] = int(data_dict.get(
            'num_snapshots',
            next(iter(results.values()))['num_snapshots']
            if results else 0))
        if 'len_snapshot' not in data_dict:
            if results:
                len_snapshots = np.asarray(
                    [snap['len_snapshot'] for snap in results.values()],
                    dtype=int)
                if np.all(len_snapshots == len_snapshots[0]):
                    data_dict['len_snapshot'] = int(len_snapshots[0])
                else:
                    data_dict['len_snapshot'] = len_snapshots
            else:
                data_dict['len_snapshot'] = 0
        if 'sample_rate' not in data_dict and results:
            data_dict['sample_rate'] = next(iter(results.values())).get(
                'sample_rate', 0.0)
        data_dict['tone_frequencies'] = np.asarray(
            data_dict.get('tone_frequencies', []))
        data_dict['firmware_indices'] = np.asarray(
            data_dict.get('firmware_indices', []))
        return data_dict

    @staticmethod
    def export_batch_snapshots(filename, batch_data, file_format=None):
        """
        Export batch accumulator snapshot data to npz, npy, json, or CSV.

        ``npz`` is the default and matches the original batch snapshot save
        layout used by ``batch_snapshots(export_file=...)``. Its snapshots
        are stored as int32 I/Q pairs (``snapshots_tone_<i>`` of shape
        ``(num_snapshots, len_snapshot, 2)``), the firmware's own word, when
        they are whole int32 values, and as complex128 otherwise;
        :py:meth:`import_batch_snapshots` returns complex128 either way.

        Parameters
        ----------
        filename : str
            Output path; its extension selects the format when ``file_format``
            is not given.
        batch_data : dict
            Batch snapshot data from :py:meth:`batch_snapshots`.
        file_format : {'npz', 'npy', 'json', 'csv'} or None, optional
            Output format; ``None`` (default) infers it from ``filename``
            (falling back to ``'npz'``).
        """
        filepath, file_format = ReadoutClient._resolve_export_path(
            filename, file_format, ('npz', 'npy', 'json', 'csv'), default='npz')
        data_dict = ReadoutClient._normalise_batch_snapshot_data(batch_data)

        dirpath = os.path.dirname(filepath)
        if dirpath and not os.path.exists(dirpath):
            os.makedirs(dirpath)

        if file_format == 'npz':
            save_dict = {
                'sample_rate': data_dict['sample_rate'],
                'num_snapshots': data_dict['num_snapshots'],
                'len_snapshot': data_dict['len_snapshot'],
                'tone_frequencies': data_dict['tone_frequencies'],
                'tone_indices': data_dict['tone_indices'],
                'firmware_indices': data_dict['firmware_indices'],
            }
            # The capture-time info (tone frequencies, PFB channel offsets,
            # acc_len) as JSON, so the file stays self-describing without pickle.
            if data_dict.get('info') is not None:
                save_dict['info_json'] = np.array(json.dumps(
                    ReadoutClient._json_ready(data_dict['info']), default=str))
            if data_dict.get('date') is not None:
                save_dict['date'] = np.array(str(data_dict['date']))
            # Snapshot words are int32 I/Q on the FPGA, so store them as int32
            # pairs (last axis I, Q): lossless at half the size of complex128.
            # Anything that is not whole int32 values (processed data) stays
            # complex128. import_batch_snapshots reads both.
            for tone_index, snap in data_dict['results'].items():
                snapshots = np.asarray(snap['snapshots'])
                iq = np.stack([snapshots.real, snapshots.imag], axis=-1)
                if (np.all(iq == np.round(iq))
                        and np.all((iq >= -2**31) & (iq < 2**31))):
                    snapshots = iq.astype(np.int32)
                save_dict[f'snapshots_tone_{tone_index}'] = snapshots
            np.savez(filepath, **save_dict)

        elif file_format == 'npy':
            np.save(filepath, data_dict)

        elif file_format == 'json':
            with open(filepath, 'w') as file:
                json.dump(ReadoutClient._json_ready(data_dict), file, indent=4)

        elif file_format == 'csv':
            tone_indices = np.asarray(data_dict['tone_indices'], dtype=int)
            num_snapshots = int(data_dict['num_snapshots'])
            with open(filepath, mode='w', newline='') as file:
                writer = csv.writer(file)
                if 'date' in data_dict:
                    writer.writerow(['# date', data_dict['date']])
                writer.writerow(['# sample_rate', data_dict.get('sample_rate', '')])
                writer.writerow(['# num_snapshots', num_snapshots])
                len_snapshot = data_dict.get('len_snapshot', '')
                if isinstance(len_snapshot, np.ndarray):
                    len_snapshot = len_snapshot.tolist()
                writer.writerow(['# len_snapshot', len_snapshot])
                writer.writerow(['# tone_indices', tone_indices.tolist()])
                writer.writerow([
                    '# tone_frequencies',
                    np.asarray(data_dict['tone_frequencies']).tolist(),
                ])
                writer.writerow([
                    '# firmware_indices',
                    np.asarray(data_dict['firmware_indices']).tolist(),
                ])
                writer.writerow(['# csv_layout', 'batch_snapshot_columns'])

                header = ['tone_index', 'sample_index']
                for snap_index in range(num_snapshots):
                    header.extend([
                        f'snapshot_{snap_index:04d}_i',
                        f'snapshot_{snap_index:04d}_q',
                    ])
                writer.writerow(header)

                for tone_index in tone_indices:
                    snapshots = data_dict['results'][int(tone_index)]['snapshots']
                    if snapshots.shape[0] != num_snapshots:
                        raise ValueError(
                            "All batch snapshot entries must have "
                            "num_snapshots rows for CSV export.")
                    for sample_index in range(snapshots.shape[1]):
                        row = [int(tone_index), sample_index]
                        for snap_index in range(num_snapshots):
                            value = snapshots[snap_index, sample_index]
                            row.extend([value.real, value.imag])
                        writer.writerow(row)

        else:
            raise ValueError(
                f"Invalid file_format {file_format}. Must be one of "
                "'npz', 'npy', 'json', or 'csv'.")

    @staticmethod
    def import_batch_snapshots(filename):
        """Import batch accumulator snapshots from ``filename`` (written by
        ``export_batch_snapshots``)."""
        if filename.endswith('.npz'):
            with np.load(filename, allow_pickle=True) as npz_data:
                sample_rate = np.asarray(npz_data['sample_rate']).item()
                num_snapshots = int(np.asarray(
                    npz_data['num_snapshots']).item())
                len_snapshot = (
                    np.asarray(npz_data['len_snapshot'])
                    if 'len_snapshot' in npz_data.files else None)
                tone_indices = np.asarray(npz_data['tone_indices'], dtype=int)
                tone_frequencies = np.asarray(
                    npz_data['tone_frequencies']
                    if 'tone_frequencies' in npz_data.files else [])
                firmware_indices = np.asarray(
                    npz_data['firmware_indices']
                    if 'firmware_indices' in npz_data.files else [])
                info = (ReadoutClient._restore_json_value(
                            json.loads(str(npz_data['info_json'])))
                        if 'info_json' in npz_data.files else None)
                date = (str(npz_data['date'])
                        if 'date' in npz_data.files else None)
                results = {}
                for tone_index in tone_indices:
                    tone_index = int(tone_index)
                    snapshots = np.asarray(
                        npz_data[f'snapshots_tone_{tone_index}'])
                    if np.issubdtype(snapshots.dtype, np.integer):
                        snapshots = snapshots[..., 0] + 1j * snapshots[..., 1]
                    snapshots = snapshots.astype(np.complex128)
                    results[tone_index] = {
                        'snapshots': snapshots,
                        'tone_index': tone_index,
                        'sample_rate': sample_rate,
                        'num_snapshots': num_snapshots,
                        'len_snapshot': snapshots.shape[1],
                    }
            data_dict = {
                'results': results,
                'sample_rate': sample_rate,
                'num_snapshots': num_snapshots,
                'tone_indices': tone_indices,
                'tone_frequencies': tone_frequencies,
                'firmware_indices': firmware_indices,
            }
            if info is not None:
                data_dict['info'] = info
            if date is not None:
                data_dict['date'] = date
            if len_snapshot is not None:
                data_dict['len_snapshot'] = (
                    int(len_snapshot.item())
                    if len_snapshot.size == 1 else len_snapshot.astype(int))
            return ReadoutClient._normalise_batch_snapshot_data(data_dict)

        if filename.endswith('.npy'):
            data_dict = np.load(filename, allow_pickle=True).item()
            return ReadoutClient._normalise_batch_snapshot_data(data_dict)

        if filename.endswith('.json'):
            with open(filename, 'r') as file:
                data_dict = ReadoutClient._restore_json_value(json.load(file))
            return ReadoutClient._normalise_batch_snapshot_data(data_dict)

        if filename.endswith('.csv'):
            data_dict, header_lines = ReadoutClient._read_csv_comment_metadata(
                filename)
            data = np.genfromtxt(
                filename, delimiter=',', names=True, skip_header=header_lines)
            data = np.atleast_1d(data)
            snapshot_indices = ReadoutClient._snapshot_csv_indices(
                data.dtype.names)
            if 'tone_indices' in data_dict:
                tone_indices = np.asarray(data_dict['tone_indices'], dtype=int)
            else:
                tone_indices = np.unique(data['tone_index'].astype(int))

            results = {}
            for tone_index in tone_indices:
                mask = data['tone_index'].astype(int) == int(tone_index)
                tone_rows = np.atleast_1d(data[mask])
                order = np.argsort(tone_rows['sample_index'])
                tone_rows = tone_rows[order]
                snapshots = np.vstack([
                    np.atleast_1d(tone_rows[f'snapshot_{index:04d}_i'])
                    + 1j*np.atleast_1d(
                        tone_rows[f'snapshot_{index:04d}_q'])
                    for index in snapshot_indices
                ])
                results[int(tone_index)] = {
                    'snapshots': snapshots,
                    'tone_index': int(tone_index),
                    'sample_rate': data_dict.get('sample_rate', 0.0),
                    'num_snapshots': snapshots.shape[0],
                    'len_snapshot': snapshots.shape[1],
                }

            data_dict['results'] = results
            data_dict['tone_indices'] = tone_indices
            data_dict.setdefault('num_snapshots', len(snapshot_indices))
            data_dict.setdefault('tone_frequencies', [])
            data_dict.setdefault('firmware_indices', [])
            return ReadoutClient._normalise_batch_snapshot_data(data_dict)

        if filename.endswith('.hdf5'):
            raise NotImplementedError("hdf5 format not yet implemented.")
        if filename.endswith('.dirfile'):
            raise NotImplementedError("dirfile format not yet implemented.")
        raise ValueError(f"Invalid file format {filename.split('.')[-1]}")

    import_batch_snapshot = import_batch_snapshots
    export_batch_snapshot = export_batch_snapshots

    @staticmethod
    def _export_batch_snapshots(batch_data, filepath, verbose=True):
        """Compatibility wrapper for the original batch snapshot saver."""
        resolved_path, _ = ReadoutClient._resolve_export_path(
            filepath, None, ('npz', 'npy', 'json', 'csv'), default='npz')
        ReadoutClient.export_batch_snapshots(filepath, batch_data)
        if verbose:
            print(f"Batch snapshots saved to {resolved_path}")

    @staticmethod
    def _plot_batch_snapshots(batch_data):
        """Plot time-domain and power spectrum for each tone in a batch."""
        from souk_readout_tools.plotting import plot_batch_snapshots
        import matplotlib.pyplot as plt
        plot_batch_snapshots(batch_data, format='iq_vs_t',
                             repetitions='mean', psd=True)
        plt.show()

    # -- ADC / DAC snapshots --

    def get_adc_snapshot(self):
        """
        Capture a single ADC snapshot (4096 complex128 samples).

        Returns:
            dict with keys:
                'snapshot': complex128 array of shape (4096,).
                'timestamp': telescope time (FPGA ticks since UNIX epoch) of the
                    first sample of the snapshot (v7.11+), or None if not reported.
                'info': Structured info dict at time of capture.
        """
        response = self.send_request({'request': 'get_adc_snapshot'})
        if response['status'] != 'success':
            raise RuntimeError(f"ADC snapshot failed: {response.get('message')}")
        result = response['result']
        snapshot = np.frombuffer(
            base64.b64decode(result['snapshot']), dtype=np.complex128,
        ).copy()
        info = self.get_info('all')
        return {
            'snapshot': snapshot,
            'timestamp': result.get('timestamp'),
            'info': info,
            'date': time.strftime('%Y-%m-%d %H:%M:%S UTC%z'),
        }

    def get_dac_snapshot(self):
        """
        Capture a single DAC snapshot (4096 complex128 samples per DAC).

        Returns:
            dict with keys:
                'dac0': complex128 array of shape (4096,).
                'dac1': complex128 array of shape (4096,).
                'timestamp': telescope time (FPGA ticks since UNIX epoch) of the
                    first sample of the snapshot (v7.11+), or None if not reported.
                'info': Structured info dict at time of capture.
        """
        response = self.send_request({'request': 'get_dac_snapshot'})
        if response['status'] != 'success':
            raise RuntimeError(f"DAC snapshot failed: {response.get('message')}")
        result = response['result']
        dac0 = np.frombuffer(
            base64.b64decode(result['dac0']), dtype=np.complex128,
        ).copy()
        dac1 = np.frombuffer(
            base64.b64decode(result['dac1']), dtype=np.complex128,
        ).copy()
        info = self.get_info('all')
        return {
            'dac0': dac0,
            'dac1': dac1,
            'timestamp': result.get('timestamp'),
            'info': info,
            'date': time.strftime('%Y-%m-%d %H:%M:%S UTC%z'),
        }

    @staticmethod
    def _recv_exactly(sock, n):
        """Receive exactly ``n`` bytes from a blocking socket, or raise."""
        buf = bytearray(n)
        view = memoryview(buf)
        got = 0
        while got < n:
            k = sock.recv_into(view[got:], n - got)
            if k == 0:
                raise RuntimeError(
                    f"Server closed connection (expected {n} bytes, got {got})")
            got += k
        return bytes(buf)

    def batch_adc_snapshots(self, num_snapshots=10, verbose=False):
        """
        Capture ``num_snapshots`` raw ADC snapshots via the server's fast devmem
        path, streamed over a single TCP connection.

        Returns:
            dict with keys:
                'snapshots': complex128 array (num_snapshots, n_samples).
                'timestamps': uint64 array (num_snapshots,) of per-snapshot
                    telescope times (FPGA ticks since UNIX epoch; v7.11+).
                'num_snapshots': number captured.
        """
        snapshots = None
        timestamps = np.zeros(num_snapshots, dtype=np.uint64)
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
            s.connect((self.request_server_address, self.request_server_port))
            message = {'request': 'batch_adc_snapshots', 'num_snapshots': num_snapshots}
            message_data = json.dumps(message).encode()
            s.sendall(struct.pack('>I', len(message_data)) + message_data)
            t0 = time.time()
            for j in range(num_snapshots):
                tt, datalen = struct.unpack('>QI', self._recv_exactly(s, 12))
                snap = np.frombuffer(self._recv_exactly(s, datalen), dtype=np.complex128)
                if snapshots is None:
                    snapshots = np.zeros((num_snapshots, len(snap)), dtype=np.complex128)
                snapshots[j] = snap
                timestamps[j] = tt
            if verbose:
                dt = time.time() - t0
                print(f"Received {num_snapshots} ADC snapshots in {dt:.3f}s "
                      f"({num_snapshots/dt:.1f}/s)")
        if snapshots is None:
            snapshots = np.zeros((0, 0), dtype=np.complex128)
        return {'snapshots': snapshots, 'timestamps': timestamps,
                'num_snapshots': num_snapshots}

    def batch_dac_snapshots(self, num_snapshots=10, verbose=False):
        """
        Capture ``num_snapshots`` raw DAC snapshots (dac0 + dac1) via the
        server's fast devmem path, streamed over a single TCP connection.

        Returns:
            dict with keys:
                'dac0': complex128 array (num_snapshots, n_samples).
                'dac1': complex128 array (num_snapshots, n_samples).
                'timestamps': uint64 array (num_snapshots,) of per-snapshot
                    telescope times (FPGA ticks since UNIX epoch; v7.11+).
                'num_snapshots': number captured.
        """
        dac0_all = None
        dac1_all = None
        timestamps = np.zeros(num_snapshots, dtype=np.uint64)
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
            s.connect((self.request_server_address, self.request_server_port))
            message = {'request': 'batch_dac_snapshots', 'num_snapshots': num_snapshots}
            message_data = json.dumps(message).encode()
            s.sendall(struct.pack('>I', len(message_data)) + message_data)
            t0 = time.time()
            for j in range(num_snapshots):
                tt, len0, len1 = struct.unpack('>QII', self._recv_exactly(s, 16))
                d0 = np.frombuffer(self._recv_exactly(s, len0), dtype=np.complex128)
                d1 = np.frombuffer(self._recv_exactly(s, len1), dtype=np.complex128)
                if dac0_all is None:
                    dac0_all = np.zeros((num_snapshots, len(d0)), dtype=np.complex128)
                    dac1_all = np.zeros((num_snapshots, len(d1)), dtype=np.complex128)
                dac0_all[j] = d0
                dac1_all[j] = d1
                timestamps[j] = tt
            if verbose:
                dt = time.time() - t0
                print(f"Received {num_snapshots} DAC snapshots in {dt:.3f}s "
                      f"({num_snapshots/dt:.1f}/s)")
        if dac0_all is None:
            dac0_all = np.zeros((0, 0), dtype=np.complex128)
            dac1_all = np.zeros((0, 0), dtype=np.complex128)
        return {'dac0': dac0_all, 'dac1': dac1_all, 'timestamps': timestamps,
                'num_snapshots': num_snapshots}

    @staticmethod
    def parse_adc_snapshot(snapshot_data):
        """
        Parse raw ADC snapshot data into a results dictionary.

        Args:
            snapshot_data: dict from get_adc_snapshot().

        Returns:
            dict with 'adc_i', 'adc_q', 'adc_amplitude', 'adc_phase',
                 'length', and metadata.
        """
        snapshot = snapshot_data['snapshot']
        return {
            'date': snapshot_data.get('date', ''),
            'timestamp': snapshot_data.get('timestamp'),
            'info': snapshot_data.get('info', {}),
            'length': len(snapshot),
            'adc_i': snapshot.real,
            'adc_q': snapshot.imag,
            'adc_amplitude': np.abs(snapshot),
            'adc_phase': np.angle(snapshot),
        }

    @staticmethod
    def parse_dac_snapshot(snapshot_data):
        """
        Parse raw DAC snapshot data into a results dictionary.

        Args:
            snapshot_data: dict from get_dac_snapshot().

        Returns:
            dict with 'dac0_i', 'dac0_q', 'dac1_i', 'dac1_q', amplitudes,
                 phases, 'length', and metadata.
        """
        dac0 = snapshot_data['dac0']
        dac1 = snapshot_data['dac1']
        return {
            'date': snapshot_data.get('date', ''),
            'timestamp': snapshot_data.get('timestamp'),
            'info': snapshot_data.get('info', {}),
            'length': len(dac0),
            'dac0_i': dac0.real,
            'dac0_q': dac0.imag,
            'dac0_amplitude': np.abs(dac0),
            'dac0_phase': np.angle(dac0),
            'dac1_i': dac1.real,
            'dac1_q': dac1.imag,
            'dac1_amplitude': np.abs(dac1),
            'dac1_phase': np.angle(dac1),
        }

    @staticmethod
    def export_adc_snapshot(filename, snapshot_data, file_format=None):
        """
        Export ADC snapshot data to file.

        Args:
            filename: Output file path. If it has a recognised extension
                      (.npy, .json), the format is inferred from it.
            snapshot_data: dict from get_adc_snapshot() or parse_adc_snapshot().
            file_format: If given, appended as extension to filename.
                         Otherwise inferred from filename, defaulting to 'npy'.
        """
        filepath, file_format = ReadoutClient._resolve_export_path(
            filename, file_format, ('npy', 'json'), default='npy')

        if 'adc_i' not in snapshot_data:
            data_dict = ReadoutClient.parse_adc_snapshot(snapshot_data)
        else:
            data_dict = snapshot_data

        dirpath = os.path.dirname(filepath)
        if dirpath and not os.path.exists(dirpath):
            os.makedirs(dirpath)

        if file_format == 'npy':
            np.save(filepath, data_dict)
        elif file_format == 'json':
            json_dict = {}
            for key, value in data_dict.items():
                if isinstance(value, np.ndarray):
                    json_dict[key] = value.tolist()
                elif isinstance(value, dict):
                    json_dict[key] = {
                        k: v.tolist() if isinstance(v, np.ndarray) else v
                        for k, v in value.items()
                    }
                else:
                    json_dict[key] = value
            with open(filepath, 'w') as f:
                json.dump(json_dict, f, indent=4)
        else:
            raise ValueError(f"Unsupported file_format '{file_format}'. Use 'npy' or 'json'.")

    @staticmethod
    def export_dac_snapshot(filename, snapshot_data, file_format=None):
        """
        Export DAC snapshot data to file.

        Args:
            filename: Output file path. If it has a recognised extension
                      (.npy, .json), the format is inferred from it.
            snapshot_data: dict from get_dac_snapshot() or parse_dac_snapshot().
            file_format: If given, appended as extension to filename.
                         Otherwise inferred from filename, defaulting to 'npy'.
        """
        filepath, file_format = ReadoutClient._resolve_export_path(
            filename, file_format, ('npy', 'json'), default='npy')

        if 'dac0_i' not in snapshot_data:
            data_dict = ReadoutClient.parse_dac_snapshot(snapshot_data)
        else:
            data_dict = snapshot_data

        dirpath = os.path.dirname(filepath)
        if dirpath and not os.path.exists(dirpath):
            os.makedirs(dirpath)

        if file_format == 'npy':
            np.save(filepath, data_dict)
        elif file_format == 'json':
            json_dict = {}
            for key, value in data_dict.items():
                if isinstance(value, np.ndarray):
                    json_dict[key] = value.tolist()
                elif isinstance(value, dict):
                    json_dict[key] = {
                        k: v.tolist() if isinstance(v, np.ndarray) else v
                        for k, v in value.items()
                    }
                else:
                    json_dict[key] = value
            with open(filepath, 'w') as f:
                json.dump(json_dict, f, indent=4)
        else:
            raise ValueError(f"Unsupported file_format '{file_format}'. Use 'npy' or 'json'.")

    @staticmethod
    def sweep_spans(n_tones, calibration=None, linewidths=10, fallback_hz=300e3):
        """Per-tone sweep spans of ``linewidths`` x each tone's fitted linewidth.

        Parameters
        ----------
        n_tones : int
            Number of tones (length of the returned array).
        calibration : dict, str, os.PathLike or None, optional
            A calibration record (``resonator.calibration_record``), or the
            path of a ``cal.npz`` (``resonator.save_calibrations``). A path
            that does not exist yet (the first session) is treated as None.
        linewidths : float, optional
            Span in linewidths (default 10).
        fallback_hz : float, optional
            Span for every tone when there is no calibration (default 300 kHz).

        Returns
        -------
        numpy.ndarray
            Spans (Hz). Tones the calibration does not cover (blind tones,
            failed fits) get ``linewidths`` x the median fitted linewidth.
        """
        from souk_readout_tools import resonator
        if isinstance(calibration, (str, os.PathLike)):
            if os.path.exists(calibration):
                calibration = resonator.load_calibration_record(calibration)[0]
            else:
                print(f"No calibration at {calibration}; spans are {fallback_hz / 1e3:g} kHz")
                calibration = None
        spans = np.full(int(n_tones), float(fallback_hz))
        if calibration is None or not len(calibration['tone_indices']):
            return spans
        widths = dict(zip(calibration['tone_indices'], calibration['linewidth_hz']))
        spans[:] = linewidths * np.nanmedian(list(widths.values()))
        for tone, width in widths.items():
            if 0 <= tone < len(spans) and np.isfinite(width):
                spans[tone] = linewidths * width
        return spans

    def perform_sweep(self, centers, spans, points, samples_per_point,
                      direction='up', phases=None, refresh_adc_cal=True,
                      adc_cal_settle_time=2.0, wait=False, autosync=False,
                      setup_sync=True, mrst=False, setup_mrst=False,
                      compensate_rx_ticks=0, settle_accumulations=4,
                      chanmap_settle_accumulations=4, clip_spans=True,
                      compensate_filterbank=None, snap=None):
        """
        Perform a frequency sweep.

        ADC calibration is always frozen before sweeping and left frozen
        afterwards. By default the calibration is refreshed first (unfreeze,
        settle, freeze) so it adapts to the current tone configuration.

        Args:
            centers: Center frequencies for sweep tones.
            spans: Sweep span(s).
            points: Number of sweep points.
            samples_per_point: Number of samples per sweep point.
            direction: Sweep direction, 'up' or 'down'. Default 'up'.
            phases: Tone phases. If None, warns about zero phases.
            refresh_adc_cal (bool): If True (default), refresh ADC calibration
                before sweeping (unfreeze, settle, freeze). If False, skip
                the refresh but still ensure the calibration is frozen.
            adc_cal_settle_time (float): Seconds to wait for ADC calibration
                to settle. Default 2.0.
            settle_accumulations (int): Number of accumulations to discard after
                each sweep point buffer switch before recording samples. Default
                2 preserves the previous server behavior; use 0 to disable.
            chanmap_settle_accumulations (int): Number of accumulations to wait
                after a PSB/PFB channel-map update and before switching the
                mixer control buffer. Default 0 preserves previous behavior.
            wait (bool): If True, print the dispatch response, then block until
                the sweep completes and return the final completion response.
                Default False.
            autosync (bool): If True, trigger a firmware sync (default False now under v7.10) when
                tone frequencies are applied before/during/after the sweep
                (the per-step sync after each buffer flip).
            setup_sync (bool): If True (default), pulse one firmware sync at the
                start of the sweep to establish the TX/RX phase reference before
                stepping. Independent of ``autosync``: with
                ``setup_sync=True, autosync=False`` the LO is aligned once and
                rides continuous accumulation across the per-step buffer flips.
            mrst (bool): Whether the per-step (``autosync``) sync also pulses
                master-reset (v7.10; default False). ``setup_mrst`` (default
                False) is the same knob for the start-of-sweep ``setup_sync``.
            compensate_rx_ticks (int): If non-zero, add a per-tone RX phase
                offset to cancel the RX-vs-TX path delay (in 307.2 MHz clock
                ticks) seen when retuning without a per-step sync (autosync=
                False). Pass 14336 (the measured ~46.67 us delay) to enable.
            clip_spans (bool): If True (default), shrink spans so that
                neighbouring sweep segments do not overlap (see
                ``clip_overlapping_spans``). Only alters spans when overlaps
                are present.
            compensate_filterbank (bool or None): Per-request override of the
                filterbank rolloff compensation for this sweep. ``None``
                (default) follows the server config
                (``filterbank_compensation``, default on); ``False`` disables
                it for this sweep (raw channel response, no readout_correction
                shipped with the results); ``True`` forces it on.
            snap (bool or None): Put every sweep point on the
                accumulation-rate grid: centres snapped, each tone's step
                rounded to whole grid steps (at least one), so spans change
                a little and steps under a grid step widen. ``None``
                (default) follows the server config
                (``snap_sweeps_to_acc_grid``, default off). See
                ``doc/tone_frequency_snapping.md``.
        """
        centers=np.atleast_1d(centers)
        spans=np.atleast_1d(spans)
        _check_center_separation(centers)
        if clip_spans:
            spans = clip_overlapping_spans(centers, spans)

        #need to check the tones can be set otherwise the sweep task in the server will fail silently
        response = self.set_tone_frequencies(
            centers, autosync=autosync, mrst=mrst,
            compensate_rx_ticks=compensate_rx_ticks)
        if response['status'] != 'success':
            print(f"Error setting tone frequencies: {response['message']}")
            return response

        if phases is not None:
            self.set_tone_phases(np.atleast_1d(phases), autosync=autosync, mrst=mrst)
        else:
            self._warn_zero_phases()

        message = {
            'request': 'sweep',
            'centers': centers.tolist(),
            'spans': spans.tolist(),
            'points': points,
            'samples_per_point': samples_per_point,
            'direction': direction,
            'refresh_adc_cal': refresh_adc_cal,
            'adc_cal_settle_time': adc_cal_settle_time,
            'autosync': bool(autosync),
            'setup_sync': bool(setup_sync),
            'mrst': bool(mrst),
            'setup_mrst': bool(setup_mrst),
            'compensate_rx_ticks': int(compensate_rx_ticks),
            'settle_accumulations': int(settle_accumulations),
            'chanmap_settle_accumulations': int(chanmap_settle_accumulations),
        }
        if compensate_filterbank is not None:
            message['compensate_filterbank'] = bool(compensate_filterbank)
        if snap is not None:
            message['snap'] = bool(snap)
        response = self.send_request(message)
        if wait:
            print(response)
            if response.get('status') == 'success':
                return self.wait_for_sweep(completion_message='Sweep complete')
        return response

    def perform_retune(self, centers, spans, points, samples_per_point,
                       direction='up', method='max_gradient',
                       freq_offsets=None, phases=None, refresh_adc_cal=True,
                       adc_cal_settle_time=2.0, wait=False, autosync=False,
                       setup_sync=True, mrst=False, setup_mrst=False,
                       compensate_rx_ticks=0, settle_accumulations=4,
                       chanmap_settle_accumulations=4, clip_spans=True,
                       compensate_filterbank=None, snap=None, optimise_phases=False):
        """
        Perform a retune sweep to find optimal tone frequencies.

        ADC calibration is always frozen before sweeping and left frozen
        afterwards. By default the calibration is refreshed first.

        Args:
            centers: Center frequencies for sweep tones.
            spans: Sweep span(s).
            points: Number of sweep points.
            samples_per_point: Number of samples per sweep point.
            direction: Sweep direction, 'up' or 'down'. Default 'up'.
            method: Retune method, 'max_gradient', 'min_mag', or 'max_dphidf'. Default 'max_gradient'.
            freq_offsets: Frequency offsets for noise estimation. Default None (zeros).
            phases: Tone phases. If None, warns about zero phases.
            refresh_adc_cal (bool): If True (default), refresh ADC calibration
                before sweeping. If False, skip refresh but still ensure frozen.
            adc_cal_settle_time (float): Seconds to wait for ADC calibration
                to settle. Default 2.0.
            settle_accumulations (int): Number of accumulations to discard after
                each sweep point buffer switch before recording samples. Default
                2 preserves the previous server behavior; use 0 to disable.
            chanmap_settle_accumulations (int): Number of accumulations to wait
                after a PSB/PFB channel-map update and before switching the
                mixer control buffer. Default 0 preserves previous behavior.
            wait (bool): If True, print the dispatch response, then block until
                the retune completes and return the final completion response.
                Default False.
            autosync (bool): If True, trigger a firmware sync (default False now under v7.10) when
                tone frequencies are applied before/during/after retune
                (the per-step sync after each buffer flip).
            setup_sync (bool): If True (default), pulse one firmware sync at the
                start of the underlying sweep to establish the TX/RX phase
                reference. Independent of ``autosync``.
            mrst (bool): Whether the per-step (``autosync``) sync also pulses
                master-reset (v7.10; default False). ``setup_mrst`` (default
                False) is the same knob for the start-of-sweep ``setup_sync``.
            compensate_rx_ticks (int): If non-zero, add a per-tone RX phase
                offset to cancel the RX-vs-TX path delay (in 307.2 MHz clock
                ticks) seen when retuning without a per-step sync (autosync=
                False). Pass 14336 (the measured ~46.67 us delay) to enable.
            clip_spans (bool): If True (default), shrink spans so that
                neighbouring sweep segments do not overlap (see
                ``clip_overlapping_spans``). Only alters spans when overlaps
                are present.
            compensate_filterbank (bool or None): Per-request override of the
                filterbank rolloff compensation for the underlying sweep.
                ``None`` (default) follows the server config; ``False``
                disables it for this retune; ``True`` forces it on.
            snap (bool or None): Snap the underlying sweep's points to the
                accumulation-rate grid, as in ``perform_sweep``. ``None``
                (default) follows the server config.
            optimise_phases (bool): If True, switch to optimised phases once
                the retune has set the tones (``generate_optimised_phases``,
                ~4 s, written with a sync). Needs ``wait=True``. Default False.
        """
        if optimise_phases and not wait:
            raise ValueError('optimise_phases needs wait=True: the phases are '
                             'optimised once the retune has set the tones')
        centers=np.atleast_1d(centers)
        spans=np.atleast_1d(spans)
        _check_center_separation(centers)
        if clip_spans:
            spans = clip_overlapping_spans(centers, spans)

        #need to check the tones can be set otherwise the sweep task in the server will fail silently
        response = self.set_tone_frequencies(
            centers, autosync=autosync, mrst=mrst,
            compensate_rx_ticks=compensate_rx_ticks)
        if response['status'] != 'success':
            print(f"Error setting tone frequencies: {response['message']}")
            return response

        if phases is not None:
            self.set_tone_phases(np.atleast_1d(phases), autosync=autosync, mrst=mrst)
        else:
            self._warn_zero_phases()

        #handle freq_offsets, if None, all zeros, if scalar, make array of that value, if array, ensure correct length
        if freq_offsets is None:
            freq_offsets = np.zeros_like(centers)
        elif np.isscalar(freq_offsets):
            freq_offsets = np.full_like(centers, freq_offsets)
        else:
            freq_offsets = np.atleast_1d(freq_offsets)
        if freq_offsets.shape != centers.shape:
            raise ValueError("freq_offsets must be None, a scalar, or have the same shape as centers")

        assert method in ['max_gradient','min_mag','max_dphidf'], "method must be 'max_gradient', 'min_mag', or 'max_dphidf'"

        #warn if freq_offsets are much larger than half of the spans
        if np.any(np.abs(freq_offsets) > spans / 2):
            print("Info: some freq_offsets are larger than half of the spans."
                  "Noise calculations may end up missing a corresponding sweep point.")

        message = {
            'request': 'retune',
            'centers': centers.tolist(),
            'spans': spans.tolist(),
            'points': points,
            'samples_per_point': samples_per_point,
            'direction': direction,
            'method': method,
            'freq_offsets': freq_offsets.tolist(),
            'refresh_adc_cal': refresh_adc_cal,
            'adc_cal_settle_time': adc_cal_settle_time,
            'autosync': bool(autosync),
            'setup_sync': bool(setup_sync),
            'mrst': bool(mrst),
            'setup_mrst': bool(setup_mrst),
            'compensate_rx_ticks': int(compensate_rx_ticks),
            'settle_accumulations': int(settle_accumulations),
            'chanmap_settle_accumulations': int(chanmap_settle_accumulations),
        }
        if compensate_filterbank is not None:
            message['compensate_filterbank'] = bool(compensate_filterbank)
        if snap is not None:
            message['snap'] = bool(snap)
        response = self.send_request(message)
        if wait:
            print(response)
            if response.get('status') == 'success':
                response = self.wait_for_sweep(completion_message='Retune complete')
                if optimise_phases:
                    self._apply_optimised_phases(response)
        return response

    def get_sweep_progress(self):
        """Return current sweep progress as a float from 0.0 to 1.0."""
        message = {'request': 'get_sweep_progress'}
        response = self.send_request(message)
        if response['status'] == 'success':
            return response['progress']
        else:
            print(f"Error getting sweep progress: {response['message']}")
            return response

    def wait_for_sweep(self, poll_interval=1.0, progress_bar=True, completion_message='Sweep complete'):
        """
        Block until the current sweep completes, optionally displaying progress.

        Args:
            poll_interval (float): Seconds between progress polls. Default 1.0.
            progress_bar (bool): If True, display an ASCII progress bar. If False,
                                 print a plain numeric progress line. Default True.
            completion_message (str): Message returned in the final success
                response once progress reaches 100%. Default 'Sweep complete'.
        """
        import sys
        bar_width = 40
        printed_progress = False
        while True:
            response = self.send_request({'request': 'get_sweep_progress'})
            if not isinstance(response, dict):
                response = {'status': 'error', 'message': 'No response getting sweep progress'}
            if response.get('status') != 'success':
                print(f"Error getting sweep progress: {response.get('message', 'unknown error')}")
                if printed_progress:
                    sys.stdout.write('\n')
                    sys.stdout.flush()
                return response
            progress = response['progress']
            pct = float(progress)
            if progress_bar:
                filled = int(bar_width * pct)
                bar = '#' * filled + '-' * (bar_width - filled)
                sys.stdout.write(f'\rSweep progress: [{bar}] {pct*100:5.1f}%')
                sys.stdout.flush()
            else:
                sys.stdout.write(f'\rSweep progress: {pct*100:5.1f}%')
                sys.stdout.flush()
            printed_progress = True
            final_state = response.get('state')
            if pct >= 1.0 or final_state in ('idle', 'cancelled', 'error'):
                sys.stdout.write('\n')
                sys.stdout.flush()
                final_status = 'error' if final_state in ('cancelled', 'error') else 'success'
                final_message = response.get('message') or completion_message
                return {'status': final_status, 'message': final_message}
            time.sleep(poll_interval)

    def get_sweep_data(self):
        """Fetch the latest averaged sweep data from the server."""
        message = {'request': 'get_sweep_data'}
        response = self.send_request(message)
        if not isinstance(response, dict):
            raise RuntimeError("Error getting sweep_data: no response from server")
        if response.get('status') == 'success':
            sweep_data = response['data']
            return sweep_data
        raise RuntimeError(
            f"Error getting sweep_data: {response.get('message', 'unknown error')}")

    def get_sweep_raw_samples(self):
        """Fetch unaveraged per-sample sweep data as a complex array."""
        message = {'request': 'get_sweep_raw_samples'}
        response = self.send_request(message)
        if response['status'] == 'success':
            sweep_data = response['data']
            # return np.array(sweep_data['data_i'])+1j*np.array(sweep_data['data_q'])
            samples,points,tones = sweep_data['samples'],sweep_data['points'],sweep_data['tones']
            data_i_bytes = base64.b64decode(sweep_data['data_i'])
            data_q_bytes = base64.b64decode(sweep_data['data_q'])
            data_i = np.frombuffer(data_i_bytes, dtype='float64').reshape((samples,points,tones)).copy()
            data_q = np.frombuffer(data_q_bytes, dtype='float64').reshape((samples,points,tones)).copy()
            return data_i+1j*data_q
        else:
            print(f"Error getting sweep_data: {response['message']}")
            return response

    def get_sweep_txt(self):
        """Fetch the server's plain-text representation of the latest sweep."""
        message = {'request': 'get_sweep_txt'}
        response = self.send_request(message)
        if response['status'] == 'success':
            sweep_txt = response['data']
            return sweep_txt
        else:
            print(f"Error getting sweep_data: {response['message']}")
            return response

    def parse_sweep_data(self, sweep_data, apply_phase_correction=False,
                         apply_readout_correction=True):
        """
        Parse raw sweep data from the server into numpy arrays.

        Args:
            sweep_data: Raw sweep data dictionary from get_sweep_data()
            apply_phase_correction (bool): Correct for phase jumps at filterbank channel
                                           edges. Default is False. DEPRECATED: This
                                           correction is no longer needed following
                                           firmware fixes and will be removed in a
                                           future version.
            apply_readout_correction (bool): Apply the filterbank compensation's
                                           software readout-flattening factors
                                           (per point, per tone; shipped with the
                                           sweep when compensation was on) to the
                                           sweep I/Q and errors. The RX scale
                                           word is inert in current firmware, so
                                           this half cannot land in hardware.
                                           Default is True; the output carries
                                           'readout_correction_applied'. Pass
                                           False for the raw readout values.

        Returns:
            dict: Parsed sweep data with 'sweep_f', 'sweep_i', 'sweep_q', 'sweep_ei',
                  'sweep_eq' arrays and metadata.
        """
        if not isinstance(sweep_data, dict):
            raise TypeError("sweep_data must be a dictionary returned by get_sweep_data().")

        if sweep_data.get('status') == 'error':
            raise RuntimeError(
                f"Error getting sweep_data: {sweep_data.get('message', 'unknown error')}")
        if sweep_data.get('status') == 'success' and 'data' in sweep_data:
            sweep_data = sweep_data['data']

        required_keys = (
            'info', 'date', 'num_tones', 'num_points', 'samples_per_point',
            'sweep')
        missing_keys = [key for key in required_keys if key not in sweep_data]
        if missing_keys:
            raise ValueError(
                "Invalid sweep data: missing "
                + ", ".join(repr(key) for key in missing_keys))

        info = sweep_data['info']
        date = sweep_data['date']
        num_tones = int(sweep_data['num_tones'])
        num_points = int(sweep_data['num_points'])
        samples_per_point = int(sweep_data['samples_per_point'])
        
        sweep_f_bytes = base64.b64decode(sweep_data['sweep']['f'])
        sweep_z_bytes = base64.b64decode(sweep_data['sweep']['z'])
        sweep_e_bytes = base64.b64decode(sweep_data['sweep']['e'])
        sweep_f = np.frombuffer(sweep_f_bytes, dtype='f8').reshape((num_points, num_tones)).copy()
        sweep_z = np.frombuffer(sweep_z_bytes, dtype='complex128').reshape((num_points, num_tones)).copy()
        sweep_e = np.frombuffer(sweep_e_bytes, dtype='complex128').reshape((num_points, num_tones)).copy()
        if 'tt' in sweep_data['sweep']:
            sweep_tt_bytes = base64.b64decode(sweep_data['sweep']['tt'])
            sweep_tt = np.frombuffer(sweep_tt_bytes, dtype='u8').copy()
        else:
            sweep_tt = np.zeros(num_points, dtype=np.uint64)

        # Software readout flattening (filterbank compensation, RX half): the
        # server ships per-(point, tone) linear factors alongside the sweep
        # when compensation was on; applying them removes the residual
        # filterbank scalloping the inert hardware RX scale word cannot.
        readout_correction_applied = False
        readout_correction = None
        if sweep_data['sweep'].get('readout_correction'):
            rc_bytes = base64.b64decode(sweep_data['sweep']['readout_correction'])
            readout_correction = np.frombuffer(
                rc_bytes, dtype='f8').reshape((num_points, num_tones)).copy()
            if apply_readout_correction:
                sweep_z = sweep_z * readout_correction
                sweep_e = sweep_e * readout_correction
                readout_correction_applied = True

        if apply_phase_correction:
                
                #get bin indexes
                udc = self.config['rf_frontend']['connected']
                lo = self.config['rf_frontend'].get('tx_mixer_lo_frequency_hz', 0.0) if udc else 0.0
                sb = self.config['rf_frontend'].get('tx_mixer_sideband', 1) if udc else 1
                if lo is None:
                    lo = 0.0
                if sb is None:
                    sb = 1

                adcclk = info['fpga']['adc_clk_hz']
                dacclk = adcclk
                dacduc = info['rfdc']['dac_duc_mixer_frequency_hz']
                dacnyq = info['rfdc']['nyquist_zone_dac0']
                txnfft = 8192
                rxnfft = 8192
                bin_freqs = np.fft.fftfreq(txnfft, 1.0/(dacclk))
                sorted_indices = np.argsort(bin_freqs)
                bin_freqs_sorted = bin_freqs[sorted_indices]

                rffreqs = sweep_f
                iffreqs = sb*(rffreqs-lo)
                bbfreqs = iffreqs - dacduc
                bbflat = np.ravel(bbfreqs.swapaxes(0,1))
                idx = np.searchsorted(bin_freqs_sorted, bbflat)
                idx = np.clip(idx, 1, 8192 - 1)
                left = bin_freqs_sorted[idx - 1]
                right = bin_freqs_sorted[idx]
                closer_on_right = (bbflat - left) > (right - bbflat)
                final_indices = sorted_indices[idx - 1 + closer_on_right.astype(int)]
                bbbins = final_indices.reshape(bbfreqs.swapaxes(0,1).shape).swapaxes(0,1)
    
                filterbank_bin_numbers = np.around(bbbins)
                sweep_z[filterbank_bin_numbers%2==1]*=np.exp(1j*np.pi)

        sweep_i = sweep_z.real
        sweep_q = sweep_z.imag
        err_i = sweep_e.real
        err_q = sweep_e.imag

        # sweep_f = np.array([sweep_data['sweep'][f'{i:04d}']['f'] for i in range(num_tones)])
        # sweep_i = np.array([sweep_data['sweep'][f'{i:04d}']['i'] for i in range(num_tones)])
        # sweep_q = np.array([sweep_data['sweep'][f'{i:04d}']['q'] for i in range(num_tones)])
        # err_i = np.array([sweep_data['sweep'][f'{i:04d}']['ei'] for i in range(num_tones)])
        # err_q = np.array([sweep_data['sweep'][f'{i:04d}']['eq'] for i in range(num_tones)])
        # sweep_z = sweep_i + 1j*sweep_q
        # sweep_e = err_i + 1j*err_q
        data_dict = {'date': date,
                        'num_tones': num_tones,
                        'num_points': num_points,
                        'samples_per_point': samples_per_point,
                        'info': info,
                        'sweep_f': sweep_f,
                        'sweep_i': sweep_i,
                        'sweep_q': sweep_q,
                        'sweep_ei': err_i,
                        'sweep_eq': err_q,
                        'telescope_time': sweep_tt,
                        # Factors kept alongside the flag so plotting helpers
                        # can toggle the correction either way after parsing.
                        'readout_correction': readout_correction,
                        'readout_correction_applied': readout_correction_applied
                        }
        # Centers/spans as actually swept (after any client-side span clipping
        # and blind-tone expansion). Absent in sweeps taken before these were
        # recorded server-side.
        if sweep_data.get('centers') is not None:
            data_dict['centers'] = np.asarray(sweep_data['centers'], dtype=float)
        if sweep_data.get('spans') is not None:
            data_dict['spans'] = np.asarray(sweep_data['spans'], dtype=float)
        return data_dict

    @staticmethod
    def export_sweep(filename, sweep_data, file_format=None):
        """Export parsed or raw sweep data to npy, json, or CSV.

        CSV exports use tone-numbered column groups: ``sweep_f_0000`` is
        tone/trace zero, and each data row is one sweep point.  Wideband sweeps
        are stored as a single trace so importing them preserves the
        ``(1, N_total_points)`` shape used by plotting and analysis helpers.

        Parameters
        ----------
        filename : str
            Output path; its extension selects the format when ``file_format``
            is not given.
        sweep_data : dict
            Parsed or raw sweep-data dict to export.
        file_format : {'npy', 'json', 'csv', 'dirfile', 'hdf5'} or None, optional
            Output format; ``None`` (default) infers it from ``filename``
            (falling back to ``'npy'``).
        """
        filepath, file_format = ReadoutClient._resolve_export_path(
            filename, file_format, ('npy', 'json', 'csv', 'dirfile', 'hdf5'), default='npy')

        dirpath = os.path.dirname(filepath)
        if dirpath and not os.path.exists(dirpath):
            os.makedirs(dirpath)

        if 'sweep_eq' not in sweep_data.keys():
            sweep_dict = ReadoutClient.parse_sweep_data(sweep_data)
        else:
            sweep_dict = sweep_data

        if file_format == 'npy':
            np.save(filepath, sweep_dict)

        elif file_format == 'json':
            # Convert numpy arrays to lists for JSON serialization, including nested arrays
            json_data_dict = {}
            for key, value in sweep_dict.items():
                if isinstance(value, dict):
                    json_data_dict[key] = {
                        sub_key: sub_value.tolist() if isinstance(sub_value, np.ndarray) else sub_value
                        for sub_key, sub_value in value.items()
                    }
                elif isinstance(value, np.ndarray):
                    json_data_dict[key] = value.tolist()
                else:
                    json_data_dict[key] = value

            with open(filepath, 'w') as file:
                json.dump(json_data_dict, file, indent=4)

        elif file_format == 'csv':
            sweep_f = np.atleast_2d(np.asarray(sweep_dict['sweep_f']))
            sweep_i = np.atleast_2d(np.asarray(sweep_dict['sweep_i']))
            sweep_q = np.atleast_2d(np.asarray(sweep_dict['sweep_q']))
            sweep_ei = np.atleast_2d(np.asarray(sweep_dict['sweep_ei']))
            sweep_eq = np.atleast_2d(np.asarray(sweep_dict['sweep_eq']))
            if not (sweep_f.shape == sweep_i.shape == sweep_q.shape
                    == sweep_ei.shape == sweep_eq.shape):
                raise ValueError("Sweep arrays must all have the same shape.")

            with open(filepath, mode='w', newline='') as file:
                writer = csv.writer(file)
                writer.writerow(['# date', sweep_dict['date']])
                writer.writerow(['# num_tones', sweep_dict['num_tones']])
                writer.writerow(['# num_points', sweep_dict['num_points']])
                writer.writerow(['# samples_per_point', sweep_dict['samples_per_point']])
                writer.writerow(['# csv_layout', 'tone_columns'])
                if 'wideband_sweep' in sweep_dict:
                    writer.writerow(['# wideband_sweep', sweep_dict['wideband_sweep']])
                ReadoutClient._write_csv_info_metadata(writer, sweep_dict['info'])
                if 'telescope_time' in sweep_dict:
                    writer.writerow(['# telescope_time_per_point'] + [int(t) for t in sweep_dict['telescope_time']])

                if sweep_dict.get('wideband_sweep', False) and sweep_f.shape[0] == 1:
                    sweep_f = sweep_f.T
                    sweep_i = sweep_i.T
                    sweep_q = sweep_q.T
                    sweep_ei = sweep_ei.T
                    sweep_eq = sweep_eq.T

                num_csv_points, num_csv_tones = sweep_f.shape

                header = []
                for tone in range(num_csv_tones):
                    header.extend([f'sweep_f_{tone:04d}', f'sweep_i_{tone:04d}',
                                   f'sweep_q_{tone:04d}', f'err_i_{tone:04d}',
                                   f'err_q_{tone:04d}'])
                writer.writerow(header)
                for point in range(num_csv_points):
                    row = []
                    for tone in range(num_csv_tones):
                        row.extend([
                            f'{sweep_f[point][tone]}',
                            f'{sweep_i[point][tone]}',
                            f'{sweep_q[point][tone]}',
                            f'{sweep_ei[point][tone]}',
                            f'{sweep_eq[point][tone]}'
                        ])
                    writer.writerow(row)

        elif file_format == 'dirfile':
            raise NotImplementedError("dirfile format not yet implemented.")
        elif file_format == 'hdf5':
            raise NotImplementedError("hdf5 format not yet implemented.")
        else:
            raise ValueError(f"Invalid file_format {file_format}. Must be one of 'json', 'npy', 'csv', 'dirfile' or 'hdf5'.")

    @staticmethod
    def import_sweep(filename):
        """Import sweep data from ``filename`` (npy, json, or CSV; format from
        the extension).

        CSV imports accept both the corrected tone-column layout and the legacy
        point-column layout.  New CSVs include a ``csv_layout`` marker; older
        files are inferred from the number of data rows and numbered column
        groups in the header.
        """
        sweep_dict={}
        if filename.endswith('.npy'):
            sweep_dict = np.load(filename,allow_pickle=True).item()

        elif filename.endswith('.json'):
            with open(filename,'r') as file:
                sweep_dict = json.load(file)
                for item in sweep_dict:
                    if isinstance(sweep_dict[item],list):
                        sweep_dict[item] = np.array(sweep_dict[item])
                    if isinstance(sweep_dict[item],dict):
                        for sub_item in sweep_dict[item]:
                            if isinstance(sweep_dict[item][sub_item],list):
                                sweep_dict[item][sub_item] = np.array(sweep_dict[item][sub_item])
                            if isinstance(sweep_dict[item][sub_item],dict):
                                for sub_sub_item in sweep_dict[item][sub_item]:
                                    if isinstance(sweep_dict[item][sub_item][sub_sub_item],list):
                                        sweep_dict[item][sub_item][sub_sub_item] = np.array(sweep_dict[item][sub_item][sub_sub_item])

        elif filename.endswith('.csv'):
            with open(filename, mode='r') as file:
                lines=file.readlines()
                header_lines=0
                for line in lines:
                    if line.startswith('#'):
                        header_lines+=1
                        key = line.split(',')[0].lstrip('# ')
                        value = line[line.find(',')+1:].strip()
                        if value.startswith('"') and value.endswith('"'):
                            value = value[1:-1]
                        try:
                            value = ast.literal_eval(value)
                        except (ValueError, SyntaxError):
                            pass
                        sweep_dict[key] = value

            data = np.genfromtxt(filename, delimiter=',',names=True,skip_header=header_lines)
            field_names = data.dtype.names
            sweep_indices = ReadoutClient._sweep_csv_indices(field_names, 'sweep_f')
            for prefix in ('sweep_i', 'sweep_q', 'err_i', 'err_q'):
                if ReadoutClient._sweep_csv_indices(field_names, prefix) != sweep_indices:
                    raise ValueError(
                        f"Sweep CSV {prefix}_NNNN columns do not match sweep_f_NNNN.")

            first_column = np.atleast_1d(data[f'sweep_f_{sweep_indices[0]:04d}'])
            csv_layout = ReadoutClient._infer_sweep_csv_layout(
                sweep_dict, len(sweep_indices), len(first_column))
            #samples_per_point = sweep_dict['samples_per_point']

            wideband_sweep = sweep_dict.get('wideband_sweep', False)
            sweep_f = ReadoutClient._read_sweep_csv_columns(
                data, sweep_indices, 'sweep_f', csv_layout, wideband_sweep)
            sweep_i = ReadoutClient._read_sweep_csv_columns(
                data, sweep_indices, 'sweep_i', csv_layout, wideband_sweep)
            sweep_q = ReadoutClient._read_sweep_csv_columns(
                data, sweep_indices, 'sweep_q', csv_layout, wideband_sweep)
            err_i = ReadoutClient._read_sweep_csv_columns(
                data, sweep_indices, 'err_i', csv_layout, wideband_sweep)
            err_q = ReadoutClient._read_sweep_csv_columns(
                data, sweep_indices, 'err_q', csv_layout, wideband_sweep)
            sweep_dict['sweep_f'] = sweep_f
            sweep_dict['sweep_i'] = sweep_i
            sweep_dict['sweep_q'] = sweep_q
            sweep_dict['sweep_ei'] = err_i
            sweep_dict['sweep_eq'] = err_q
            sweep_dict['csv_layout'] = csv_layout

        elif filename.endswith('.hdf5'):
            raise NotImplementedError("hdf5 format not yet implemented.")
        elif filename.endswith('.dirfile'):
            raise NotImplementedError("dirfile format not yet implemented.")
        else:
            raise ValueError(f"Invalid file format {filename.split('.')[-1]}")

        return sweep_dict


    def _capture_overvoltage_events(self, metadata):
        """The server's ADC over-voltage events within a capture, or None if unavailable."""
        from souk_readout_tools.stream_file import adc_overvoltage_events_in_capture
        try:
            section = self.get_info('rfdc')
            events = section['adc_overvoltage_events']
        except Exception as e:
            print(f'Could not fetch the ADC over-voltage log ({type(e).__name__}: {e}); '
                  'attach it later with stream_file.add_adc_overvoltage_events')
            return None
        return adc_overvoltage_events_in_capture(
            events, metadata.get('first_frame'), metadata.get('last_frame'))

    def receive_stream(self, num_tones=None, filename=None, print_data=False, info=None,
                       duration=None, subscribe_tone_updates=None,
                       frame_callback=None, stop_event=None, write_to_file=True,
                       overwrite=False, update_callback=None):
        """Receive continuous stream frames, optionally saving and/or consuming them.

        Parameters
        ----------
        num_tones : int or None, optional
            Number of active tones to expect per frame; ``None`` uses the
            first received frame (server info is used until it arrives).
        filename : str or None, optional
            Output basename; defaults to the first unused ``tmp_stream``,
            ``tmp_stream_1``, ``tmp_stream_2``, ... in the cwd, so earlier
            captures are never overwritten.
        print_data : bool, optional
            Print frames as they arrive (default ``False``).
        info : dict or None, optional
            Server info saved with the capture. ``None`` (default) fetches
            ``get_info('all')`` here, before connecting, so the ~0.7 s it holds
            the server's frame producer loses nothing recorded. Pass a snapshot
            taken before ``enable_stream()`` to keep that stall out of the
            stream altogether (``profiling/rate_ladder.py`` does).
        duration : float or None, optional
            Positive, finite capture duration in seconds, measured after the
            stream socket connects and the output file opens. ``None`` waits
            until Ctrl+C or disconnect. Incomplete frames are discarded.

        subscribe_tone_updates : bool or None, optional
            Opt in to SNAPSHOT and TONE_UPDATE frames. Save their JSON payloads
            to ``filename + '.updates.jsonl'``. ``None`` (default) subscribes
            unless the client is a mock: every tracking commit or recentre
            changes the modulation state, and offline demodulation
            (``modulation.demodulate_stream``) and ``parse_stream``'s
            per-revision readout correction need these records to follow it.

        frame_callback : callable or None, optional
            Called synchronously as ``frame_callback(payload, metadata)`` for
            each complete IQ frame. ``payload`` is immutable ``bytes`` without
            the TCP length prefix, and ``metadata`` has the sidecar JSON
            structure. The first frame determines the actual tone count when
            ``num_tones`` is omitted. Callback exceptions propagate to the
            caller. Keep callbacks short so reception can keep up.
        update_callback : callable or None, optional
            Called as ``update_callback(record)`` for each subscribed typed
            SNAPSHOT or TONE_UPDATE. ``record['sample_index']`` is the count
            of IQ frames received before that update.
        stop_event : threading.Event or None, optional
            Setting the event stops reception, including idle or partial
            reads. Reads poll at most every 0.1 seconds; partial frames are
            retained across polling timeouts and discarded only on shutdown.
            The initial socket connection has a one-second timeout in this mode.
        write_to_file : bool, optional
            Save the binary capture and sidecars (default True). False creates
            no files and is useful with ``frame_callback`` for live displays.
        overwrite : bool, optional
            Replace an existing capture at a given ``filename`` (default False,
            which raises ``FileExistsError`` before connecting).

        Returns
        -------
        str or None
            Absolute path to the binary capture, readable with ``parse_stream``.
            Metadata is saved alongside it at ``path + '.json'``. Returns None
            when ``write_to_file=False``.
        """
        if duration is not None:
            duration = float(duration)
            if not np.isfinite(duration) or duration <= 0:
                raise ValueError("duration must be a positive finite number of seconds")
        if frame_callback is not None and not callable(frame_callback):
            raise TypeError("frame_callback must be callable or None")
        if update_callback is not None and not callable(update_callback):
            raise TypeError("update_callback must be callable or None")
        if stop_event is not None and not callable(getattr(stop_event, 'is_set', None)):
            raise TypeError("stop_event must provide an is_set() method")
        if num_tones is not None and (
                isinstance(num_tones, (bool, np.bool_))
                or not isinstance(num_tones, (int, np.integer))
                or not 0 <= num_tones <= 2048):
            raise ValueError("num_tones must be an integer between 0 and 2048")
        if subscribe_tone_updates is None:
            subscribe_tone_updates = not self.mock
        if self.mock and subscribe_tone_updates:
            raise NotImplementedError("Mock binary capture does not generate tone updates")
        if self.mock:
            return self._mock_server.receive_stream(
                num_tones, filename, print_data, duration=duration, info=info,
                frame_callback=frame_callback, stop_event=stop_event,
                write_to_file=write_to_file, overwrite=overwrite)

        if write_to_file:
            # Before get_info('all') and connecting, so a clash costs nothing.
            filename = _stream_output_filename(filename, overwrite)

        if info is None:
            info = self.get_info('all')

        # Determine num_tones from info (server sends only active tones)
        tone_indices = info.get('tones', {}).get('firmware_indices')
        expected_num_tones = num_tones
        if num_tones is None:
            num_tones = len(tone_indices) if tone_indices is not None else 2048
        num_tones = int(num_tones)

        max_frame_bytes = 2048*2*4 + 10*4
        data = bytearray(max_frame_bytes)
        view = memoryview(data)

        metadata = {}
        metadata['date'] = time.strftime('%Y-%m-%d %H:%M:%S UTC%z')
        metadata['num_tones'] = num_tones
        metadata['sample_rate'] = self.get_sample_rate()
        metadata['format'] = '<i4'
        metadata['index_err'] = 2*num_tones-1+10
        metadata['index_cnt'] = 2*num_tones-1+9
        metadata['index_tt_lsb'] = 2*num_tones-1+8
        metadata['index_tt_msb'] = 2*num_tones-1+7
        metadata['index_flag_5'] = 2*num_tones-1+6
        metadata['index_flag_4'] = 2*num_tones-1+5
        metadata['index_flag_3'] = 2*num_tones-1+4
        metadata['index_flag_2'] = 2*num_tones-1+3
        metadata['index_flag_1'] = 2*num_tones-1+2
        metadata['index_flag_0'] = 2*num_tones-1+1
        metadata['ordering'] = 'I_tone0_sample_0, Q_tone0_sample0, I_tone1_sample0, Q_tone1_sample0,..flags, tt_msb, tt_lsb, cnt, err .'
        metadata['info'] = info
        metadata['tone_updates_subscribed'] = bool(subscribe_tone_updates)
        metadata['host_time_unix'] = time.time()

        if write_to_file:
            os.makedirs(os.path.dirname(filename), exist_ok=True)
            with open(filename+'.json','w') as file:
                json.dump(metadata,file,indent=4)
        else:
            filename = None

        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
            if stop_event is not None:
                if stop_event.is_set() and not write_to_file:
                    return None
                # Bound shutdown while a live worker is connecting. Once
                # connected, read_exact uses shorter cancellation polls.
                s.settimeout(1.0)
            try:
                s.connect((self.stream_server_address, self.stream_server_port))
            except socket.timeout:
                if stop_event is not None and stop_event.is_set() and not write_to_file:
                    return None
                raise
            from contextlib import nullcontext
            with (open(filename, 'wb') if write_to_file else nullcontext(None)) as file, (
                    open(filename + '.updates.jsonl', 'w')
                    if write_to_file and subscribe_tone_updates else nullcontext(None)) as updates_file, (
                    _BackgroundWriter() if write_to_file else nullcontext(None)) as writer:
                if subscribe_tone_updates:
                    s.sendall(b'{"subscribe": ["tone_updates"]}\n')
                if write_to_file:
                    print(f"Writing data to {filename}")
                t0=time.monotonic()
                deadline = None if duration is None else t0 + duration
                count=0
                last_frame = None
                ppid = os.getppid()
                # Apply the remaining deadline to every read, including
                # fragmented TCP headers and stalled partial payloads.
                def read_exact(target):
                    received = 0
                    while received < len(target):
                        if stop_event is not None and stop_event.is_set():
                            raise EOFError()
                        remaining = None
                        if deadline is not None:
                            remaining = deadline - time.monotonic()
                            if remaining <= 0:
                                raise socket.timeout()
                        if stop_event is not None:
                            remaining = min(remaining, 0.1) if remaining is not None else 0.1
                        if remaining is not None:
                            s.settimeout(remaining)
                        try:
                            n = s.recv_into(target[received:])
                        except socket.timeout:
                            if stop_event is None:
                                raise
                            # A polling timeout is not a frame boundary. Keep
                            # the bytes already received and check stop/deadline.
                            continue
                        if n == 0:
                            raise EOFError()
                        received += n

                while True:
                    callback_running = False
                    try:
                        #quit if parent has changed, prevents zombie processes
                        if os.getppid() != ppid:
                            break

                        header = bytearray(4)
                        read_exact(memoryview(header))
                        prefix = struct.unpack('>I', header)[0]
                        frame_type, datalen = prefix >> 24, prefix & 0xFFFFFF
                        if frame_type:
                            payload = bytearray(datalen)
                            read_exact(memoryview(payload))
                            record = {
                                'host_time_unix': time.time(),
                                'sample_index': count,
                                'frame_type': frame_type,
                                'payload': json.loads(payload.decode('utf-8')),
                            }
                            if updates_file is not None:
                                writer.write(updates_file, json.dumps(record) + '\n', flush=True)
                            if update_callback is not None:
                                callback_running = True
                                update_callback(record)
                                callback_running = False
                            continue
                        if datalen == 0:
                            continue
                        if datalen > max_frame_bytes or datalen < 40 or datalen % 8:
                            raise ValueError(f"Invalid stream frame length: {datalen}")
                        read_exact(view[:datalen])

                        frame_num_tones = (datalen - 40) // 8
                        if expected_num_tones is not None and frame_num_tones != expected_num_tones:
                            raise ValueError(
                                f"Stream frame has {frame_num_tones} tones; expected "
                                f"{expected_num_tones}. Restart reception after changing tones.")
                        if count == 0:
                            metadata['first_frame'] = _frame_time_anchor(
                                time.time(), bytes(view[:datalen]))
                            expected_num_tones = frame_num_tones
                            metadata['num_tones'] = frame_num_tones
                            metadata['frame_bytes'] = datalen
                            for index, key in enumerate([
                                    'index_flag_0', 'index_flag_1', 'index_flag_2',
                                    'index_flag_3', 'index_flag_4', 'index_flag_5',
                                    'index_tt_msb', 'index_tt_lsb', 'index_cnt', 'index_err']):
                                metadata[key] = 2 * frame_num_tones + index
                            if write_to_file:
                                with open(filename + '.json', 'w') as metadata_file:
                                    json.dump(metadata, metadata_file, indent=4)

                        # Write entire frame (already only active tones in user order)
                        payload = bytes(view[:datalen])
                        last_frame = (time.time(), payload)
                        if file is not None:
                            writer.write(file, payload)
                        if frame_callback is not None:
                            callback_running = True
                            frame_callback(payload, metadata)
                            callback_running = False
                        count+=1

                        if print_data:
                            tone_data_bytes = datalen - 10*4
                            i = np.frombuffer(data[:tone_data_bytes:], dtype='<i4')[::2]
                            q = np.frombuffer(data[:tone_data_bytes:], dtype='<i4')[1::2]
                            err = np.frombuffer(data[datalen-4:datalen], dtype='<i4')
                            cnt = np.frombuffer(data[datalen-8:datalen-4], dtype='<i4')
                            tt_lsb = int(np.frombuffer(data[datalen-12:datalen-8], dtype='<i4')[0]) & 0xFFFFFFFF
                            tt_msb = int(np.frombuffer(data[datalen-16:datalen-12], dtype='<i4')[0]) & 0xFFFFFFFF
                            tt = (tt_msb << 32) + tt_lsb
                            iq_data=i+1j*q
                            print(f"Received IQ data: err={err} cnt={cnt} tt={tt} {iq_data.tolist()}\r",end='',flush=True)
                    except (socket.timeout, EOFError, KeyboardInterrupt):
                        if callback_running:
                            raise
                        break

                    except Exception as e:
                        if (frame_callback is not None or update_callback is not None
                                or not write_to_file or isinstance(e, ValueError)):
                            raise
                        print(f"Error receiving stream data: {e}")
                        print(traceback.format_exc())
                        break

                t1=time.monotonic()
                print()
                print(f"Received {count} samples in ~{t1-t0} seconds (~{count/(t1-t0)} samples per second)")
                if writer is not None:
                    writer.close()
                    metadata['write_backlog_peak_bytes'] = writer.peak_backlog_bytes
                    print(f"Disk writes lagged the stream by at most "
                          f"{writer.peak_backlog_bytes / 2**20:.1f} MiB")
                    if writer.error is not None:
                        print(f"Error writing stream data: {writer.error!r}")
                if write_to_file and last_frame is not None:
                    # A second host-clock anchor, so the sample rate and the
                    # TT can be checked against the clock over the capture.
                    metadata['last_frame'] = _frame_time_anchor(*last_frame)
                    metadata['last_frame']['sample_index'] = count - 1
                    events = self._capture_overvoltage_events(metadata)
                    if events is not None:
                        metadata['adc_overvoltage_events'] = events
                        trips = sum(event.get('kind') == 'trip' for event in events)
                        if trips:
                            print(bcolors.WARNING + f'ADC over-voltage tripped {trips} time(s) '
                                  'during this capture; see samples["adc_overvoltage"]'
                                  + bcolors.ENDC)
                    with open(filename + '.json', 'w') as metadata_file:
                        json.dump(metadata, metadata_file, indent=4)
        return filename


    def receive_stream_g3(self, num_tones=None, filename=None, print_data=False,
                          kid_stream_id='UNSET', duration=30,
                          subscribe_tone_updates=False):
        '''Receive a data stream and write it to a G3 (spt3g) file.

        Parameters
        ----------
        num_tones : int or None, optional
            Number of active tones to expect; ``None`` infers it from server info.
        filename : str or None, optional
            Output basename; a default is chosen when ``None``.
        print_data : bool, optional
            Print frames as they arrive (default ``False``).
        kid_stream_id : str, optional
            Stream identifier written into the G3 metadata (default ``'UNSET'``).
        duration : float, optional
            Capture duration in seconds (default ``30``).
        subscribe_tone_updates : bool, optional
            Subscribe to the server's typed tone-update stream frames and
            emit a G3 Wiring frame (like the one written at start, with the
            update JSON in ``'status'``) whenever a ``TONE_UPDATE`` arrives
            mid-stream, so tone provenance is recorded in-band in the G3
            file. Default ``False`` (byte path identical to before).
        '''
        _require_g3()
        if self.mock:
            return self._mock_server.receive_stream_g3(
                num_tones=num_tones, filename=filename, print_data=print_data,
                kid_stream_id=kid_stream_id, duration=duration)

        # JL: Presumably this gets updated if something radically changes in this code
        SOSTREAM_VERSION = 1
        # JL: Level 1 data shows this is typically around 400
        num_sample_rows_per_frame = 400
        num_headers = 10

        data = bytearray(2048*2*4 + num_headers*4)
        view = memoryview(data)
        iq_data = None
        if filename is None:
            filename = os.path.join(os.getcwd(), 'tmp_stream.g3')
            print(f"No filename specified, writing to {filename}")
        if not filename.endswith('.g3'):
            filename += '.g3'
        if not os.path.exists(os.path.dirname(os.path.abspath(filename))):
            os.makedirs(os.path.dirname(os.path.abspath(filename)))

        # Set up logging
        pid = os.getpid()
        # Assumes input filename ends in '.g3'
        log_filename = filename[:-3] + '_log_' + str(pid) + '.log'
        logging.basicConfig(filename=log_filename, level=logging.INFO,
                            format='%(asctime)s : %(levelname)s : %(message)s')
        logger = logging.getLogger(__name__)

        info = self.get_info('all')

        tone_indices = info.get('tones', {}).get('firmware_indices')
        if num_tones is None:
            num_tones = len(tone_indices) if tone_indices is not None else 2048

        metadata = {}
        metadata['date'] = time.strftime('%Y-%m-%d %H:%M:%S UTC%z')
        metadata['num_tones'] = num_tones
        metadata['sample_rate'] = self.get_sample_rate()
        metadata['format'] = '<i4'
        metadata['index_err'] = 2*num_tones-1+10
        metadata['index_cnt'] = 2*num_tones-1+9
        metadata['index_tt_lsb'] = 2*num_tones-1+8
        metadata['index_tt_msb'] = 2*num_tones-1+7
        metadata['index_flag_5'] = 2*num_tones-1+6
        metadata['index_flag_4'] = 2*num_tones-1+5
        metadata['index_flag_3'] = 2*num_tones-1+4
        metadata['index_flag_2'] = 2*num_tones-1+3
        metadata['index_flag_1'] = 2*num_tones-1+2
        metadata['index_flag_0'] = 2*num_tones-1+1
        metadata['ordering'] = 'I_tone0_sample_0, Q_tone0_sample0, I_tone1_sample0, Q_tone1_sample0,..flags, tt_msb, tt_lsb, cnt, err .'
        metadata['info'] = info

        # JL setting similar to Smurf at the the moment - some of our primary names won't exist.
        primary_names = [
            'UnixTime', 'FluxRampIncrement', 'FluxRampOffset', 'Counter0',
            'Counter1', 'Counter2', 'AveragingResetBits', 'FrameCounter',
            'TESRelaySetting']
        primary_idxs = {name: idx for idx, name in enumerate(primary_names)}

        # JL Indexing below strips the assumed .g3 extension from the supplied filename and replaces it with .json
        # pdb.set_trace()
        with open(filename[:-3]+'.json', 'w') as file:
            json.dump(metadata, file, indent=4)

        logger.info('Wrote JSON header to '+filename[:-3]+'.json')
        logger.info('Preparing to receive TCP/IP data from : '+ self.stream_server_address +':'+ str(self.stream_server_port))
        logger.info(f'Will stream for duration {duration}')

        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
            s.connect((self.stream_server_address, self.stream_server_port))
            if subscribe_tone_updates:
                s.sendall(json.dumps({'subscribe': ['tone_updates']}).encode()
                          + b'\n')

            with spt3g.core.G3Writer(filename=filename) as writer:
                logger.info(f"Writing data to {filename}")
                print(f"Writing data to {filename}")
                t0 = time.time()
                frame_count = 0 # Counter for total number of frames (each of  length num_sample_rows_per_frame) written/
                count = 0    # counter for total number of packets (data rows) received.
                row_frame_count = 0 # Counter for number of packets received within the frame so far.
                ppid = os.getppid()

                key_interupt = False
                general_exception = False

                # First write out an observation frame
                # JL: TO DO
                # increment frame count
                fr = spt3g.core.G3Frame(spt3g.core.G3FrameType.Observation)
                t0 = time.time()
                session_id = int(t0) # Unix start time in whole seconds
                fr['frame_num'] = frame_count
                fr['session_id'] = session_id
                fr['sostream_id'] = kid_stream_id
                fr['sostream_version'] = SOSTREAM_VERSION
                fr['stream_placement'] = 'start'
                fr['time'] = spt3g.core.G3Time(t0 * spt3g.core.G3Units.s)
                writer(fr)
                frame_count += 1
                #################################################
                # Then write out a  write out a Wiring Frame
                fr = spt3g.core.G3Frame(spt3g.core.G3FrameType.Wiring)
                t0 = time.time()
                fr['frame_num'] = frame_count
                fr['session_id'] = session_id
                fr['sostream_id'] = kid_stream_id
                fr['sostream_version'] = SOSTREAM_VERSION
                fr['time'] = spt3g.core.G3Time(t0 * spt3g.core.G3Units.s)
                fr['dump'] = True
                # Persistent bug here with the yaml string being truncated.
                '''
                yaml_dump_string =  yaml.dump(metadata)
                logger.info('###################################')
                logger.info(str(type(metadata)))
                logger.info('###################################')
                logger.info(yaml_dump_string)
                logger.info('###################################')
                logger.info(str(metadata))
                logger.info('###################################')
                logger.info(json.dumps(metadata).encode())
                logger.info('###################################')
                logger.info('###################################')
                logger.info(len(yaml_dump_string))
                logger.info('###################################')
                logger.info(len(str(metadata)))
                logger.info('###################################')
                logger.info(len(json.dumps(metadata).encode()))
                logger.info('###################################')
                logger.info('###################################')
                logger.info(yaml_dump_string[-50:])
                logger.info('###################################')
                logger.info(str(metadata)[-50:])
                logger.info('###################################')
                logger.info(json.dumps(metadata).encode()[-50:])
                fr['status'] = yaml_dump_string
                '''
                # Thus write the json string instead, which does not have this problem.
                fr['status'] = json.dumps(metadata).encode()
                writer(fr)
                frame_count += 1
                #################################################
                start = time.time() # JL will be ultimately derived from the PTP data in the packets
                time_now = time.time()

                while (time_now-t0) < duration:
                    while True:
                        try:
                            #quit if parent has changed, prevents zombie processes
                            if os.getppid() != ppid:
                                size_of_this_frame = row_frame_count
                                break

                            # Read data length. Typed frames (opt-in via
                            # subscribe_tone_updates) put a nonzero type code
                            # in the top byte with the length in the low 24
                            # bits; data frames use all 32 bits (top byte
                            # 0x00 at current sizes).
                            raw_datalen = s.recv(4)
                            if not raw_datalen:
                                continue
                            datalen = struct.unpack('>I', raw_datalen)[0]
                            frame_type = (datalen >> 24) & 0xFF
                            if frame_type:
                                datalen &= 0xFFFFFF
                            if datalen == 0:
                                continue
                            if datalen > len(data):
                                data = bytearray(datalen)
                                view = memoryview(data)
                            received_len = 0
                            while received_len < datalen:
                                packet_len = s.recv_into(view[received_len:], datalen - received_len)
                                if packet_len == 0:
                                    break
                                received_len += packet_len
                            if received_len < datalen:
                                logger.error(f"Expected {datalen} bytes, but only received {received_len} bytes.")
                                print(f"Expected {datalen} bytes, but only received {received_len} bytes.")
                                size_of_this_frame = row_frame_count
                                break

                            if frame_type:
                                # Typed JSON frame (SNAPSHOT / TONE_UPDATE):
                                # record it as a Wiring frame, consistent
                                # with the one written at start, so tone
                                # provenance lives in-band in the G3 file.
                                try:
                                    update_payload = json.loads(
                                        bytes(data[:datalen]).decode())
                                except Exception as e:
                                    logger.error(f"Undecodable typed frame: {e}")
                                    continue
                                logger.info(f"Tone update frame: {update_payload}")
                                fr = spt3g.core.G3Frame(spt3g.core.G3FrameType.Wiring)
                                fr['frame_num'] = frame_count
                                fr['session_id'] = session_id
                                fr['sostream_id'] = kid_stream_id
                                fr['sostream_version'] = SOSTREAM_VERSION
                                fr['time'] = spt3g.core.G3Time(
                                    time.time() * spt3g.core.G3Units.s)
                                fr['status'] = json.dumps(update_payload).encode()
                                writer(fr)
                                frame_count += 1
                                continue

                            #############################################
                            # JL Pickout out data from the bufferm contruct a 1-D "row" transfomar into a column vector
                            # then hstack to build up the 2-D data_frame_buffer
                            # Example row structure in the original PR:
                            # i_data_0000,q_data_0000,i_data_0001,q_data_0001,i_data_0002,q_data_0002,i_data_0003,q_data_0003,i_data_0004,q_data_0004,i_data_0005,q_data_0005,i_data_0006
                            # ,q_data_0006,packet_counter,packet_error,flag0,flag1,flag2,flag3,flag4,flag5,flag6,flag7
                            # Number of columns in a row =
                            # iq_data = num_tones * 2
                            # cnt = 1
                            # err = 1
                            # flags = 8
                            # = num_tones*2 + 10
                            #############################################
                            # SR: Modern stream frames are active tones in user order, then:
                            # flag0..flag5, tt_msb, tt_lsb, cnt, err.
                            frame_words = datalen // 4
                            frame_tones = (frame_words - num_headers) // 2
                            if datalen % 4 != 0 or frame_tones < num_tones:
                                raise ValueError(
                                    f"Stream frame length {datalen} bytes cannot contain "
                                    f"{num_tones} tones plus {num_headers} header words.")

                            all_data = np.frombuffer(data[:datalen], dtype='<i4')
                            iq_words = all_data[:2*num_tones].astype(np.int64)
                            tail = all_data[-num_headers:].view('<u4').astype(np.int64)
                            flags = tail[:6]
                            tt = (int(tail[6]) << 32) + int(tail[7])
                            cnt = int(tail[8])
                            err = int(tail[9])
                            full_row = np.concatenate(
                                (iq_words, flags, np.array([tt, cnt, err], dtype=np.int64)),
                                axis=0)
                            full_row = full_row.reshape(-1,1) # make into column vector
                            if row_frame_count == 0:
                                data_frame_buffer = full_row
                            else:
                                data_frame_buffer = np.hstack((data_frame_buffer, full_row))
                            #print('##############################')
                            #print(f"Frame is {data_frame_buffer}")
                            #print("Shape is ", np.shape(data_frame_buffer))
                            #print(f"Frame is {data_frame_buffer}\r", end='', flush=True)

                            count += 1
                            row_frame_count += 1

                            if (row_frame_count == num_sample_rows_per_frame):
                                size_of_this_frame = row_frame_count
                                # Frame is full, reset counter and exit the loop
                                row_frame_count = 0
                                break

                            if print_data:
                                i = iq_words[::2]
                                q = iq_words[1::2]
                                iq_data = i+1j*q
                                print(f"datalen {datalen} row frame count {row_frame_count} Received IQ data: err={err} cnt={cnt} tt={tt} {iq_data.tolist()} \r",end='',flush=True)

                        except KeyboardInterrupt:
                            size_of_this_frame = row_frame_count
                            key_interupt = True
                            break

                        except Exception as e:
                            size_of_this_frame = row_frame_count
                            general_exception = True
                            logger.error(f"Error receiving stream data: {e}")
                            logger.error(traceback.format_exc())
                            print(f"Error receiving stream data: {e}")
                            print(traceback.format_exc())
                            break

                    # End "while true" data frame buffer contruction loop
                    # We arrive here if a frame has become completely filled or a keyboard interrupt or exception has happened.
                    # in either case size_of_this_frame contains the numer of rows in the frame
                    logger.info(f'About to write frame {frame_count}')
                    # If we arrive here after an exception leave the loop entirely.
                    if key_interupt or general_exception:
                        logger.info(f"Key Interrupt: {key_interupt} General exception: {general_exception} ")
                        break
                    if size_of_this_frame == 0:
                        break

                    #### Write the scan frame out
                    fr = spt3g.core.G3Frame(spt3g.core.G3FrameType.Scan)
                    sample_rate = metadata['sample_rate']
                    #Setup the 1-D time array for the data part of the frame
                    times = np.linspace(start,start+(size_of_this_frame)/sample_rate, size_of_this_frame) # JL Utimately will be from PTP within packets

                    #SR: once telescope time from ptp is confirmed working, this should be replaced with the following to get the correct timestamp for each sample:
                    if False:
                        times = tt

                    g3times = spt3g.core.G3VectorTime(times * spt3g.core.G3Units.s)

                    chans = np.arange(num_tones)
                    # Set up the row descriptive names for the data part of the frame
                    # v1.2.0 uses 6 flags and combines tt_msb/tt_lsb into telescope_time.
                    names = ['_']*(2*num_tones+6+1+1+1) # 6 flags, 1 telescope time, 1 cnt, 1 err
                    names[0:2*len(chans):2] = [f'i{ch:0>4}' for ch in chans] # i followed by zero padded 4 digit channel (tone) number
                    names[1:2*len(chans):2] = [f'q{ch:0>4}' for ch in chans] # q followed by zero padded 4 digit channel (tone) number
                    names[num_tones*2:num_tones*2+6] = [f'flag{flag}' for flag in list(range(6))]
                    names[num_tones*2+6] = 'telescope_time'
                    names[num_tones*2+7] = 'cnt'
                    names[num_tones*2+8] = 'err'

                    # Write the data frame - row names (len = 2*num_tones + 9), times (len = size_of_this_frame), 2-D data_frame_buffer  = len(row_names) * len(times).
                    fr['data'] = so3g.G3SuperTimestream(names, g3times, data_frame_buffer)
                    #pdb.set_trace()
                    # This is purely a counter of how much data is in the frame - look at cnt to see if packets have been dropped.
                    frame_counter = np.arange(0,size_of_this_frame, dtype=int)
                    primary_data = np.zeros((len(primary_names), size_of_this_frame), dtype=np.int64)
                    primary_data[primary_idxs['UnixTime'], :] = (times * 1e9).astype(int)
                    primary_data[primary_idxs['FrameCounter'], :] = frame_counter
                    fr['primary'] = so3g.G3SuperTimestream(primary_names, g3times, primary_data)

                    fr['timing_paradigm'] = 'High Precision'
                    #SR: client.get_info('timing') tells us the current status, eg ptp_locked, or ptp_holdover, or ntp or free-running.
                    # we should match up our available status values to the available timing paradigms in the G3 frame metadata

                    fr['num_samples'] = size_of_this_frame # per frame
                    fr['frame_num'] = frame_count # JL Numbering from 0
                    fr['session_id'] = session_id
                    fr['sostream_id'] = kid_stream_id
                    fr['sostream_version'] = SOSTREAM_VERSION
                    fr['time'] = spt3g.core.G3Time(time.time() * spt3g.core.G3Units.s) # JL Presumably meant to be the time when frame is written out, not the timestamp of the first element of the frame??
                    writer(fr)
                    frame_count += 1
                    time_now = time.time()
                #end while (time_now-t0) < duration:

                logger.info(f'Streaming duration {duration} expired.')
                logger.info(f"Writing final observation frame..")
                t1 = time.time()

                # At the end of the observation write out an observation frame.
                fr = spt3g.core.G3Frame(spt3g.core.G3FrameType.Observation)
                fr['frame_num'] = frame_count
                fr['session_id'] = session_id
                fr['sostream_id'] = kid_stream_id
                fr['sostream_version'] = SOSTREAM_VERSION
                fr['stream_placement'] = 'end'
                fr['time'] = spt3g.core.G3Time(t1 * spt3g.core.G3Units.s)
                writer(fr)
            # End of "with core..."
        # end of "with socket..."
        print()
        print(f"Received {count} samples in ~{t1-t0} seconds (~{count/(t1-t0)} samples per second)")
        logger.info(f"Received {count} samples in ~{t1-t0} seconds (~{count/(t1-t0)} samples per second)")
        return iq_data


    def receive_triggered_stream(self, num_tones=None, filename=None, print_data=False):
        """Receive triggered stream frames from the stream socket and write them to disk.

        Parameters
        ----------
        num_tones : int or None, optional
            Number of active tones to expect per frame; ``None`` infers it from
            the server info.
        filename : str or None, optional
            Output basename; defaults to ``tmp_triggered_stream`` in the cwd.
        print_data : bool, optional
            Print frames as they arrive (default ``False``).
        """
        if self.mock:
            return self._mock_server.receive_stream(num_tones, filename, print_data)

        if filename is None:
            filename = os.path.join(os.getcwd(), 'tmp_triggered_stream')
            print(f"No filename specified, writing to {filename}")

        info = self.get_info('all')

        # Determine num_tones from info (server sends only active tones)
        tone_indices = info.get('tones', {}).get('firmware_indices')
        if num_tones is None:
            num_tones = len(tone_indices) if tone_indices is not None else 2048

        max_frame_bytes = 2048*2*4 + 10*4
        data = bytearray(max_frame_bytes)
        view = memoryview(data)

        metadata = {}
        metadata['date'] = time.strftime('%Y-%m-%d %H:%M:%S UTC%z')
        metadata['num_tones'] = num_tones
        metadata['sample_rate'] = self.get_sample_rate()
        metadata['format'] = '<i4'
        metadata['index_err'] = 2*num_tones-1+10
        metadata['index_cnt'] = 2*num_tones-1+9
        metadata['index_tt_lsb'] = 2*num_tones-1+8
        metadata['index_tt_msb'] = 2*num_tones-1+7
        metadata['index_flag_5'] = 2*num_tones-1+6
        metadata['index_flag_4'] = 2*num_tones-1+5
        metadata['index_flag_3'] = 2*num_tones-1+4
        metadata['index_flag_2'] = 2*num_tones-1+3
        metadata['index_flag_1'] = 2*num_tones-1+2
        metadata['index_flag_0'] = 2*num_tones-1+1
        metadata['ordering'] = 'I_tone0_sample_0, Q_tone0_sample0, I_tone1_sample0, Q_tone1_sample0,..flags, tt_msb, tt_lsb, cnt, err .'
        metadata['info'] = info

        with open(filename+'.json','w') as file:
            json.dump(metadata,file,indent=4)

        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
            s.connect((self.stream_server_address, self.stream_server_port))
            with open(filename, 'wb') as file:
                print(f"Writing data to {filename}")
                t0=time.time()
                count=0
                ppid = os.getppid()
                while True:
                    try:
                        #quit if parent no longer exists
                        if os.getppid() != ppid:
                            break

                        # Read data length
                        raw_datalen = s.recv(4)
                        if not raw_datalen:
                            break
                        datalen = struct.unpack('>I', raw_datalen)[0]
                        received_len = 0
                        while received_len < datalen:
                            packet_len = s.recv_into(view[received_len:], datalen - received_len)
                            if packet_len == 0:
                                break
                            received_len += packet_len
                        if received_len < datalen:
                            print(f"Expected {datalen} bytes, but only received {received_len} bytes.")
                            break

                        # Write entire frame (already only active tones in user order)
                        file.write(data[:datalen])
                        count+=1

                        if print_data:
                            tone_data_bytes = datalen - 10*4
                            i = np.frombuffer(data[:tone_data_bytes:], dtype='<i4')[::2]
                            q = np.frombuffer(data[:tone_data_bytes:], dtype='<i4')[1::2]
                            err = np.frombuffer(data[datalen-4:datalen], dtype='<i4')
                            cnt = np.frombuffer(data[datalen-8:datalen-4], dtype='<i4')
                            tt_lsb = int(np.frombuffer(data[datalen-12:datalen-8], dtype='<i4')[0]) & 0xFFFFFFFF
                            tt_msb = int(np.frombuffer(data[datalen-16:datalen-12], dtype='<i4')[0]) & 0xFFFFFFFF
                            tt = (tt_msb << 32) + tt_lsb
                            iq_data=i+1j*q
                            print(f"Received IQ data: err={err} cnt={cnt} tt={tt} {iq_data.tolist()}\r",end='',flush=True)
                    except KeyboardInterrupt:
                        break
                    except Exception as e:
                        print(f"Error receiving triggered stream data: {e}")
                        print(traceback.format_exc())
                        break

                t1=time.time()
                print()
                print(f"Received {count} samples in ~{t1-t0} seconds (~{count/(t1-t0)} samples per second)")
                s.close()

    @staticmethod
    def parse_stream(filename, apply_readout_correction=True):
        """
        Parse a saved stream file into per-tone I/Q arrays.

        ``filename`` is the stream-capture basename (without extension); the
        matching ``.json`` metadata and binary data files are read from it.
        Data is already in user-tone order (the server sends only active
        tones in user order). num_tones in the metadata reflects the
        actual number of active tones.

        Returns the same fields and applies the same modulation metadata
        normalisation and readout correction as :py:meth:`parse_samples`.
        Set ``apply_readout_correction=False`` to retain raw accumulator I/Q.
        The date is preserved from the capture metadata.
        Subscribed captures also contain ``tone_updates`` (ordered records with
        payload, frame_type, host_time_unix and sample_index, the number of IQ
        frames saved before the event), ``tone_centers_by_revision`` (integer
        revision -> tone-keyed centre frequencies in Hz) and
        ``readout_correction_by_revision`` (revision -> ``(num_points,
        num_tones)`` factors, from the announced states). Match them to
        ``modulation_revision``; absent revisions/tones are unknown. Repeated
        revision IDs use the latest announcement; use ordered records for
        captures spanning revision resets/wraps. The readout correction uses
        each announced revision's own factors (a tracking commit moves the
        probes across the filterbank), the initial ones otherwise.

        This loads the whole capture into memory. For captures too large for
        that, :func:`souk_readout_tools.stream_file.read_stream_chunk` reads a
        sample range and a subset of tones in the same format.

        """
        from souk_readout_tools import resonator
        filename = os.fspath(filename)
        with open(filename+'.json','r') as file:
            metadata = json.load(file)
        date = metadata['date']
        num_tones = metadata['num_tones']
        sample_rate = metadata['sample_rate']
        format = metadata['format']
        index_err = metadata['index_err']
        index_cnt = metadata['index_cnt']
        index_tt_lsb = metadata.get('index_tt_lsb')
        index_tt_msb = metadata.get('index_tt_msb')
        index_flag_0 = metadata['index_flag_0']
        index_flag_5 = metadata.get('index_flag_5', metadata.get('index_flag_7', index_flag_0 + 5))
        info = metadata['info']

        raw = np.fromfile(filename,dtype=format)
        data = raw.reshape(-1,2*num_tones+10).swapaxes(0,1)
        num_samples = data.shape[1]

        # The I/Q payload is signed, the header words are unsigned (see
        # ReadoutServer.prepare_frame): read those rows from an unsigned view
        # of the same buffer rather than masking each one.
        udata = raw.view('<u4').reshape(-1,2*num_tones+10).swapaxes(0,1)
        err = udata[index_err]
        cnt = udata[index_cnt].astype(np.int64)
        if index_tt_msb is not None and index_tt_lsb is not None:
            tt_msb = udata[index_tt_msb].astype(np.uint64)
            tt_lsb = udata[index_tt_lsb].astype(np.uint64)
            tt = (tt_msb << 32) + tt_lsb
        else:
            tt = np.zeros(num_samples, dtype=np.uint64)
        flags = udata[index_flag_0:index_flag_5+1]

        i_data = data[:2*num_tones:2]
        q_data = data[1:2*num_tones:2]

        ReadoutClient._warn_on_dropped_accumulations(cnt, 'parse_stream')
        # Corrected below, once the tone updates can supply each revision's
        # own factors.
        result = ReadoutClient._parsed_timestream(
            i_data.T, q_data.T, cnt, err, tt, flags.T, sample_rate, info,
            date, False)
        from souk_readout_tools.stream_file import capture_adc_overvoltage
        result['adc_overvoltage'], result['adc_overvoltage_events'] = \
            capture_adc_overvoltage(metadata, cnt)

        if metadata.get('tone_updates_subscribed', False):
            with open(filename + '.updates.jsonl') as file:
                updates = [json.loads(line) for line in file if line.strip()]
            # Keep complete records (including dry runs and unknown frame types).
            result['tone_updates'] = updates
            (result['tone_centers_by_revision'],
             result['readout_correction_by_revision']) = \
                ReadoutClient._tone_update_tables(updates, num_tones)
        if apply_readout_correction:
            result = resonator.with_readout_correction(result, True)
        return result

    @staticmethod
    def _tone_update_tables(updates, num_tones):
        """Per-revision centre maps and readout factors from tone-update records.

        Returns ``(tone_centers_by_revision, readout_correction_by_revision)``
        as :py:meth:`parse_stream` documents them. The centre map is
        cumulative: sparse updates change only the listed tones, snapshots
        replace the map, so ``updates`` must start at the capture's start.
        """
        from souk_readout_tools import resonator
        centers = {}
        by_revision = {}
        factors_by_revision = {}
        for record in updates:
            payload = record['payload']
            if payload.get('type') == 'SNAPSHOT':
                centers = dict((payload.get('modulation') or {}).get('centers_hz', {}))
            elif (payload.get('type') == 'TONE_UPDATE'
                  and payload.get('op') != 'tracking_dry_run'):
                centers.update(payload.get('centers_hz', {}))
            else:
                continue
            revision = payload.get('revision')
            if revision is not None:
                by_revision[int(revision)] = dict(centers)
                factors = resonator.readout_correction_factors(
                    {'modulation': payload.get('modulation_state')}, num_tones)
                if factors is not None:
                    factors_by_revision[int(revision) & 0x7FFF] = factors
        return by_revision, factors_by_revision

    @staticmethod
    def export_stream_data(filename,data_dict,file_format=None):
        """Export parsed stream data to npy, json, or CSV.

        Parameters
        ----------
        filename : str
            Output path; its extension selects the format when ``file_format``
            is not given.
        data_dict : dict
            Parsed stream data (e.g. from :py:meth:`parse_stream`).
        file_format : {'npy', 'json', 'csv'} or None, optional
            Output format; ``None`` (default) infers it from ``filename``
            (falling back to ``'npy'``).
        """
        filepath, file_format = ReadoutClient._resolve_export_path(
            filename, file_format, ('npy', 'json', 'csv'), default='npy')

        date = data_dict['date']
        num_tones = data_dict['num_tones']
        num_samples = data_dict['num_samples']
        sample_rate = data_dict['sample_rate']
        info = data_dict['info']
        i_data = data_dict['i_data']
        q_data = data_dict['q_data']
        cnt = data_dict['packet_counter']
        err = data_dict['packet_error']
        flags = data_dict['stream_flags']

        if file_format == 'npy':
            np.save(filepath, data_dict)

        elif file_format == 'json':
            # Convert numpy arrays to lists for JSON serialization, including nested arrays
            json_data_dict = {}
            for key, value in data_dict.items():
                if isinstance(value, dict):
                    json_data_dict[key] = {
                        sub_key: sub_value.tolist() if isinstance(sub_value, np.ndarray) else sub_value
                        for sub_key, sub_value in value.items()
                    }
                elif isinstance(value, np.ndarray):
                    json_data_dict[key] = value.tolist()
                else:
                    json_data_dict[key] = value

            with open(filepath, 'w') as file:
                json.dump(json_data_dict, file)

        elif file_format == 'csv':
            with open(filepath, mode='w', newline='') as file:
                writer = csv.writer(file)
                writer.writerow(['# date', date])
                writer.writerow(['# num_tones', num_tones])
                writer.writerow(['# num_samples', num_samples])
                writer.writerow(['# sample_rate',sample_rate])
                ReadoutClient._write_csv_info_metadata(writer, info)

                num_flags = len(data_dict['stream_flags'])
                header = []
                header.extend(['packet_counter', 'packet_error', 'telescope_time'])
                header.extend([f'flag{i}' for i in range(num_flags)])
                for i in range(data_dict['num_tones']):
                    header.extend([f'i_{i:04d}'])
                    header.extend([f'q_{i:04d}'])

                writer.writerow(header)
                # Write the data rows
                for j in range(data_dict['num_samples']):
                    row = []
                    row.append(data_dict['packet_counter'][j])
                    row.append(data_dict['packet_error'][j])
                    row.append(int(data_dict['telescope_time'][j]))
                    row.extend([data_dict['stream_flags'][f'flag{k}'][j] for k in range(num_flags)])
                    for i in range(data_dict['num_tones']):
                        row.extend([data_dict['i_data'][f'{i:04d}'][j]])
                        row.extend([data_dict['q_data'][f'{i:04d}'][j]])
                    writer.writerow(row)

        elif file_format == 'dirfile':
            raise NotImplementedError("dirfile format not yet implemented.")
        elif file_format == 'hdf5':
            raise NotImplementedError("hdf5 format not yet implemented.")
        else:
            raise ValueError(f"Invalid file_format {file_format}. Must be one of 'npy', 'json', 'csv', 'dirfile', or 'hdf5'.")

    @staticmethod
    def import_stream_data(filename):
        """Import stream data from ``filename`` (written by
        ``export_stream_data``)."""
        data_dict={}
        if filename.endswith('.npy'):
            data_dict = np.load(filename,allow_pickle=True).item()
        elif filename.endswith('.json'):
            with open(filename,'r') as file:
                data_dict = json.load(file)
                for item in data_dict:
                    if isinstance(data_dict[item],list):
                        data_dict[item] = np.array(data_dict[item])
                    if isinstance(data_dict[item],dict):
                        for sub_item in data_dict[item]:
                            if isinstance(data_dict[item][sub_item],list):
                                data_dict[item][sub_item] = np.array(data_dict[item][sub_item])
                            if isinstance(data_dict[item][sub_item],dict):
                                for sub_sub_item in data_dict[item][sub_item]:
                                    if isinstance(data_dict[item][sub_item][sub_sub_item],list):
                                        data_dict[item][sub_item][sub_sub_item] = np.array(data_dict[item][sub_item][sub_sub_item])
        elif filename.endswith('.csv'):
            with open(filename, mode='r') as file:
                lines=file.readlines()
                header_lines=0
                for line in lines:
                    if line.startswith('#'):
                        header_lines+=1
                        key = line.split(',')[0].lstrip('# ')
                        value = line[line.find(',')+1:].strip()
                        if value.startswith('"') and value.endswith('"'):
                            value = value[1:-1]
                        try:
                            value = ast.literal_eval(value)
                        except (ValueError, SyntaxError):
                            pass
                        data_dict[key] = value

            data = np.genfromtxt(filename, delimiter=',',names=True,skip_header=header_lines)
            i_data = {f'{i:04d}':data[f'i_{i:04d}'] for i in range(data_dict['num_tones'])}
            q_data = {f'{i:04d}':data[f'q_{i:04d}'] for i in range(data_dict['num_tones'])}
            data_dict['i_data'] = i_data
            data_dict['q_data'] = q_data
            data_dict['packet_counter'] = data['packet_counter']
            data_dict['packet_error'] = data['packet_error']
            if 'telescope_time' in data.dtype.names:
                data_dict['telescope_time'] = data['telescope_time'].astype(np.uint64)
            else:
                data_dict['telescope_time'] = np.zeros(len(data['packet_counter']), dtype=np.uint64)
            num_flags = sum(1 for name in data.dtype.names if name.startswith('flag'))
            data_dict['stream_flags'] = {f'flag{i}':data[f'flag{i}'] for i in range(num_flags)}

        elif filename.endswith('.hdf5'):
            raise NotImplementedError("hdf5 format not yet implemented.")
        elif os.path.endswith('.dirfile'):
            raise NotImplementedError("dirfile format not yet implemented.")
        else:
            raise ValueError(f"Invalid file format {filename.split('.')[-1]}")
        return data_dict

    @staticmethod
    def generate_random_phases(freqs):
        """
        Generate uniform-random phases (radians), one per frequency in ``freqs``.
        """
        return np.random.uniform(0,2*np.pi,len(freqs))
    
    @staticmethod
    def generate_newman_phases(freqs):
        """
        Generate the Newman phases (radians), one per frequency in ``freqs``.

        If frequencies are exactly evenly spaced, the crest factor is minimised.

        If the frequency spacing is not exactly equal, the phases are offset to account for the spacing. For largely varying spacings, this method is pretty much the same as picking random frequencies.

        """
        freqs = np.atleast_1d(freqs)
        n = len(freqs)
        if n == 1:
            return np.zeros(1)
        # Sort frequencies and get sort order
        sort_idx = np.argsort(freqs)
        inv_sort_idx = np.argsort(sort_idx)
        k = np.arange(n)
        # Compute phases for sorted frequencies
        phases_sorted = np.pi * k**2 / n
        # Return phases in the original order
        return phases_sorted[inv_sort_idx]

    def generate_optimised_phases(self, initial_phases=None, max_evaluations=42,
                                  target='iq', detailed_output=False):
        """
        Phases (radians) that minimise the DAC peak of the comb now on the board.

        Unlike ``generate_newman_phases`` this needs the comb as the DAC plays
        it, so it reads it from the board instead of taking a frequency list:
        each tone's TX digital-baseband frequency, the TX scaling words (the
        amplitudes including filterbank compensation) and the sample rate
        (the tone grid). The optimisation itself runs here on the client
        (``tone_list_tools.optimise_tone_phases``), about 4 s at 2500 Hz. It
        only pays on a comb snapped to the grid (the default); a warning says
        when the tones are off it.

        Write the result with ``set_tone_phases(phases, autosync=True)``: the
        sync restarts every tone's LO from its written phase, which is what the
        optimisation assumes (still to be confirmed on hardware). A later
        frequency change without a sync (a sweep, which restores the tones
        unsynced; a tracking commit) leaves each LO wherever it went, so the
        comb is lost until the next sync. If the tones are back where they
        were, ``set_tone_phases(get_tone_phases(), autosync=True)`` restores it.

        Size the drive (``set_tone_powers``, ``maximise_tx_power``) before
        switching to optimised phases, not after. The power functions size it
        from the measured DAC peak, and a sweep plays a different comb at every
        point, peaking at ~4x rms whatever the phases; sized on the optimised
        comb (~2.5x rms), sweeps at that drive would clip. The gain is then
        margin for the parked comb: fewer clip events, less intermodulation.

        Parameters
        ----------
        initial_phases : array_like or 'current', optional
            Starting phases. Default Newman. ``'current'`` starts from the
            phases on the board: after a few tones moved, that with
            ``max_evaluations=10`` recovers most of the gain in ~1.3 s.
        max_evaluations : int, optional
            Evaluation budget (default 42).
        target : {'iq', 'env'}, optional
            'iq' (default) minimises max(|I|, |Q|), what clips the DAC words;
            'env' minimises the RF envelope.
        detailed_output : bool, optional
            Also return the optimiser's result dict (peak factors before and
            after, ``gain_db``, timing).

        Returns
        -------
        numpy.ndarray, or (numpy.ndarray, dict) with ``detailed_output=True``
            One phase per tone, in ``get_tone_frequencies()`` order.
        """
        import warnings
        from souk_readout_tools import tone_list_tools
        details = self.get_tone_frequencies(detailed_output=True)
        sample_rate = self.get_sample_rate()
        if isinstance(initial_phases, str) and initial_phases == 'current':
            initial_phases = self.get_tone_phases()
        result = tone_list_tools.optimise_tone_phases(
            details['tx']['digital_baseband_freq'], self.get_tone_amplitudes(), sample_rate,
            initial_phases=initial_phases, target=target, max_evaluations=max_evaluations)
        print(f"optimised phases: {target}_factor {result['start_' + target + '_factor']:.2f} -> "
              f"{result[target + '_factor']:.2f} ({result['gain_db']:.1f} dB) "
              f"in {result['elapsed_s']:.1f} s")
        if result['max_off_grid_hz'] > 0.01:
            warnings.warn(
                f"tones are up to {result['max_off_grid_hz']:.3g} Hz off the {sample_rate:g} Hz "
                "grid (snapping off?): the comb never repeats, so optimised phases give "
                "no lasting gain. See doc/tone_frequency_snapping.md.", stacklevel=2)
        if detailed_output:
            return result['phases_rad'], result
        return result['phases_rad']

    def _phases_for_drive_sizing(self):
        """``optimise_phases=True``, before a power function sizes the drive:
        put Newman phases on, so the drive is sized on a comb that peaks like a
        sweep does, never on an optimised one."""
        self.set_tone_phases(self.generate_newman_phases(self.get_tone_frequencies()))

    def _apply_optimised_phases(self, response):
        """``optimise_phases=True``, once ``response`` (the power function or
        retune) has succeeded: switch to optimised phases, written with a sync."""
        if response.get('status') == 'success':
            written = self.set_tone_phases(self.generate_optimised_phases(), autosync=True)
            if written.get('status') != 'success':
                print(f"Error setting optimised phases: {written.get('message')}")
        return response

    @staticmethod
    def suggest_blind_frequencies(resonance_frequencies, count, band_hz,
                                  min_distance_hz, edge_margin_hz=0.0,
                                  candidate_spacing_hz=None,
                                  random_offset_fraction=0.35,
                                  rng=None):
        """Suggest blind-tone centers away from known resonances.

        Parameters
        ----------
        resonance_frequencies : array-like
            Frequencies to avoid, usually the current resonator centers.
        count : int
            Number of blind tones to suggest.
        band_hz : tuple
            ``(f_min, f_max)`` search band in Hz.
        min_distance_hz : float
            Minimum allowed distance from any resonance and from other blind
            tones.
        edge_margin_hz : float
            Margin excluded at each band edge.
        candidate_spacing_hz : float, optional
            Grid spacing for candidate centers. Defaults to
            the larger of ``min_distance_hz / 5`` and one part in 5000 of
            the usable band.
        random_offset_fraction : float
            Fraction of the nominal blind-tone spacing used to randomly jitter
            the ideal target positions. This avoids placing blind tones on a
            perfectly regular comb, which can align intermodulation products.
            Set to 0 for deterministic evenly-spaced targets.
        rng : numpy random generator, optional
            Random generator used for jitter. Defaults to ``np.random``.
        """
        if resonance_frequencies is None:
            avoid = np.array([], dtype=float)
        else:
            avoid = np.atleast_1d(resonance_frequencies).astype(float)
        count = int(count)
        if count < 0:
            raise ValueError('count must be non-negative')
        if count == 0:
            return np.array([], dtype=float)
        f_min, f_max = map(float, band_hz)
        edge_margin_hz = float(edge_margin_hz)
        min_distance_hz = float(min_distance_hz)
        lo = f_min + edge_margin_hz
        hi = f_max - edge_margin_hz
        if hi <= lo:
            raise ValueError('band_hz is empty after applying edge_margin_hz')
        if candidate_spacing_hz is None:
            candidate_spacing_hz = max(min_distance_hz / 5.0, (hi - lo) / 5000.0)
        candidate_spacing_hz = float(candidate_spacing_hz)
        if candidate_spacing_hz <= 0:
            raise ValueError('candidate_spacing_hz must be positive')
        random_offset_fraction = float(random_offset_fraction)
        if random_offset_fraction < 0:
            raise ValueError('random_offset_fraction must be non-negative')

        # Build a fine grid of possible parking spaces.  This grid is only used
        # for the search; final choices are picked from it after applying
        # resonance-avoidance and blind-to-blind spacing constraints.
        candidates = np.arange(lo, hi + candidate_spacing_hz / 2, candidate_spacing_hz)
        if candidates.size == 0:
            raise ValueError('No blind-tone candidates in requested band')

        def min_distance_to(values, points):
            """Return each candidate's distance to the nearest excluded point."""
            if len(points) == 0:
                return np.full(len(values), np.inf)
            return np.min(np.abs(values[:, None] - points[None, :]), axis=1)

        resonance_distance = min_distance_to(candidates, avoid)
        allowed = resonance_distance >= min_distance_hz
        if not np.any(allowed):
            raise ValueError('No blind-tone candidates satisfy min_distance_hz')

        selected = []
        # Start from evenly-spaced ideal target locations so the blind tones
        # monitor the whole band rather than clustering in one clean gap.
        targets = np.linspace(lo, hi, count + 2)[1:-1]
        # Regularly-spaced tones can produce aligned intermodulation products.
        # Jitter the targets by less than half their nominal spacing, then use
        # the nearest safe candidate to each jittered target.
        if random_offset_fraction > 0 and count > 1:
            if rng is None:
                rng = np.random
            nominal_spacing = (hi - lo) / (count + 1)
            max_offset = min(
                random_offset_fraction * nominal_spacing,
                0.45 * nominal_spacing)
            offsets = rng.uniform(-max_offset, max_offset, count)
            targets = np.clip(targets + offsets, lo, hi)

        for target in targets:
            selected_arr = np.asarray(selected, dtype=float)
            selected_distance = min_distance_to(candidates, selected_arr)
            available = allowed & (selected_distance >= min_distance_hz)
            if not np.any(available):
                raise ValueError(
                    f'Could only place {len(selected)} blind tones with '
                    f'min_distance_hz={min_distance_hz}')
            available_idx = np.nonzero(available)[0]
            nearest_idx = available_idx[np.argmin(np.abs(candidates[available_idx] - target))]
            selected.append(candidates[nearest_idx])

        return np.asarray(selected, dtype=float)

    @staticmethod
    def calculate_frequency_and_dissipation_noise(sweep_frequencies,sweep_complex_data,timestream_tone_frequency,timestream_complex_data,smooth_window_hz=1000):
        """
        Calculate the fractional frequency and dissipation noise timestreams from a sweep and complex timestream data.
        Valid only for small frequency and dissipation shifts close to the tone frequency.

        This compatibility wrapper delegates to the canonical linearized
        calibration in ``souk_readout_tools.resonator``.

        Parameters
        ----------
        sweep_frequencies : array
            The frequencies of the tone in the sweep.
        sweep_complex_data : array
            The complex data of the tone in the sweep.
        timestream_tone_frequency : float
            The frequency of the tone in the timestream
        timestream_complex_data : array
            The complex timestream data.
        smooth_window_hz : float, optional
            The window size for a Savitzky-Golay filter with poly-order=1. The default is 1000 Hz.
            The filter is applied to the sweep data to improve the estimate of the gradient.
            Timestream data is not smoothed.

        Returns
        -------
        fractional_frequency_noise : array
            The fractional frequency noise timestream.
        fractional_dissipation_noise : array
            The matched-scale dissipation quadrature. For the symmetric
            small-signal model this is ``Delta(1 / (2 * Qi))``.
        si0 : float
            The in-phase component of the smoothed sweep at the tone frequency.
        sq0 : float
            The quadrature component of the smoothed sweep at the tone frequency.
        didf : float
            The gradient of the in-phase component of the smoothed sweep at the tone frequency.
        dqdf : float
            The gradient of the quadrature component of the smoothed sweep at the tone frequency.
        """
        from souk_readout_tools.resonator import (
            linearized_frequency_and_dissipation)

        frequency, dissipation, calibration = (
            linearized_frequency_and_dissipation(
                sweep_frequencies,
                sweep_complex_data,
                timestream_tone_frequency,
                timestream_complex_data,
                smooth_window_hz=smooth_window_hz,
                return_calibration=True,
            )
        )
        return (
            frequency,
            dissipation,
            calibration.reference_iq.real,
            calibration.reference_iq.imag,
            calibration.gradient.real,
            calibration.gradient.imag,
        )
    
    @staticmethod
    def read_resonances_file(filename):
        """
        Read a resonances file ``filename`` and return columns keyed by the
        names that numpy.genfromtxt assigns (sanitized from the file header).
        """
        # Let genfromtxt parse the header itself
        data = np.genfromtxt(
            filename,
            delimiter='\t',
            names=True,       # use header row for field names
            autostrip=True,
            dtype=None,       # let numpy auto-detect dtypes
            encoding=None
        )

        # Build dict: use the field names that genfromtxt generated.
        # atleast_1d: a one-row file would otherwise give 0-d columns.
        resonances = {name: np.atleast_1d(data[name])
                      for name in data.dtype.names}
        return resonances

    @staticmethod
    def _resonance_columns(resonances):
        """Return ``resonances`` as read_resonances_file()'s column dict.

        Accepts a ``.resonances`` filename, that dict, or the result of
        find_resonances() (a list of ResonanceResult).
        """
        if isinstance(resonances, (str, os.PathLike)):
            return ReadoutClient.read_resonances_file(str(resonances))
        if isinstance(resonances, dict):
            return {name: np.atleast_1d(np.asarray(v))
                    for name, v in resonances.items()}
        # find_resonances() result: None/NaN/inf become 0, as in the file.
        rows = list(resonances)

        def column(attr):
            v = np.array([np.nan if getattr(r, attr) is None
                          else getattr(r, attr) for r in rows], dtype=float)
            return np.where(np.isfinite(v), v, 0.0)

        return {
            'ID': np.arange(len(rows)),
            'FrequencyHz': column('frequency'),
            'LinewidthHz': column('fwhm'),
            'QfactorQr': column('q_factor'),
            'Qcoupling': column('qc'),
            'Qinternal': column('qi'),
            'DipDepthdB': column('dip_depth'),
        }

    @staticmethod
    def filter_resonances(resonances, exclude_by_id=None, f_min=None, f_max=None,
                          qr_min=None, qr_max=None, qc_min=None, qc_max=None,
                          qi_min=None, qi_max=None, dip_depth_min_db=None,
                          min_spacing_hz=None, min_spacing_linewidths=None,
                          verbose=True):
        """
        Keep only the usable resonances from a resonance list.

        Typical use: save everything find_resonances() finds, pick the
        resonances to put tones on, and save those as a second file::

            client.find_resonances(wbs, save_filename='wbs_all.resonances')
            res = client.filter_resonances('wbs_all.resonances',
                                           f_min=500e6, f_max=1000e6,
                                           qi_min=2e4, dip_depth_min_db=3,
                                           min_spacing_linewidths=4)
            client.save_resonances_file('wbs.resonances', res)
            freqs = res['FrequencyHz']

        Rows listed in ``exclude_by_id`` are removed before anything else.
        The range cuts are applied next. The spacing rule then runs on what
        is left: resonances are taken in order of decreasing Qi, and each is
        kept only if it is not too close to one already kept, so every group
        of close resonances is reduced to its highest-Qi member. Two
        resonances are too close if they are less than ``min_spacing_hz``
        apart, or less than ``min_spacing_linewidths`` times the larger of
        their two linewidths apart.

        Args:
            resonances: a ``.resonances`` filename, the dict returned by
                read_resonances_file(), or the result of find_resonances().
            exclude_by_id (int or list of int): IDs (the file's ``ID``
                column) to remove before any other cut, e.g. resonances
                judged bad by eye. IDs not in the input are reported.
            f_min, f_max (float): keep FrequencyHz within these limits (Hz).
            qr_min, qr_max, qc_min, qc_max, qi_min, qi_max (float): keep
                QfactorQr / Qcoupling / Qinternal within these limits.
            dip_depth_min_db (float): keep DipDepthdB >= this (dB; the file
                stores depth as a positive number).
            min_spacing_hz (float): minimum separation between kept
                resonances, Hz.
            min_spacing_linewidths (float): minimum separation between kept
                resonances, in linewidths.
            verbose (bool): print how many resonances each cut removed.

            A limit left as None is not applied. A Q of 0 in the file means
            the estimate failed, so any Q minimum removes it.

        Returns:
            dict: the kept rows, sorted by frequency, with the same columns as
            read_resonances_file(). ``ID`` is each row's ID in the input, so
            it says which of the original resonances survived.
        """
        res = ReadoutClient._resonance_columns(resonances)
        f = np.asarray(res['FrequencyHz'], dtype=float)
        keep = np.ones(len(f), dtype=bool)
        removed = {}

        if exclude_by_id is not None:
            ids = np.asarray(res['ID'])
            exclude = np.atleast_1d(np.asarray(exclude_by_id, dtype=int))
            missing = np.setdiff1d(exclude, ids)
            if missing.size:
                print(f'filter_resonances: exclude_by_id {missing.tolist()} '
                      f'not in the input')
            ok = ~np.isin(ids, exclude)
            removed['by ID'] = int((~ok).sum())
            keep &= ok

        for label, name, lo, hi in [
                ('frequency', 'FrequencyHz', f_min, f_max),
                ('Qr', 'QfactorQr', qr_min, qr_max),
                ('Qc', 'Qcoupling', qc_min, qc_max),
                ('Qi', 'Qinternal', qi_min, qi_max),
                ('dip depth', 'DipDepthdB', dip_depth_min_db, None)]:
            if lo is None and hi is None:
                continue
            v = np.asarray(res[name], dtype=float)
            ok = np.ones(len(v), dtype=bool)
            if lo is not None:
                ok &= v >= lo
            if hi is not None:
                ok &= v <= hi
            removed[label] = int((keep & ~ok).sum())
            keep &= ok

        if min_spacing_hz is not None or min_spacing_linewidths is not None:
            lw = np.asarray(res['LinewidthHz'], dtype=float)
            qi = np.asarray(res['Qinternal'], dtype=float)
            candidates = np.flatnonzero(keep)
            kept = []
            for i in candidates[np.argsort(-qi[candidates], kind='stable')]:
                if kept:
                    gap = np.abs(f[kept] - f[i])
                    limit = np.zeros(len(kept))
                    if min_spacing_hz is not None:
                        limit = np.maximum(limit, min_spacing_hz)
                    if min_spacing_linewidths is not None:
                        limit = np.maximum(limit, min_spacing_linewidths
                                           * np.maximum(lw[kept], lw[i]))
                    if np.any(gap < limit):
                        continue
                kept.append(i)
            removed['too close'] = len(candidates) - len(kept)
            keep[:] = False
            keep[kept] = True

        rows = np.flatnonzero(keep)
        rows = rows[np.argsort(f[rows], kind='stable')]
        if verbose:
            cuts = ', '.join(f'{label} -{n}' for label, n in removed.items())
            print(f'filter_resonances: {len(f)} -> {len(rows)} kept'
                  + (f' ({cuts})' if cuts else ''))
        return {name: np.asarray(v)[rows] for name, v in res.items()}

    @staticmethod
    def save_resonances_file(filename, resonances):
        """
        Write a resonance list to a ``.resonances`` file that
        read_resonances_file() reads back. The format is the one
        find_resonances(save_filename=...) and the MKID finder app write.

        Rows are written in the order given and numbered 0000, 0001, ...;
        the input's ``ID`` column is not written.

        Args:
            filename (str): output path; its extension is replaced by
                ``.resonances``.
            resonances: the dict from filter_resonances() or
                read_resonances_file(), or the result of find_resonances().

        Returns:
            str: the path written.
        """
        from ..peak_finder import ResonanceResult, write_resonances
        res = ReadoutClient._resonance_columns(resonances)
        rows = [ResonanceResult(peak_idx=0, frequency=f, fwhm=lw,
                                q_factor=qr, qc=qc, qi=qi, dip_depth=depth)
                for f, lw, qr, qc, qi, depth in zip(
                    res['FrequencyHz'], res['LinewidthHz'], res['QfactorQr'],
                    res['Qcoupling'], res['Qinternal'], res['DipDepthdB'])]
        return write_resonances(rows, filename)[0]


    # TODO: Add a tone_powers parameter to wideband_sweep to allow specifying
    #       power levels across the band (e.g. per-tone or per-band).
    def parse_wideband_sweep(self, sweep_data,
                             apply_phase_correction=False):
        """
        Parse raw sweep data from the server as a wideband sweep.

        Takes the raw sweep data dictionary (from get_sweep_data()) and produces
        a single concatenated trace across all tones, as if it were a single-tone
        sweep covering the full bandwidth.

        This is the same parsing that wideband_sweep() applies internally. Use it
        when you have already collected sweep data with wideband-style tone
        configuration and want to post-process it without re-running the sweep.

        Args:
            sweep_data: Raw sweep data dictionary from get_sweep_data().
            apply_phase_correction (bool): Correct for phase jumps at filterbank
                channel edges. Default is False. DEPRECATED.

        Returns:
            dict: Parsed wideband sweep data with keys:
                - 'sweep_f': Array of frequencies [1, N_total_points]
                - 'sweep_i': Array of I values [1, N_total_points]
                - 'sweep_q': Array of Q values [1, N_total_points]
                - 'sweep_ei': Array of I errors [1, N_total_points]
                - 'sweep_eq': Array of Q errors [1, N_total_points]
                - 'wideband_sweep': True
                - Plus other metadata from parse_sweep_data
        """
        s = self.parse_sweep_data(sweep_data, apply_phase_correction=apply_phase_correction)
        f = s['sweep_f']
        z = s['sweep_i'] + 1j * s['sweep_q']

        # Concatenate all tones
        fcat = np.ravel(f.T)
        zcat = np.ravel(z.T)

        # Reformat as single-row arrays (like a single-tone sweep covering all frequencies)
        s['sweep_f'] = np.array([fcat])
        s['sweep_i'] = np.array([np.real(zcat)])
        s['sweep_q'] = np.array([np.imag(zcat)])
        s['sweep_ei'] = np.array([np.ravel(s['sweep_ei'].T)])
        s['sweep_eq'] = np.array([np.ravel(s['sweep_eq'].T)])

        s['wideband_sweep'] = True
        return s

    def wideband_sweep(self, bandwidth_hz=None, center_freq_hz=None, step_size_hz=10000,
                       num_tones=1024, samples_per_point=10, tone_powers_dbm='auto',
                       reference_plane='detector',
                       rx_policy='maximise',
                       apply_phase_correction=False,
                       optimise_tx_dynamic_range=True,
                       optimise_rx_gain=None,
                       refresh_adc_cal=True,
                       autosync=False, setup_sync=True, mrst=False, setup_mrst=False,
                       compensate_rx_ticks=0,
                       settle_accumulations=4,
                       chanmap_settle_accumulations=4,
                       compensate_filterbank=None,
                       dac_headroom_db=None,
                       adc_headroom_db=None,
                       filterbank_headroom_db=None,
                       dac_saturation_threshold=None,
                       atten_step_db=None,
                       dsa_step_db=None,
                       rts_as_saturation=None,
                       compression_check=None,
                       tx_compression_headroom_db=None,
                       rx_compression_headroom_db=None,
                       intermittent_backoff_db=None,
                       backoff_step_db=None,
                       verbose=True):
        """
        Perform a wideband sweep of the system using multiple tones.

        This method configures tones across the bandwidth, performs a sweep, and returns
        the concatenated sweep data covering the full requested bandwidth.

        Args:
            bandwidth_hz (float): Total bandwidth to measure. Default is 80% of the
                                  available bandwidth, keeping clear of the DAC
                                  interpolation filter roll-off at the band edges.
                                  Spans above 90% warn.
            center_freq_hz (float): Center frequency of the sweep. Default is band center.
            step_size_hz (float): Step size of the sweep in Hz. Number of sweep steps =
                                  bandwidth / step_size / num_tones. Default is 10000.
            num_tones (int): Number of tones to use in the sweep. More tones = fewer sweep
                             steps but wider spacing. Default is 1024.
            samples_per_point (int): Number of samples to integrate per sweep point. Default is 10.
            tone_powers_dbm (float or array-like or 'auto' or None): Tone power in dBm.
                If 'auto', calls maximise_tx_power() to optimise the dynamic range.
                If a scalar, all tones are set to uniform power at this level (the
                strongest tone achieves the specified power at the reference plane).
                If an array (must match num_tones), per-tone powers are applied.
                If None, tone amplitudes are left untouched — useful when repeating
                a sweep after only an external change (e.g. TX attenuator) with the
                same num_tones. Typically pair with optimise_rx_gain=False so the
                RX chain is not re-adjusted either.
                Default is 'auto'.
            reference_plane (str): Where tone_powers_dbm is specified: 'dac',
                'rf_output', or 'detector' (default).
            rx_policy (str): How the RX path is managed when the tone powers are
                set — one of 'protect', 'compensate', 'maximise', 'raise' or
                'none' (see set_tone_powers for details of each). Passed through
                to maximise_tx_power() / set_tone_powers(). Default is
                'maximise': the RX chain (RX attenuator, ADC DSA, RX amp, PFB
                FFT shift) is re-optimised as part of the tone-power call, which
                makes the separate optimise_rx_gain pass redundant (see below).
                Ignored when tone_powers_dbm is None (no tone-power call).
                Under internal loopback the analog RX controls are not in the
                signal path, so 'maximise' is not forwarded to the server; the
                loopback branch of the RX-gain step optimises the post-ADC DSP
                gain locally instead.
            apply_phase_correction (bool): DEPRECATED. Correct for phase jumps at filterbank
                                           channel edges. Default is False. This correction is
                                           no longer needed following firmware fixes.
            optimise_tx_dynamic_range (bool): If True, maximise DAC bit utilisation and
                adjust the TX analog chain when setting tone powers. Default is True.
            optimise_rx_gain (bool or None): If True, maximise ADC power utilisation
                and optimise the PFB FFT shift for best RX dynamic range after
                tones are configured. Calls maximise_rx_power() normally. With
                internal loopback, calls maximise_rx_dsp_gain() to optimise only
                the post-ADC PFB gain because ADC samples and ADC/RF controls are
                not part of the active path. Default is None, which decides
                automatically: the pass is skipped when rx_policy='maximise'
                already optimised the RX chain inside the tone-power call, and
                run otherwise (including under internal loopback, where the
                policy is not applied).
            refresh_adc_cal (bool): If True (default), refresh ADC calibration
                before sweeping (unfreeze, settle, freeze). If False, skip
                the refresh but still ensure the calibration is frozen.
                Calibration is always left frozen after the sweep.
            autosync (bool): If True, trigger a firmware sync (default False now under v7.10) when
                tone frequencies are applied before/during/after the sweep
                (the per-step sync after each buffer flip). Passed through to
                perform_sweep.
            setup_sync (bool): If True (default), pulse one firmware sync at the
                start of the sweep to establish the TX/RX phase reference before
                stepping. Independent of ``autosync``. Passed through to
                perform_sweep.
            mrst (bool): Whether the per-step (``autosync``) sync also pulses
                master-reset (v7.10; default False). ``setup_mrst`` (default
                False) is the same knob for the start-of-sweep ``setup_sync``.
            setup_mrst (bool): See ``mrst``.
            compensate_rx_ticks (int): If non-zero, add a per-tone RX phase
                offset to cancel the RX-vs-TX path delay (in 307.2 MHz clock
                ticks) seen when retuning without a per-step sync (autosync=
                False). Pass 14336 (the measured ~46.67 us delay) to enable.
            settle_accumulations (int): Number of accumulations to discard after
                each sweep point buffer switch before recording samples. Passed
                through to perform_sweep. Default 2 preserves previous behavior;
                use 0 to disable.
            chanmap_settle_accumulations (int): Number of accumulations to wait
                after a PSB/PFB channel-map update and before switching the
                mixer control buffer. Passed through to perform_sweep. Default
                0 preserves previous behavior.
            compensate_filterbank (bool or None): Per-request override of the
                filterbank rolloff compensation, passed through to
                perform_sweep. None (default) follows the server config;
                False disables it for this sweep; True forces it on.
            dac_headroom_db (float or None): Margin in dB below true DAC full
                scale, forwarded to whichever tone-power call this sweep makes
                — maximise_tx_power() when tone_powers_dbm='auto', otherwise
                set_tone_powers(). None (default) uses the server's
                firmware_lib.DEFAULT_DAC_HEADROOM_DB.
            adc_headroom_db (float or None): Margin in dB below ADC full scale,
                forwarded to the tone-power call's rx_policy and to the
                maximise_rx_power() RX-gain step. None (default) uses the
                server's firmware_lib.DEFAULT_ADC_HEADROOM_DB.
            filterbank_headroom_db (float or None): Amplitude-word margin in dB
                reserved for the modulation TX drive restore — a separate
                margin from dac_headroom_db. None (default) follows the
                filterbank-compensation config.
            dac_saturation_threshold (float or None): Fraction of DAC full
                scale the saturation detector trips at, forwarded to the
                tone-power call. None (default) uses the server's 0.90, which
                is itself ~0.92 dB of margin — the floor dac_headroom_db is
                measured against.
            atten_step_db (float or None): RF attenuator ramp increment,
                forwarded to the tone-power call, the RX-gain step and the
                ADC saturation fix. Recovery step-backs use the attenuator's
                own 0.5 dB resolution regardless.
            dsa_step_db (float or None): ADC DSA increment for the ADC
                saturation fix.
            rts_as_saturation (bool or None): Whether a latched RFDC RTS flag
                counts as ADC saturation, forwarded to the RX-gain step and the
                ADC saturation fix. None (default) uses the server's True.
            compression_check (bool or None): Report each RF chain's margin to
                its input P1dB, and enforce it on the RX side. None (default)
                uses the server's True. See maximise_rx_power().
            tx_compression_headroom_db (float or None): Margin below the TX
                input P1dB to hold the composite output to, by reducing
                psb_scale. None (default) applies no TX compression guard.
            rx_compression_headroom_db (float or None): Margin below the RX
                input P1dB the RX-gain step keeps. None (default) uses the
                server's firmware_lib.DEFAULT_COMPRESSION_HEADROOM_DB.
            intermittent_backoff_db (float or None): Ceiling on the reduction
                the DAC saturation fix applies when saturation was reported but
                the standard capture is clean.
            backoff_step_db (float or None): Increment the DAC saturation fix
                steps down in.
            verbose (bool): Print progress information. Default is True.

        Returns:
            dict: Sweep data dictionary with keys:
                - 'sweep_f': Array of frequencies [1, N_total_points]
                - 'sweep_i': Array of I values [1, N_total_points]
                - 'sweep_q': Array of Q values [1, N_total_points]
                - 'sweep_ei': Array of I errors [1, N_total_points]
                - 'sweep_eq': Array of Q errors [1, N_total_points]
                - 'num_tones': Number of tones used
                - 'samples_per_point': Samples per point
                - 'info': Structured info dict at time of sweep
                - Plus other metadata from parse_sweep_data

        Raises:
            RuntimeError: If a sweep is already in progress, saturation detected, or sweep fails.
            ValueError: If requested bandwidth is out of range or tone spacing is too small.
        """
        # Check if a sweep is already running
        p = self.get_sweep_progress()
        if isinstance(p, dict):
            # Request failed (e.g. connection error) — no sweep running
            p = 0.0
        if p != 0.0 and p != 1.0:
            raise RuntimeError(f'Sweep already in progress ({p*100:.3f}%), wait for it to finish.')
        
        sections = ['fpga', 'rfdc']
        info_list = self.get_info(sections)
        if not isinstance(info_list, list) or len(info_list) != len(sections):
            raise RuntimeError(f'Failed to get info: {info_list}')
        info = dict(zip(sections, info_list))
        loopback_state = self.get_internal_loopback()
        internal_loopback = ( isinstance(loopback_state, (bool, np.bool_)) and bool(loopback_state) )

        valid_rx_policies = ('protect', 'compensate', 'maximise', 'raise', 'none')
        if rx_policy not in valid_rx_policies:
            raise ValueError(f'rx_policy must be one of {valid_rx_policies}, got {rx_policy!r}')
        # The RX policy rides on the tone-power call. Under internal loopback
        # the analog RX controls (RX attenuator, ADC DSA, RX amp) are not in
        # the signal path, so asking the server to 'maximise' them just cycles
        # hardware to no effect — the loopback branch of the RX-gain step
        # below optimises the post-ADC DSP gain instead.
        tx_rx_policy = 'none' if (internal_loopback and rx_policy == 'maximise') else rx_policy

        # Get RF frontend mixer configuration
        # TODO: if we have a frontend connected it might not have a mixer - needs updating.
        udc = self.config['rf_frontend']['connected']
        lo = self.config['rf_frontend'].get('tx_mixer_lo_frequency_hz', 0.0) if udc else 0.0
        sb = self.config['rf_frontend'].get('tx_mixer_sideband', +1) if udc else 1
        if lo is None:
            lo = 0.0
        if sb is None:
            sb = 1

        adcclk = info['fpga']['adc_clk_hz']
        dacclk = adcclk
        dacduc = info['rfdc']['dac_duc_mixer_frequency_hz']
        txnfft = 8192
        
        # Calculate baseband and RF frequency limits
        dbbmin = -dacclk / 2
        dbbmax = +dacclk / 2
        dacmin = min([abs(dbbmin + dacduc), abs(dbbmax + dacduc)])
        dacmax = max([abs(dbbmin + dacduc), abs(dbbmax + dacduc)])
        
        rfmin = dacmin
        rfmax = dacmax

        
        if udc:
            if sb == 1:
                rfmin = lo + dacmin
                rfmax = lo + dacmax
            elif sb == -1:
                rfmin = lo - dacmax
                rfmax = lo - dacmin
            else:
                raise ValueError(f"Invalid sideband value {sb}, should be +1 for USB or -1 for LSB")

        # Set defaults for bandwidth and center frequency
        available_bandwidth_hz = rfmax - rfmin
        if bandwidth_hz is None:
            # 80%, not 90%: the top decade of the band sits in the DAC
            # interpolation filter roll-off, so a 90% default put edge tones
            # close enough to it to skew the sweep.
            bandwidth_hz = available_bandwidth_hz * 0.80
        if center_freq_hz is None:
            center_freq_hz = (rfmax + rfmin) / 2
        if bandwidth_hz > 0.90 * available_bandwidth_hz:
            print(
                'Warning: wideband_sweep span is greater than 90% of the '
                'available bandwidth. Tones near the band edges can contaminate '
                'or corrupt the whole sweep, especially in the DAC interpolation '
                'filter roll-off. Consider reducing bandwidth or attenuating '
                'edge tones.')

        fmin = center_freq_hz - bandwidth_hz / 2
        fmax = center_freq_hz + bandwidth_hz / 2

        if (fmin < rfmin) or (fmax > rfmax):
            raise ValueError(f'Requested sweep out of band (band = {rfmin/1e6:.1f} - {rfmax/1e6:.1f} MHz, '
                           f'requested {fmin/1e6:.1f} - {fmax/1e6:.1f} MHz)')

        # Calculate tone start frequencies
        freqs, spacings = np.linspace(fmin, fmax, num_tones, endpoint=False, retstep=True)
        
        #DEPRECATED since v7.9-multitone
        if False:
            if spacings <= dacclk / txnfft:
                raise ValueError(f'Tone spacing must be greater than {dacclk/txnfft:.0f} Hz but is {spacings:.0f} Hz. '
                               f'Try fewer tones or wider bandwidth.')

        # Calculate the center frequencies
        sweep_points = int(bandwidth_hz / step_size_hz / num_tones)
        sweep_span = spacings * (sweep_points - 1) / sweep_points
        center_freqs = freqs + np.floor(sweep_points / 2) * spacings / sweep_points # converts start freqs to center freqs
        
        # Add small random offsets to avoid intermodulation distortion effects
        small_offset_scale = 0.9 # if larger than one then segments will overlap, if zero there will be worst possible IMD
        small_offsets = np.random.uniform(-sweep_span / sweep_points / 2 * small_offset_scale, 
                                          +sweep_span / sweep_points / 2 * small_offset_scale,
                                          num_tones)
        # Dont't add the offset to the endpoints to avoid going out of band
        small_offsets[0] = 0.0
        small_offsets[-1] = 0.0

        center_freqs += small_offsets

        # Compute phases to minimise crest factor (Newman phases)
        tone_phases = self.generate_newman_phases(center_freqs)

        if verbose:
            print(f'Wideband sweep configuration:')
            print(f'  RF band: {rfmin/1e6:.1f} - {rfmax/1e6:.1f} MHz')
            print(f'  Sweep range: {fmin/1e6:.1f} - {fmax/1e6:.1f} MHz ({bandwidth_hz/1e6:.1f} MHz)')
            print(f'  Num tones: {num_tones}, sweep points: {sweep_points}')
            print(f'  Total points: {num_tones * sweep_points}')

        # Configure tones
        self.set_tone_frequencies(center_freqs, autosync=autosync, mrst=mrst,
                                  compensate_rx_ticks=compensate_rx_ticks)
        self.set_tone_phases(tone_phases, autosync=autosync, mrst=mrst)

        if isinstance(tone_powers_dbm, str) and tone_powers_dbm == 'auto':
            # Maximum power/dynamic-range: set unit amplitudes first, then maximise
            self.set_tone_amplitudes(np.ones(num_tones))
            result = self.maximise_tx_power(
                reference_plane=reference_plane,
                rx_policy=tx_rx_policy,
                dac_headroom_db=dac_headroom_db,
                dac_saturation_threshold=dac_saturation_threshold,
                adc_headroom_db=adc_headroom_db,
                filterbank_headroom_db=filterbank_headroom_db,
                atten_step_db=atten_step_db,
                compression_check=compression_check,
                compression_headroom_db=tx_compression_headroom_db)
            if verbose:
                print(f'  Auto TX power: maximise_tx_power() -> {result}')
        elif tone_powers_dbm is not None:
            powers = np.broadcast_to(np.atleast_1d(tone_powers_dbm), num_tones).copy()
            if verbose:
                print(f'  Setting tone powers: {tone_powers_dbm} dBm at {reference_plane} '
                      f'(optimise_dynamic_range={optimise_tx_dynamic_range})')
            stp_response = self.set_tone_powers(powers,
                                reference_plane=reference_plane,
                                optimise_dynamic_range=optimise_tx_dynamic_range,
                                rx_policy=tx_rx_policy,
                                headroom_db=dac_headroom_db,
                                dac_saturation_threshold=dac_saturation_threshold,
                                adc_headroom_db=adc_headroom_db,
                                filterbank_headroom_db=filterbank_headroom_db,
                                verbose=verbose)
            if stp_response.get('status') != 'success':
                raise RuntimeError(
                    f"Failed to set tone powers: {stp_response.get('message', 'unknown error')}")
            if verbose:
                print(f'  set_tone_powers(): {stp_response.get("status")}')
        else:
            # tone_powers_dbm is None: leave tone amplitudes untouched
            if verbose:
                print(f'  tone_powers_dbm=None: leaving existing tone amplitudes unchanged')

        # # Check for saturation/overflow before sweeping and attempt to fix
        # outps = self.check_output_saturation()
        # inps = self.check_input_saturation()
        # dspof = self.check_dsp_overflow()

        # if outps['result']:
        #     if verbose:
        #         print(f'  DAC saturation detected — attempting fix...')
        #     self.fix_dac_saturation()
        #     outps = self.check_output_saturation()
        #     if outps['result']:
        #         raise RuntimeError(
        #             f"DAC saturation persists. Reduce tone_powers_dbm or num_tones.")
        # if inps['result']:
        #     if verbose:
        #         print(f'  ADC saturation detected — attempting fix...')
        #     self.fix_adc_saturation()
        #     inps = self.check_input_saturation()
        #     if inps['result']:
        #         raise RuntimeError(
        #             f"ADC saturation persists. Reduce tone_powers_dbm or num_tones.")
        # if dspof['result']:
        #     if verbose:
        #         print(f'  DSP overflow detected — attempting fix...')
        #     self.fix_dsp_overflow()
        #     dspof = self.check_dsp_overflow()
        #     if dspof['result']:
        #         raise RuntimeError(
        #             f"DSP overflow persists. Reduce tone_powers_dbm or num_tones.")

        # Optimise RX gain: maximise ADC power and PFB FFT shift
        if optimise_rx_gain is None:
            # rx_policy='maximise' already optimised the RX chain inside the
            # tone-power call above — except when no tone-power call was made
            # (tone_powers_dbm=None) or under internal loopback, where the
            # policy is downgraded and the loopback DSP-gain pass is needed.
            rx_done_by_policy = (tone_powers_dbm is not None
                                 and rx_policy == 'maximise'
                                 and not internal_loopback)
            optimise_rx_gain = not rx_done_by_policy
        if optimise_rx_gain:
            if internal_loopback:
                if verbose:
                    print('  Internal loopback enabled: optimising post-ADC DSP gain...')
                rx_result = self.maximise_rx_dsp_gain()
            else:
                if verbose:
                    print(f'  Optimising RX gain...')
                rx_result = self.maximise_rx_power(
                    headroom_db=adc_headroom_db,
                    atten_step_db=atten_step_db,
                    rts_as_saturation=rts_as_saturation,
                    compression_check=compression_check,
                    compression_headroom_db=rx_compression_headroom_db)
            if verbose:
                operation = ('maximise_rx_dsp_gain' if internal_loopback
                             else 'maximise_rx_power')
                print(f'  {operation}() -> {rx_result["status"]}')

        # ADC calibration management before sweep
        # ADC calibration: always frozen before sweep, left frozen after
        if refresh_adc_cal:
            # Full refresh: unfreeze, settle, freeze
            if verbose:
                print(f'  Refreshing ADC calibration...')
            self.set_cal_freeze(False)
            if verbose:
                print(f'  Waiting for ADC calibration to settle...')
            time.sleep(2.0)
            if verbose:
                print(f'  Freezing calibration...')
            self.set_cal_freeze(True)
        else:
            # Ensure frozen, settling first if needed
            if not self.get_cal_freeze():
                if verbose:
                    print(f'  Waiting for ADC calibration to settle...')
                time.sleep(2.0)
                if verbose:
                    print(f'  Freezing calibration...')
                self.set_cal_freeze(True)


        # Double check for saturation/overflow before sweeping and attempt to fix
        outps = self.check_output_saturation()
        dspof = self.check_dsp_overflow()
        inps = None
        if internal_loopback:
            if verbose:
                print('  Internal loopback enabled: skipping ADC saturation check')
        else:
            inps = self.check_input_saturation()

        if outps['result']:
            if verbose:
                print(f'  DAC saturation detected — attempting fix...')
            # Same margin the sweep asked maximise_tx_power for, or the fix
            # quietly resets the drive to the server's 1 dB default.
            self.fix_dac_saturation(
                headroom_db=dac_headroom_db,
                intermittent_backoff_db=intermittent_backoff_db,
                backoff_step_db=backoff_step_db)
            outps = self.check_output_saturation()
            if outps['result']:
                raise RuntimeError(
                    f"DAC saturation persists. Reduce tone_powers_dbm or num_tones.")
        if inps is not None and inps['result']:
            if verbose:
                print(f'  ADC saturation detected — attempting fix...')
            self.fix_adc_saturation(atten_step_db=atten_step_db,
                                    dsa_step_db=dsa_step_db,
                                    rts_as_saturation=rts_as_saturation)
            inps = self.check_input_saturation()
            if inps['result']:
                raise RuntimeError(
                    f"ADC saturation persists. Reduce tone_powers_dbm or num_tones.")
        if dspof['result']:
            if verbose:
                print(f'  DSP overflow detected — attempting fix...')
            self.fix_dsp_overflow()
            dspof = self.check_dsp_overflow()
            if dspof['result']:
                raise RuntimeError(
                    f"DSP overflow persists. Reduce tone_powers_dbm or num_tones.")


        # Perform the sweep
        response = self.perform_sweep(center_freqs, sweep_span,
                                      points=sweep_points,
                                      samples_per_point=samples_per_point,
                                      direction='up',
                                      autosync=autosync, setup_sync=setup_sync,
                                      mrst=mrst, setup_mrst=setup_mrst,
                                      compensate_rx_ticks=compensate_rx_ticks,
                                      settle_accumulations=settle_accumulations,
                                      chanmap_settle_accumulations=chanmap_settle_accumulations,
                                      compensate_filterbank=compensate_filterbank)
        
        if response['status'] != 'success':
            raise RuntimeError(f"Sweep failed: {response['message']}")

        # Wait for sweep to complete
        while True:
            p = self.get_sweep_progress()
            if verbose:
                print(f'Sweep progress: {100*p:.1f}%', end='\r', flush=True)
            if p == 1.0:
                break
            time.sleep(1.0)
        if verbose:
            print()  # Newline after progress

        # Get and parse the sweep data as a wideband sweep
        s = self.parse_wideband_sweep(self.get_sweep_data(),
                                      apply_phase_correction=apply_phase_correction)

        # Add wideband_sweep-specific metadata
        s['bandwidth_hz'] = bandwidth_hz
        s['center_freq_hz'] = center_freq_hz
        s['step_size_hz'] = step_size_hz
        s['num_tones_used'] = num_tones
        s['sweep_points_per_tone'] = sweep_points
        s['settle_accumulations'] = int(settle_accumulations)
        s['chanmap_settle_accumulations'] = int(chanmap_settle_accumulations)
        s['tone_powers_dbm'] = self.get_tone_powers(reference_plane=reference_plane) if tone_powers_dbm is not None else None
        s['tone_powers_reference_plane'] = reference_plane

        return s


    def set_tones_helper(self, freqs, amps=None, phases=None, powers_dbm=None,
                         autosync=False, mrst=False, compensate_rx_ticks=0):
        """
        Convenience method: set frequencies, powers/amplitudes, and phases in one call.

        Checks for multiple tones mapping to the same FFT bin and warns the user.
        When using amplitudes (not powers_dbm), automatically scales per-bin
        amplitudes so that the sum per bin does not exceed 1.0.

        Args:
            freqs: Tone frequencies in Hz.
            amps: LO amplitude scales (0 to 1.0). Ignored if powers_dbm is provided.
            phases: Phase offsets in radians. Defaults to Newman phases if None.
            powers_dbm: Per-tone output power in dBm. If provided, overrides amps and
                        uses set_tone_powers() to apply calibrated power levels.
            autosync: If True, trigger a firmware sync (default False now under v7.10) after tone
                      frequency/amplitude/phase writes.
            compensate_rx_ticks: If non-zero, add a per-tone RX phase offset to
                      cancel the RX-vs-TX path delay (307.2 MHz clock ticks) seen
                      when setting tones without a sync (autosync=False). Pass
                      14336 (the measured ~46.67 us delay) to enable.
        """
        import warnings

        if freqs is None or len(freqs) == 0:
            raise ValueError("Frequencies must be provided and cannot be empty.")
        freqs = np.atleast_1d(freqs)

        self.set_tone_frequencies(freqs, autosync=autosync, mrst=mrst,
                                  compensate_rx_ticks=compensate_rx_ticks)
        active_freqs = self.get_tone_frequencies()
        if phases is None:
            phases = self.generate_newman_phases(active_freqs)

        # Check for multiple tones per FFT bin
        detailed = self.get_tone_frequencies(detailed_output=True)
        tx_bins = np.array(detailed['tx']['filterbank_bins'])
        unique_bins, counts = np.unique(tx_bins, return_counts=True)
        shared_mask = counts > 1

        if np.any(shared_mask):
            # Build a descriptive warning
            lines = []
            for fft_bin, count in zip(unique_bins[shared_mask], counts[shared_mask]):
                idxs = np.nonzero(tx_bins == fft_bin)[0]
                tone_freqs = active_freqs[idxs]
                freq_strs = ', '.join(f'{f/1e6:.4f} MHz' for f in tone_freqs)
                lines.append(f'  FFT bin {fft_bin}: {count} tones (tones {idxs.tolist()}, freqs [{freq_strs}])')
            detail_str = '\n'.join(lines)
            warnings.warn(
                f'Multiple tones map to the same FFT bin. '
                f'Their amplitudes will add coherently in the PSB output.\n{detail_str}'
            )

        if powers_dbm is not None:
            if np.any(shared_mask):
                warnings.warn(
                    'Tones sharing FFT bins detected with powers_dbm mode. '
                    'Cannot automatically scale powers — the actual output '
                    'power per bin will be higher than requested due to '
                    'coherent addition. Consider separating these tones.'
                )
            self.set_tone_powers(powers_dbm, autosync=autosync, mrst=mrst)
        else:
            if amps is None:
                amps = np.ones_like(active_freqs)
            amps = np.atleast_1d(amps).copy()
            if len(amps) == len(freqs) and len(active_freqs) > len(freqs):
                try:
                    current_amps = self.get_tone_amplitudes()
                    amps = np.concatenate([amps, current_amps[len(freqs):]])
                except Exception:
                    amps = np.concatenate([
                        amps,
                        np.ones(len(active_freqs) - len(freqs), dtype=float)])
            if np.any(shared_mask):
                # Find the worst-case bin (highest amplitude sum) and scale
                # ALL tones uniformly so that bin stays <= 1.0.  This keeps
                # relative power constant across all tones.
                worst_scale = 1.0
                worst_bin = None
                for fft_bin, count in zip(unique_bins[shared_mask], counts[shared_mask]):
                    idxs = np.nonzero(tx_bins == fft_bin)[0]
                    bin_amp_sum = np.sum(amps[idxs])
                    if bin_amp_sum > 1.0:
                        scale_factor = 1.0 / bin_amp_sum
                        if scale_factor < worst_scale:
                            worst_scale = scale_factor
                            worst_bin = fft_bin
                if worst_scale < 1.0:
                    amps *= worst_scale
                    warnings.warn(
                        f'Scaled all tone amplitudes by {worst_scale:.4f} to '
                        f'keep per-bin sum <= 1.0 (worst-case bin {worst_bin})'
                    )
            self.set_tone_amplitudes(amps, autosync=autosync, mrst=mrst)
        self.set_tone_phases(phases, autosync=autosync, mrst=mrst)
        return

    def measure_path_group_delay(self,
                                 sweep_data=None,
                                 kid_frequencies=None,
                                 kid_q_factors=None,
                                 auto_mask_resonances=True,
                                 mask_hwhm_factor=50.0,
                                 median_filter_mhz=10.0,
                                 savgol_mhz=10.0,
                                 savgol_poly_order=3,
                                 save_to_config=False,
                                 save_to_csv=None,
                                 verbose=True,
                                 **sweep_kwargs):
        """
        Measure the full TX+RX path group delay across the band.

        Performs (or re-uses) a wideband sweep, computes the phase gradient
        (group delay) across the band, suppresses MKID resonance contributions,
        and returns a smooth group-delay vs frequency calibration.

        Filtering strategy
        ------------------
        1. **Phase derivative** — group delay is computed from
           ``np.gradient(unwrap(phase), freqs)``.

          2. **Resonance masking** — if ``kid_frequencies`` and ``kid_q_factors``
              are supplied, or if ``auto_mask_resonances`` is True and no
              explicit resonance list is supplied, frequency channels within
              ``mask_hwhm_factor`` × HWHM of each resonance are excluded from
              subsequent filtering.

        3. **Median filter** — a sliding median of width ``median_filter_mhz``
           is applied to the unmasked group-delay points.  This removes
           outliers and resonance-tail contributions.

        4. **Savitzky-Golay filter** — a Savitzky-Golay filter with window
           ``savgol_mhz`` and order ``savgol_poly_order`` produces the final
           smooth calibration.  Masked regions are filled by interpolation
           before filtering.

        Args:
            sweep_data (dict, optional): Existing wideband sweep dict (from
                ``wideband_sweep()``).  If None a new sweep is performed using
                ``**sweep_kwargs``.
            kid_frequencies (array-like, optional): Known MKID resonance
                frequencies in Hz.  Used with ``kid_q_factors`` to build
                frequency masks that exclude resonance regions.
            kid_q_factors (array-like, optional): Loaded Q factors (Ql) for
                each resonance in ``kid_frequencies``.  If scalar, the same
                value is used for all resonances.  Required if
                ``kid_frequencies`` is provided; defaults to 10 000 if omitted.
            auto_mask_resonances (bool): If True (default), automatically find
                MKID resonances in the supplied wideband sweep and mask them
                when ``kid_frequencies`` is not provided.
            mask_hwhm_factor (float): Half-width of the exclusion zone around
                each resonance, expressed as a multiple of the HWHM
                (= fr / (2 * Ql)).  Default 10 — catches the main Lorentzian
                body and near tails.
            median_filter_mhz (float): Width of the sliding median filter
                (MHz).  Default 20 MHz.
            savgol_mhz (float): Window width of the Savitzky-Golay filter
                (MHz).  Default 20 MHz.
            savgol_poly_order (int): Polynomial order of the Savitzky-Golay
                filter.  Default 3.
            save_to_config (bool): If True, write the calibration to a CSV
                file and set ``rf_frontend.path_group_delay_ns`` in the
                config to the CSV basename so that ``push_config()`` will
                transfer it.  Uses ``save_to_csv`` as the filename, or
                ``path_group_delay.csv`` by default.
            save_to_csv (str, optional): If a file path is given, write a
                two-column CSV (``freq_hz,tau_ns``) to that path.  When
                combined with ``save_to_config``, also updates the config.
            verbose (bool): Print progress and summary.  Default True.
            **sweep_kwargs: Passed to ``wideband_sweep()`` when ``sweep_data``
                is None.

        Returns:
            dict with keys:
                ``'frequencies'``: 1-D array of frequencies (Hz).
                ``'tau_ns'``: 1-D array of smooth group delay values (ns).
                ``'tau_ns_raw'``: 1-D array of raw (unfiltered) group delay (ns).
                ``'mask'``: boolean array, True where data was included.
                ``'sweep_data'``: the sweep dict used (new or supplied).
        """
        import numpy as np
        import warnings
        try:
            from scipy.ndimage import median_filter as nd_median_filter
            from scipy.signal import savgol_filter
        except ImportError:
            nd_median_filter = None
            savgol_filter = None

        # --- acquire sweep data -------------------------------------------------
        if sweep_data is None:
            if verbose:
                print('measure_path_group_delay: performing wideband sweep...')
            sweep_data = self.wideband_sweep(verbose=verbose, **sweep_kwargs)

        freqs = np.asarray(sweep_data['sweep_f'], dtype=float).ravel()
        s21 = (np.asarray(sweep_data['sweep_i'], dtype=float).ravel() +
               1j * np.asarray(sweep_data['sweep_q'], dtype=float).ravel())

        # Sort by frequency (wideband sweep may have tiled segments)
        order = np.argsort(freqs)
        freqs = freqs[order]
        s21 = s21[order]

        n_pts = len(freqs)

        # --- raw group delay from phase gradient --------------------------------
        phase = np.unwrap(np.angle(s21))
        dphase_df = np.gradient(phase, freqs)
        tau_ns_raw = -dphase_df / (2.0 * np.pi) * 1e9

        # --- resonance mask -----------------------------------------------------
        mask = np.ones(n_pts, dtype=bool)  # True = include

        if kid_frequencies is None and auto_mask_resonances:
            try:
                from ..peak_finder import find_mkid_resonances

                auto_resonances = find_mkid_resonances(freqs, s21)
                if auto_resonances:
                    kid_frequencies = np.array(
                        [res.frequency for res in auto_resonances], dtype=float)
                    kid_q_factors = np.array([
                        1e4 if res.q_factor is None or not np.isfinite(res.q_factor)
                        else max(float(res.q_factor), 1.0)
                        for res in auto_resonances
                    ], dtype=float)
                    if verbose:
                        print(f'  Auto resonance masking: found {len(kid_frequencies)} resonances')
                elif verbose:
                    print('  Auto resonance masking: found no resonances; leaving sweep unmasked')
            except Exception as exc:
                warnings.warn(
                    f'Automatic resonance masking failed; proceeding without masking: {exc}')

        if kid_frequencies is not None:
            kid_frequencies = np.atleast_1d(np.asarray(kid_frequencies, dtype=float))
            if kid_q_factors is None:
                q_arr = np.full(len(kid_frequencies), 1e4)
            else:
                q_arr = np.broadcast_to(
                    np.atleast_1d(np.asarray(kid_q_factors, dtype=float)),
                    kid_frequencies.shape).copy()

            for fr, Ql in zip(kid_frequencies, q_arr):
                hwhm = fr / (2.0 * max(Ql, 1.0))
                half_width = mask_hwhm_factor * hwhm
                mask &= ~((freqs >= fr - half_width) & (freqs <= fr + half_width))

            n_masked = np.sum(~mask)
            if verbose:
                print(f'  Resonance masking: excluded {n_masked} of {n_pts} points '
                      f'({100*n_masked/n_pts:.1f}%) around {len(kid_frequencies)} resonances')

        # --- median filter on included data ------------------------------------
        tau_ns_work = tau_ns_raw.copy()
        included_idx = np.where(mask)[0]

        if len(included_idx) < 3:
            raise RuntimeError(
                f'Too few unmasked points ({len(included_idx)}) for smoothing. '
                f'Reduce mask_hwhm_factor.')

        # Compute filter kernels in points. Boundary handling below avoids
        # flat endpoint padding, which biases the filtered delay at both ends.
        freq_span_mhz = (freqs[-1] - freqs[0]) / 1e6 if n_pts > 1 else 0.0
        pts_per_mhz = n_pts / freq_span_mhz if freq_span_mhz > 0 else 0.0
        med_kernel = 0
        savgol_window = 0

        if pts_per_mhz > 0 and median_filter_mhz > 0:
            med_kernel = max(3, int(round(pts_per_mhz * median_filter_mhz)))
            if med_kernel % 2 == 0:
                med_kernel += 1

        if (savgol_filter is not None and pts_per_mhz > 0
                and n_pts > savgol_poly_order + 2):
            savgol_window = max(savgol_poly_order + 2,
                                int(round(pts_per_mhz * savgol_mhz)))
            if savgol_window % 2 == 0:
                savgol_window += 1
            savgol_window = min(savgol_window,
                                n_pts if n_pts % 2 == 1 else n_pts - 1)

        if n_pts > 1 and med_kernel >= 3 and len(included_idx) > med_kernel:
            vals = tau_ns_work[included_idx]
            if nd_median_filter is not None:
                filtered_vals = nd_median_filter(
                    vals, size=med_kernel, mode='reflect')
            else:
                half = med_kernel // 2
                padded = np.pad(vals, (half, half), mode='reflect')
                half = med_kernel // 2
                filtered_vals = np.empty_like(vals)
                for i in range(len(vals)):
                    window = padded[i:i + 2 * half + 1]
                    filtered_vals[i] = np.median(window)
            tau_ns_work[included_idx] = filtered_vals
            if verbose:
                print(f'  Median filter: kernel {med_kernel} points '
                      f'({med_kernel/pts_per_mhz:.1f} MHz)')

        # --- interpolate across masked regions before savgol --------------------
        tau_for_savgol = tau_ns_work.copy()
        excluded_idx = np.where(~mask)[0]
        if len(excluded_idx) > 0:
            tau_for_savgol[excluded_idx] = np.interp(
                freqs[excluded_idx],
                freqs[included_idx],
                tau_ns_work[included_idx])

        # --- Savitzky-Golay filter ---------------------------------------------
        if savgol_window >= savgol_poly_order + 2:
            tau_ns_smooth = savgol_filter(
                tau_for_savgol,
                savgol_window,
                savgol_poly_order,
                mode='interp')

            if verbose:
                print(f'  Savitzky-Golay filter: window {savgol_window} points '
                      f'({savgol_window/pts_per_mhz:.1f} MHz), order {savgol_poly_order}')
        else:
            tau_ns_smooth = tau_for_savgol
            if verbose:
                print('  Savitzky-Golay filter: skipped (scipy not available or too few points)')

        if verbose:
            tau_mean = float(np.mean(tau_ns_smooth))
            tau_min = float(np.min(tau_ns_smooth))
            tau_max = float(np.max(tau_ns_smooth))
            print(f'  Smoothed group delay: '
                  f'τ = {tau_mean:.2f} ns (range {tau_min:.2f}–{tau_max:.2f} ns)')

        result = {
            'frequencies': freqs,
            'tau_ns': tau_ns_smooth,
            'tau_ns_raw': tau_ns_raw,
            'mask': mask,
            'sweep_data': sweep_data,
        }

        # --- save to CSV --------------------------------------------------------
        # When save_to_config is True but no CSV path given, generate one
        # automatically so we don't bloat the config with huge inline arrays.
        if save_to_csv is None and save_to_config:
            import os
            os.makedirs(self.cal_dir, exist_ok=True)
            save_to_csv = os.path.join(self.cal_dir, 'path_group_delay.csv')

        if save_to_csv is not None:
            import csv, os
            save_to_csv = os.path.abspath(save_to_csv)
            with open(save_to_csv, 'w', newline='') as csvfile:
                writer = csv.writer(csvfile)
                writer.writerow(['freq_hz', 'tau_ns'])
                for f, tau in zip(freqs, tau_ns_smooth):
                    writer.writerow([f'{f:.3f}', f'{tau:.6f}'])
            if verbose:
                print(f'  Saved group delay calibration to {save_to_csv}')
            if save_to_config and self.config is not None:
                # Store the local path so _resolve_local_cal_path can find it;
                # push_config rewrites it to the server-relative form.
                self.config.setdefault('rf_frontend', {})['path_group_delay_ns'] = save_to_csv
                self.config_raw_text = None
                basename = os.path.basename(save_to_csv)
                with open(save_to_csv) as f:
                    self.calibration_files[basename] = f.read()
                if verbose:
                    print(f'  Config rf_frontend.path_group_delay_ns set to "{save_to_csv}"')

        return result

    def save_path_group_delay_calibration(self, group_delay, frequencies=None,
                                          filename='path_group_delay.csv',
                                          update_config=True, verbose=True):
        """Write a path-group-delay calibration CSV into ``self.cal_dir``.

        Args:
            group_delay: Either a result dict from ``measure_path_group_delay()``
                or a 1-D array of ``tau_ns`` values.
            frequencies: 1-D array of frequencies in Hz when ``group_delay`` is
                not a result dict.
            filename: Output CSV filename or path. Relative paths are written
                inside ``self.cal_dir``.
            update_config: If True (default), update
                ``rf_frontend.path_group_delay_ns`` in the in-memory config and
                cache the file contents for ``save_config()`` / ``push_config()``.
            verbose: Print status messages.

        Returns:
            Absolute path to the written calibration CSV.
        """
        import csv
        import os

        if isinstance(group_delay, dict):
            if frequencies is None:
                frequencies = group_delay.get('frequencies')
            tau_ns = group_delay.get('tau_ns')
        else:
            tau_ns = group_delay

        if frequencies is None:
            raise ValueError('frequencies must be provided when group_delay is not a result dict')

        frequencies = np.asarray(frequencies, dtype=float).ravel()
        tau_ns = np.asarray(tau_ns, dtype=float).ravel()
        if frequencies.shape != tau_ns.shape:
            raise ValueError('frequencies and group delay arrays must have the same shape')

        if os.path.isabs(filename):
            save_to_csv = filename
        else:
            os.makedirs(self.cal_dir, exist_ok=True)
            save_to_csv = os.path.join(self.cal_dir, filename)
        save_to_csv = os.path.abspath(save_to_csv)
        os.makedirs(os.path.dirname(save_to_csv), exist_ok=True)

        with open(save_to_csv, 'w', newline='') as csvfile:
            writer = csv.writer(csvfile)
            writer.writerow(['freq_hz', 'tau_ns'])
            for freq_hz, tau_val in zip(frequencies, tau_ns):
                writer.writerow([f'{freq_hz:.3f}', f'{tau_val:.6f}'])

        basename = os.path.basename(save_to_csv)
        with open(save_to_csv) as f:
            self.calibration_files[basename] = f.read()

        if update_config:
            if self.config is None:
                raise RuntimeError('No config loaded; cannot update rf_frontend.path_group_delay_ns')
            self.config.setdefault('rf_frontend', {})['path_group_delay_ns'] = save_to_csv
            self.config_raw_text = None
            if verbose:
                print(f'Config rf_frontend.path_group_delay_ns set to "{save_to_csv}"')

        if verbose:
            print(f'Saved path group delay calibration to {save_to_csv}')
            print('Use push_config() to persist this calibration on the RFSoC.')

        return save_to_csv


    @staticmethod
    def _overlapping_tone_groups(sweep_f):
        """Return connected groups of tone columns whose sweep ranges overlap."""
        sf = np.atleast_2d(np.asarray(sweep_f, dtype=float))
        intervals = []
        for tone in range(sf.shape[1]):
            finite = sf[:, tone][np.isfinite(sf[:, tone])]
            if finite.size == 0:
                continue
            lo = float(np.min(finite))
            hi = float(np.max(finite))
            intervals.append((lo, hi, tone))

        if len(intervals) < 2:
            return []

        intervals.sort(key=lambda item: (item[0], item[1], item[2]))
        groups = []
        group = [intervals[0][2]]
        group_hi = intervals[0][1]

        for lo, hi, tone in intervals[1:]:
            if lo <= group_hi:
                group.append(tone)
                group_hi = max(group_hi, hi)
            else:
                if len(group) > 1:
                    groups.append(group)
                group = [tone]
                group_hi = hi

        if len(group) > 1:
            groups.append(group)
        return groups

    @staticmethod
    def _select_overlapping_targeted_resonances(per_tone, sweep_f):
        """Assign ordered candidates across overlapping targeted sweep columns.

        This only resolves the simple common case: an overlap group of N tones
        where every tone found exactly N ordered resonances.  Then the
        lower-frequency tone center gets the lower-frequency candidate, etc.
        More ambiguous doubles/triples are left in place and flagged normally.
        """
        sf = np.atleast_2d(np.asarray(sweep_f, dtype=float))
        selected = [list(results) for results in per_tone]
        resolved_tones = set()

        centers = []
        for tone in range(sf.shape[1]):
            finite = sf[:, tone][np.isfinite(sf[:, tone])]
            center = float(np.median(finite)) if finite.size else float(tone)
            centers.append(center)

        for group in ReadoutClient._overlapping_tone_groups(sf):
            n_group = len(group)
            if not all(len(per_tone[tone]) == n_group for tone in group):
                continue
            ordered_tones = sorted(group, key=lambda tone: (centers[tone], tone))
            for rank, tone in enumerate(ordered_tones):
                selected[tone] = [per_tone[tone][rank]]
                resolved_tones.add(tone)

        return selected, sorted(resolved_tones)


    def find_resonances(self, sweep_data=None, mode='auto',
                        data_format='log_magnitude',
                        filter_params=None, finder_params=None,
                        save_filename=None, save_resonances=True,
                        save_txt=False, save_csv=False, **kwargs):
        """
        Find MKID resonances in sweep data using the peak_finder module.

                Supports three modes:
                        - 'auto': infers the sweep type from parsed sweep metadata/shape.
                        - 'wideband': searches the full concatenated sweep trace for all
                            resonances (default, for wideband_sweep data).
                        - 'targeted': searches within each tone's individual sweep for
                            resonances. Returns per-tone results and flags tones with
                            multiple resonances (doubles/triples).

        Effective defaults:
            Targeted mode, used for per-tone sweeps, passes the raw
            ``FilterParams()`` / ``PeakFinderParams()`` defaults unless you
            override them:

            - no filtering:
              ``highpass_edge=0.0``, ``lowpass_edge=1.0``,
              ``median_kernel_size=1``.
            - dip finding in ``log_magnitude``:
              ``peak_direction=-1`` means resonances are negative-going dips.
            - enabled peak constraints:
              ``prominence_min=1.0`` dB, ``prominence_max=100.0`` dB,
              ``width_min=100.0`` Hz, ``width_max=10_000_000.0`` Hz,
              ``distance_value=1000.0`` Hz.
            - disabled constraints:
              height and threshold are ignored unless their ``*_enabled``
              fields are set true.

            Wideband mode intentionally uses more conservative defaults tuned
            for SOUK wideband sweeps: log-magnitude with highpass 0.0001 /
            lowpass 0.5, dips over the usable 400 MHz-2100 MHz band,
            prominence 1-100 dB, width 1 kHz-500 kHz, and 1 kHz minimum
            spacing.

            Useful tuning patterns for a targeted sweep that visibly contains
            one dip per tone:

            - shallow dip: lower the prominence, for example
              ``finder_params={'prominence_min': 0.2}``.
            - narrow or broad dip being filtered out by width: set
              ``width_min`` / ``width_max`` in Hz, or temporarily use
              ``finder_params={'width_enabled': False}`` to see candidates.
            - one isolated resonance per sub-sweep: distance is rarely useful,
              so ``finder_params={'distance_enabled': False}`` can simplify
              debugging.
            - if the magnitude dip is weak but phase is sharp, try
              ``data_format='unwrapped_phase'`` or ``'group_delay'`` with
              ``peak_direction`` adjusted for the feature sign.

            Example::

                client.find_resonances(
                    sweep,
                    mode='targeted',
                    finder_params={
                        'prominence_min': 0.2,
                        'width_enabled': False,
                        'distance_enabled': False,
                    },
                )

        Args:
            sweep_data (dict, optional): Sweep data dictionary with keys
                'sweep_f', 'sweep_i', 'sweep_q'. If None, performs a new
                wideband_sweep (for mode='wideband' or mode='auto') or raises
                an error (for mode='targeted').
            mode (str): 'auto', 'wideband', or 'targeted'.
            data_format (str): Analysis format for peak finding. One of:
                'lin_magnitude', 'log_magnitude', 'phase', 'unwrapped_phase',
                'group_delay', 'complex_gradient'. Default is 'log_magnitude'.
            filter_params: FilterParams instance or dict using exact keys:
                ``highpass_edge``, ``lowpass_edge``, ``median_kernel_size``.
            finder_params: PeakFinderParams instance or dict using exact keys:
                ``prominence_enabled``, ``prominence_min``,
                ``prominence_max``, ``width_enabled``, ``width_min``,
                ``width_max``, ``distance_enabled``, ``distance_value``,
                ``height_enabled``, ``height_min``, ``height_max``,
                ``threshold_enabled``, ``threshold_min``, ``threshold_max``,
                ``peak_direction``, ``max_num_peaks``, ``f_low``,
                ``f_high``. Dicts override individual defaults. Dict aliases
                such as ``min_height`` are not accepted; use the exact field
                name such as ``height_min`` and set the matching
                ``*_enabled`` field when needed.
            save_filename (str, optional): If given, the found resonances are
                written to file(s) using the same formats as the MKID finder
                app's Save/Export button. The extension is replaced per format,
                so one base name can emit several files. None (default) skips
                saving. The same thing is available on the returned object via
                ``result.save(filename, ...)``.
            save_resonances (bool): Write ``<name>.resonances`` (full table:
                ID, frequency, linewidth, Qr, Qc, Qi, dip depth). Default True.
            save_txt (bool): Write ``<name>.txt`` KIDLAB toneslist. Default
                False.
            save_csv (bool): Write ``<name>.csv`` (ID, frequency). Default
                False.
            **kwargs: Passed to wideband_sweep if sweep_data is None.

        Returns:
            ResonanceSearchResult for all modes. It is list-like over all
            ResonanceResult objects, so existing wideband-style usage such as
            ``len(result)``, ``for r in result``, and ``result[:5]`` still
            works. It also supports dict-style access to:
                'mode': resolved search mode, 'wideband' or 'targeted'.
                'per_tone': list of lists. In wideband mode this has one
                    entry containing the single concatenated-trace result.
                'all_resonances': flat list of all ResonanceResult objects.
                'flagged_tones': tone indices with >1 resonance after simple
                    overlap resolution.
                'num_tones': total number of tones in the sweep metadata.
        """
        from ..peak_finder import (
            find_mkid_resonances, FilterParams, PeakFinderParams,
            ResonanceSearchResult, wideband_resonance_search_params,
        )

        if mode == 'auto':
            if sweep_data is None:
                mode = 'wideband'
            elif sweep_data.get('wideband_sweep', False):
                mode = 'wideband'
            else:
                sweep_f = np.atleast_2d(sweep_data['sweep_f'])
                mode = 'wideband' if sweep_f.shape[0] == 1 else 'targeted'

        if mode == 'wideband':
            if sweep_data is None:
                sweep_data = self.wideband_sweep(**kwargs)

            frequencies = np.ravel(sweep_data['sweep_f'])
            s21_complex = (np.ravel(sweep_data['sweep_i'])
                           + 1j * np.ravel(sweep_data['sweep_q']))
            filter_params, finder_params = wideband_resonance_search_params(
                frequencies, filter_params=filter_params,
                finder_params=finder_params)

            results = find_mkid_resonances(
                frequencies=frequencies,
                s21_complex=s21_complex,
                data_format=data_format,
                filter_params=filter_params,
                finder_params=finder_params,
            )
            num_tones = int(sweep_data.get(
                'num_tones_used', sweep_data.get('num_tones', 1)))

            result = ResonanceSearchResult(
                mode='wideband',
                all_resonances=results,
                per_tone=[results],
                flagged_tones=[],
                num_tones=num_tones,
            )

        elif mode == 'targeted':
            if isinstance(filter_params, dict):
                filter_params = FilterParams(**filter_params)
            if isinstance(finder_params, dict):
                finder_params = PeakFinderParams(**finder_params)

            if sweep_data is None:
                raise ValueError(
                    "sweep_data must be provided for mode='targeted'. "
                    "Use parse_sweep_data() output (shape: N_points x N_tones).")

            sf = np.atleast_2d(sweep_data['sweep_f'])
            si = np.atleast_2d(sweep_data['sweep_i'])
            sq = np.atleast_2d(sweep_data['sweep_q'])

            if sf.shape[0] == 1:
                raise ValueError(
                    "Targeted mode requires per-tone sweep data "
                    "(shape N_points x N_tones), not wideband.")

            _, n_tones = sf.shape
            per_tone_raw = []

            for t in range(n_tones):
                f_tone = sf[:, t]
                z_tone = si[:, t] + 1j * sq[:, t]

                results = find_mkid_resonances(
                    frequencies=f_tone,
                    s21_complex=z_tone,
                    data_format=data_format,
                    filter_params=filter_params,
                    finder_params=finder_params,
                )
                per_tone_raw.append(results)

            per_tone, _ = self._select_overlapping_targeted_resonances(
                per_tone_raw, sf)

            all_resonances = []
            flagged_tones = []
            for t, results in enumerate(per_tone):
                all_resonances.extend(results)
                if len(results) == 0:
                    print(f'Warning: no resonances found in tone {t} sweep.')

                if len(results) > 1:
                    flagged_tones.append(t)

            all_resonances.sort(key=lambda r: r.frequency)

            result = ResonanceSearchResult(
                mode='targeted',
                all_resonances=all_resonances,
                per_tone=per_tone,
                flagged_tones=flagged_tones,
                num_tones=n_tones,
            )

        else:
            raise ValueError(
                f"Unknown mode '{mode}'. Use 'auto', 'wideband', or 'targeted'.")

        if save_filename is not None:
            written = result.save(
                save_filename, save_resonances=save_resonances,
                save_txt=save_txt, save_csv=save_csv)
            print(f"Resonances saved to: {', '.join(written)}")

        return result

    def find_resonance_frequencies(self, sweep_data, only_first=True,**kwargs):
        """
        Convenience method to get just the resonance frequencies.
        
        Args:
            sweep_data: Optional sweep data dict. If None, performs a sweep.
            only_first: If True (default), return only the first found resonance per tone but 
                        if no resonance found for a tone, return the frequency from the sweep info dict.
                        If False, return all found resonances in a flat list.
            **kwargs: Passed to find_resonances.
        
        Returns:
            np.ndarray: Array of resonance frequencies in Hz.
                For targeted sweeps this is the flattened
                ``all_resonances`` frequency list.
        """
        resonances = self.find_resonances(sweep_data, **kwargs)

        if only_first:
            if hasattr(resonances, 'per_tone'):
                resonances = resonances.per_tone
            elif isinstance(resonances, dict):
                resonances = resonances['per_tone']

            freqs= []

            for i,p in enumerate(resonances):
                if len(p) == 0:
                    freqs.append(sweep_data['info']['tones']['frequencies_hz'][i])
                else:
                    freqs.append(p[0].frequency)
            return np.array(freqs)
        
        else:
            if hasattr(resonances, 'all_resonances'):
                resonances = resonances.all_resonances
            elif isinstance(resonances, dict):
                resonances = resonances['all_resonances']

            return np.array([r.frequency for r in resonances])


    def open_kid_finder_app(self, sweep_data=None, sweep_file=None, prompt_save=False):
        """
        Launch the KID Finder App GUI with the given sweep data.
        Args:
            sweep_data: Sweep data dictionary (as returned by wideband_sweep or parse_sweep_data).
            sweep_file: Path to a sweep .npy file. If not provided and sweep_data is given, a temp file is used.
            prompt_save: If True and sweep_data is given, prompt the user to save the file instead of using a temp file.
        """
        import subprocess, sys, tempfile, os
        import numpy as np
        from pathlib import Path

        if sweep_file is None and sweep_data is not None:
            if prompt_save:
                # Prompt user for save location (simple CLI prompt)
                out_path = input("Enter filename to save sweep data (or leave blank for temp file): ").strip()
                if out_path:
                    np.save(out_path, sweep_data)
                    sweep_file = out_path
                else:
                    tmp = tempfile.NamedTemporaryFile(suffix='.npy', delete=False)
                    np.save(tmp.name, sweep_data)
                    sweep_file = tmp.name
            else:
                tmp = tempfile.NamedTemporaryFile(suffix='.npy', delete=False)
                np.save(tmp.name, sweep_data)
                sweep_file = tmp.name
        elif sweep_file is None:
            raise ValueError("Must provide either sweep_data or sweep_file.")

        # Find the mkid_finder_app.py script location
        app_path = Path(__file__).parent.parent / "mkid_finder_app.py"
        if not app_path.exists():
            raise FileNotFoundError(f"Could not find mkid_finder_app.py at {app_path}")

        # Launch the app with the sweep file as argument
        cmd = [sys.executable, str(app_path), str(sweep_file)]
        try:
            subprocess.Popen(cmd)
        except Exception as e:
            print(f"Failed to launch KID Finder App: {e}")
            raise




if __name__=='__main__':
    import argparse
    parser = argparse.ArgumentParser(description="SOUK MKID readout client")
    parser.add_argument(
        "config",
        help="Path to config YAML file.",
    )
    args = parser.parse_args()

    client = ReadoutClient(config_file=args.config)
    print('Starting triggered stream...')
    client.enable_triggered_stream()
    try:
        client.receive_triggered_stream()
    except KeyboardInterrupt:
        pass
    except Exception as e:
        print(f"Error receiving triggered stream data: {e}")
    finally:
        pass
    sys.exit(0)

"""
# Example usage
client = ReadoutClient(config_file='config/config.yaml')

# Get a parameter
sample_rate_hz = client.get_parameter('sample_rate_hz')
print(f"Sample rate, Hz: {sample_rate_hz}")

# Set a parameter
set_result = client.set_parameter('nyquist_zone', 2)
print(f"Set result: {set_result}")

# Initialize the firmware
initialize_result = client.initialize_firmware()
print(f"Initialize firmware result: {initialize_result}")

# Enable continuous streaming
enable_stream_result = client.enable_stream()
print(f"Enable stream result: {enable_stream_result}")

# Disable continuous streaming
disable_stream_result = client.disable_stream()
print(f"Disable stream result: {disable_stream_result}")

# Enable triggered streaming
enable_triggered_stream_result = client.enable_triggered_stream()
print(f"Enable triggered stream result: {enable_triggered_stream_result}")

# Disable triggered streaming
disable_triggered_stream_result = client.disable_triggered_stream()
print(f"Disable triggered stream result: {disable_triggered_stream_result}")

# Perform a retune
retune_result = client.perform_retune(1.5e9, 1e6, 101, 10)
print(f"Retune result: {retune_result}")

# Stream a finite number of samples
client.get_samples(10)

# Cancel tasks
cancel_result = client.cancel_tasks()
print(f"Cancel result: {cancel_result}")

"""
