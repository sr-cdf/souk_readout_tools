#!/usr/bin/env python3

"""
Readout server for MKID firmware

This server runs on the RFSoC ARM processor and provides an interface for external clients to interact with the firmware.

The server can be used to get and set parameters, initialize the firmware, enable and disable streaming, and perform sweeps and retuning.

The server should be run as a standalone script on the RFSoC ARM processor. It can be daemonized using the systemd service file provided.

Requires python3.8

Example usage:
    ssh rfsoc_host
    cd working_directory 
    sudo ~/py3.12-venv/bin/souk-readout-server
    
Author: Sam Rowe
Date: July 2024
Version: 1.2.0

"""



import asyncio, contextvars, functools
import atexit
import concurrent.futures
import gc
import threading
import copy
import datetime
import importlib.metadata
import json
import struct
import yaml
import socket
import os
import pwd
import shutil
import traceback
import sys
import numpy as np
import base64

from importlib.resources import files as importlib_files
from souk_readout_tools.config_utils import copy_template_config, check_config_keys
from souk_readout_tools.timing import get_timing_summary, get_timing_status, report_sync_readiness, unix_to_iso, format_duration_s, DEFAULT_ALIGN_TOL_S
from souk_readout_tools.server import tracking as tone_tracking
import argparse

import time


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


def _format_log_value(value):
    if value is None:
        return 'none'
    if isinstance(value, bool):
        return 'yes' if value else 'no'
    return str(value)


def _format_request_scalar(value, max_chars=48):
    """Format a single scalar for a request log line (short, one line)."""
    if isinstance(value, np.generic):
        value = value.item()
    if isinstance(value, float):
        return f'{value:.6g}'
    # Truncate long reprs (with an ellipsis) so request logs stay one line.
    text = _format_log_value(value)
    if len(text) > max_chars:
        text = text[:max_chars - 3] + '...'
    return text


def _format_request_value(value, max_items=4, max_chars=96):
    """Format any request value for logging, previewing arrays/lists/dicts
    compactly (shape, first few items, lengths) rather than dumping them."""
    if isinstance(value, np.ndarray):
        values = _format_request_value(
            value.ravel().tolist(), max_items=max_items, max_chars=max_chars)
        return f'array(shape={value.shape}, {values})'

    if isinstance(value, (list, tuple)):
        if not value:
            return '[]'
        preview = ', '.join(
            _format_request_scalar(item, max_chars=24)
            for item in value[:max_items]
        )
        if len(value) > max_items:
            preview += ', ...'
        return f'[{preview}] (len={len(value)})'

    if isinstance(value, dict):
        if not value:
            return '{}'
        keys = list(value.keys())
        preview = ', '.join(str(key) for key in keys[:max_items])
        if len(keys) > max_items:
            preview += ', ...'
        return f'{{{preview}}} (keys={len(keys)})'

    return _format_request_scalar(value, max_chars=max_chars)


def _format_request_log(message):
    """Build a one-line summary of an incoming request for the server log,
    showing only the fields that matter for the request type."""
    request = message.get('request')
    if request in ('get', 'set'):
        fields = [('param', message.get('param'))]
        if request == 'set' and 'value' in message:
            fields.append(('value', message.get('value')))
        for key in (
            'reference_plane',
            'optimise_dynamic_range',
            'rx_policy',
            'autosync',
            'mrst',
            'setup_mrst',
        ):
            if key in message:
                fields.append((key, message[key]))
        for key in sorted(k for k in message if k.startswith('force_')):
            fields.append((key, message[key]))
        details = ' '.join(
            f'{key}={_format_request_value(value)}'
            for key, value in fields
        )
        return f'{request} {details}'

    request_log_fields = {
        'get_info': ('sections',),
        'get_samples': ('num_samples', 'burst', 'sparse_read'),
        'get_accumulator_snapshots': ('tone_index', 'num_snapshots', 'fast'),
        'batch_accumulator_snapshots': ('tone_indices', 'num_snapshots'),
        'batch_adc_snapshots': ('num_snapshots',),
        'batch_dac_snapshots': ('num_snapshots',),
        'sweep': ('centers', 'spans', 'points', 'samples_per_point',
                  'settle_accumulations', 'chanmap_settle_accumulations',
                  'direction', 'autosync', 'setup_sync', 'mrst', 'setup_mrst', 'snap'),
        'retune': (
            'centers', 'spans', 'points', 'samples_per_point',
            'settle_accumulations', 'chanmap_settle_accumulations',
            'direction', 'method', 'autosync', 'setup_sync', 'mrst',
            'setup_mrst', 'snap'),
        'refresh_adc_cal': ('adc_cal_settle_time',),
        'enable_modulation': ('mod_indices', 'samples_per_point', 'n_settle',
                              'buffer_reuse_delay_accs', 'autosync', 'setup_sync',
                              'mrst', 'setup_mrst', 'compensate_filterbank'),
        'update_modulation': ('on_map_change', 'buffer_reuse_delay_accs',
                              'autosync', 'mrst'),
        'recenter_modulation': ('buffer_reuse_delay_accs', 'autosync', 'mrst'),
        'enable_fw_modulation': ('mod_indices', 'n_dwell', 'n_settle', 'mode',
                                 'compensate_rx_ticks', 'force',
                                 'compensate_filterbank'),
        'update_fw_modulation': ('n_dwell', 'n_settle', 'mode', 'compensate_rx_ticks', 'force'),
        'recenter_fw_modulation': ('n_dwell', 'n_settle', 'mode', 'compensate_rx_ticks'),
        'set_fw_modulation_slot': ('slot',),
        'timed_sync_needed': ('align_tol_s',),
        'timed_sync_ready': ('target_unix_s', 'seconds_from_now'),
        'timed_sync_arm': ('target_unix_s', 'seconds_from_now', 'mrst', 'reload_tt', 'wait', 'force'),
        'timed_sync_check': ('resample_drift', 'align_tol_s'),
    }
    fields = [
        (key, message[key])
        for key in request_log_fields.get(request, ())
        if key in message
    ]
    if not fields:
        return _format_request_value(request)
    details = ' '.join(
        f'{key}={_format_request_value(value)}'
        for key, value in fields
    )
    return f'{request} {details}'


def _request_bool(value, default=False):
    """Parse bool-like JSON request values, including common string forms."""
    if value is None:
        return default
    if isinstance(value, bool):
        return value
    if isinstance(value, str):
        text = value.strip().lower()
        if text in ('false', 'no', 'off', '0', ''):
            return False
        if text in ('true', 'yes', 'on', '1'):
            return True
    return bool(value)


def _server_log(message, source='general'):
    print(f'server:{source}: {message}', flush=True)


def _server_log_fields(title, fields, source='general'):
    _server_log(title, source=source)
    for label, value in fields:
        _server_log(f'  {label}: {_format_log_value(value)}', source=source)


def _format_socket_name(sockname):
    if isinstance(sockname, tuple) and len(sockname) >= 2:
        return f'{sockname[0]}:{sockname[1]}'
    return str(sockname)


#STREAM FLAGS 
FLAG_SERVER_REQUEST = 0
FLAG_SET_FREQS = 1
FLAG_SET_AMPS = 2
FLAG_SET_PHASES = 3
FLAG_CAL_FREEZE = 4
FLAG_5 = 5
FLAG_6 = 6
FLAG_7 = 7

# The ten unsigned header words that end every data frame (see prepare_frame).
_FRAME_HEADER = struct.Struct('<10I')


class _PublishedEvent(asyncio.Event):
    """An asyncio.Event that tells the server when it changes.

    Used for the stream flags and the stream / fw-modulation events, so that a
    stream loop running in its own process (stream_process.py) sees the change
    in its next frame. Does nothing more than a plain Event otherwise.
    """

    def __init__(self, server):
        super().__init__()
        self._server = server

    def set(self):
        super().set()
        self._server._publish_stream_state()

    def clear(self):
        super().clear()
        self._server._publish_stream_state()

# Frame producers drain their clients and hand control back to the event loop
# every few frames rather than every frame. Measured on the ARM at 1000 tones:
# drain + sleep(0) per frame costs ~83 us against a ~78 us frame, and that --
# not the accumulator read -- is what set the ~2950 frames/s ceiling. Capped so
# the unflushed backlog stays inside asyncio's 64 KiB high-water mark (past it
# drain() blocks and the saving is lost), and bounded in wall time so low
# sample rates stay responsive to commands.
#
# If you re-benchmark these, write to a REMOTE sink, not loopback: the identical
# pattern measured 78.4 us/frame over 127.0.0.1 and 96.1 us over the NIC, so a
# loopback bench flatters the result and over-predicts the achievable rate.
#
# Do NOT batch the frames into one write() per drain. It was tried and measured:
# it cuts the mean cost (96.1 -> 69.4 us/frame over the NIC) but concentrates it
# into a burst at the flush, which overruns the accumulation deadline. On
# hardware that cost one lost sample per flush -- 3000 Hz went 0.385% -> 15.0%
# loss and 3509 Hz 0.796% -> 13.0%, with one gap every ~7.5 frames against a
# batch of 8. The deadline is per accumulation, not per batch, so a lower
# average does not help if one iteration in eight is long.
STREAM_YIELD_MAX_FRAMES = 8
STREAM_YIELD_MAX_BYTES = 65536
STREAM_YIELD_MAX_SECONDS = 0.002

# A stream client that stays backed up this long is dropped rather than waited
# for (see _drain_stream_clients): a vanished peer never drains. The frame loop
# is paused while it waits, so this is also the longest a dead peer can stall
# every other client. 2 s dropped live captures during client disk stalls.
STREAM_DRAIN_TIMEOUT_S = 10.0

# How often the server reads the ADC over-voltage flag (never clearing it), so
# a trip from any cause -- a level change, a crest-factor peak after a retune
# -- is logged with its time and accumulation count (firmware_lib).
ADC_OVERVOLTAGE_MONITOR_S = 1.0
ACC_TT_MONITOR_S = 1.0          # WORKAROUND: acc_tt correction check period

# How often an *idle* stream client's handler wakes to send its zero-length
# heartbeat and poll for a subscribe line. The client blocks in recv(4) with no
# socket timeout and needs the heartbeat to get control back. While frames are
# flowing there is no timed wake at all (see handle_stream_client): the data
# proves liveness, and each wake cost the streamer a whole accumulation -- 72
# gaps/60 s at 2 kHz when it woke every second, and at 2400 Hz nearly every one
# of the 120 wakes an hour when it woke every 30 s. Dead peers are still caught
# by TCP keepalive (see stream_keepalive).
STREAM_KEEPALIVE_IDLE_S = 1

# Pinned socket send buffer (see _size_send_buffer). The kernel autotunes from a
# 16 KiB default, which is two frames at 1000 tones; the ramp costs a burst of
# dropped accumulations at the start of every get_samples capture.
STREAM_SEND_BUFFER_BYTES = 1 << 20

# CPU isolation for streaming, set through the systemd unit by
# souk-enable-tuning (data/daemon/rt_tuning.sh): the event-loop thread, which
# builds and sends every frame, runs alone on SOUK_STREAM_CPUS; all other
# threads of the server (executor workers serving requests, katcp I/O) on
# SOUK_WORKER_CPUS, so they cannot preempt it. Unset: no change.
def _cpus_from_env(name):
    value = os.environ.get(name, '').strip()
    return {int(c) for c in value.split(',') if c.strip()} if value else None


def _pin_worker_thread():
    cpus = _cpus_from_env('SOUK_WORKER_CPUS')
    if cpus:
        os.sched_setaffinity(0, cpus)      # 0 = the calling thread


# Per-frame timing of the frame producers (get_info section 'loop_timing'). One
# row per prepare_frame call in a preallocated ring buffer, reset at the start of
# each capture; ~1 us per frame. 131072 frames is ~65 s at 2 kHz. Not a deque of
# tuples: keeping one new object per frame made Python's garbage collector run
# every ~700 frames, a ~0.2-0.5 ms pause that itself cost accumulations.
LOOP_TIMING_FRAMES = 1 << 17
# The ring is overwritten within a minute, so each frame that follows a lost
# accumulation or has a torn read is also recorded with the frames before it
# and the wall-clock time, to match against the journal (see _record_loss).
LOSS_RECORDS = 256
LOSS_RECORD_FRAMES = 16


#Because we need sudo to access /dev/mem (setcap not effective)

SUDO = (os.geteuid() == 0)

# If root, choose the real target user and home explicitly
TARGET_USER = 'casper'
if SUDO:
    # hardcode paths or derive from passwd
    try:
        pw = pwd.getpwnam(TARGET_USER)
        HOME = pw.pw_dir
        TARGET_UID, TARGET_GID = pw.pw_uid, pw.pw_gid
    except KeyError:
        # fallback to /home/casper if the user isn't in /etc/passwd for some reason
        HOME = '/home/casper'
        TARGET_UID = int(os.getenv('SUDO_UID') or 0)
        TARGET_GID = int(os.getenv('SUDO_GID') or 0)
else:
    HOME = os.path.expanduser('~')
    pw = pwd.getpwnam(os.getenv('USER'))
    TARGET_UID, TARGET_GID = pw.pw_uid, pw.pw_gid


def get_pipeline_dirs(pipeline_id):
    """
    Get pipeline-specific directory paths.

    For dual-pipeline support, each pipeline uses its own subdirectory:
      ~/.souk_readout_tools/pipeline_<id>/config/
      ~/.souk_readout_tools/pipeline_<id>/calibrations/

    ``pipeline_id`` selects the pipeline subdirectory.
    Returns a dict with keys: 'config', 'calibrations', 'default_config'
    """
    base_dir = os.path.join(HOME, '.souk_readout_tools', f'pipeline_{pipeline_id}')
    dirs = {
        'base': base_dir,
        'config': os.path.join(base_dir, 'config'),
        'calibrations': os.path.join(base_dir, 'calibrations'),
        'default_config': os.path.join(base_dir, 'config', 'default_config.lnk')
    }
    return dirs


def ensure_pipeline_dirs(pipeline_id):
    """
    Ensure pipeline-specific directories exist with correct ownership.
    If the default config doesn't exist, copy template files from package data.

    ``pipeline_id`` selects which pipeline's directories to create/populate.
    """
    dirs = get_pipeline_dirs(pipeline_id)
    for key in ('config', 'calibrations'):
        d = dirs[key]
        os.makedirs(d, exist_ok=True)
        if SUDO:
            # Also ensure parent directories have correct ownership
            parent = os.path.dirname(d)
            while parent and parent != HOME:
                if os.path.exists(parent):
                    os.chown(parent, TARGET_UID, TARGET_GID)
                parent = os.path.dirname(parent)
            os.chown(d, TARGET_UID, TARGET_GID)
    
    # Copy template config and calibration files if default config doesn't exist
    if not os.path.exists(dirs['default_config']):
        _copy_template_configs(dirs, pipeline_id)
        _copy_calibration_files(dirs)

    # Copy daemon files (service file into pipeline dir, control scripts to top-level daemon/)
    _ensure_daemon_files(dirs, pipeline_id)

    return dirs


def _copy_template_configs(dirs, pipeline_id):
    """
    Copy template configuration files from package data to the user's pipeline config directory.
    Updates pipeline-specific defaults in template_config.yaml to match the target pipeline.
    Copies as raw text to preserve comments.
    """
    print(f"First run for pipeline {pipeline_id}: copying template config files to {dirs['config']}")

    try:
        template_dst = os.path.join(dirs['config'], 'template_config.yaml')

        copy_template_config(template_dst, pipeline_id=pipeline_id)

        # Create default_config.lnk pointing to template_config.yaml
        default_lnk_dst = dirs['default_config']
        with open(default_lnk_dst, 'w') as f:
            f.write(template_dst)

        os.chmod(default_lnk_dst, 0o664)
        if SUDO:
            os.chown(default_lnk_dst, TARGET_UID, TARGET_GID)

        print(f"  Created {template_dst}")
        print(f"  Created {default_lnk_dst} -> {template_dst}")
        print(f"Note: Use copy_template_config() to create a named config from this template, then edit it with your system-specific settings.")

    except Exception as e:
        print(f"{bcolors.FAIL}Warning: Could not copy template config files: {e}{bcolors.ENDC}")
        print(f"{bcolors.WARNING}You may need to manually create a config file in {dirs['config']}{bcolors.ENDC}")


def _copy_calibration_files(dirs):
    """
    Copy example calibration files from package data to the user's pipeline calibrations directory.
    Skips files that already exist.
    """
    try:
        pkg_cal_dir = importlib_files('souk_readout_tools').joinpath('data', 'calibrations')
        for item in pkg_cal_dir.iterdir():
            dst = os.path.join(dirs['calibrations'], item.name)
            if not os.path.exists(dst):
                shutil.copy2(str(item), dst)
                if SUDO:
                    os.chown(dst, TARGET_UID, TARGET_GID)
    except Exception as e:
        print(f"{bcolors.WARNING}Warning: Could not copy calibration files: {e}{bcolors.ENDC}")


def _ensure_daemon_files(dirs, pipeline_id):
    """
    Copy daemon files from package data into the user directory structure.

    - The pipeline-specific service file goes into the pipeline directory.
    - The control scripts and board-level service files go into a top-level
      daemon/ directory.
    - Timing config templates go into a top-level timing/ directory.
    """
    import shutil

    try:
        pkg_daemon_dir = importlib_files('souk_readout_tools').joinpath('data', 'daemon')

        def copy_package_file(src, dst, mode):
            src = str(src)
            needs_copy = True
            if os.path.exists(dst):
                try:
                    with open(src, 'rb') as src_fh, open(dst, 'rb') as dst_fh:
                        needs_copy = src_fh.read() != dst_fh.read()
                except OSError:
                    needs_copy = True
            if needs_copy:
                shutil.copy2(src, dst)
            os.chmod(dst, mode)
            if SUDO:
                os.chown(dst, TARGET_UID, TARGET_GID)

        # Copy the service file into the pipeline directory
        # Both pipelines use the same base filename within their own directory
        if pipeline_id == 0:
            src_service = pkg_daemon_dir.joinpath('readout_server.service')
        else:
            src_service = pkg_daemon_dir.joinpath('readout_server_1.service')

        dst_service = os.path.join(dirs['base'], 'readout_server.service')
        if not os.path.exists(dst_service):
            shutil.copy2(str(src_service), dst_service)
            os.chmod(dst_service, 0o664)
            if SUDO:
                os.chown(dst_service, TARGET_UID, TARGET_GID)

        # Copy control scripts to top-level daemon/ directory
        daemon_dir = os.path.join(HOME, '.souk_readout_tools', 'daemon')
        os.makedirs(daemon_dir, exist_ok=True)
        if SUDO and os.path.exists(daemon_dir):
            os.chown(daemon_dir, TARGET_UID, TARGET_GID)

        for script in ('install_systemd_service.sh', 'remove_systemd_service.sh',
                       'restart_systemd_service.sh', 'install_timing_services.sh',
                       'manage_simple_service.sh'):
            dst_script = os.path.join(daemon_dir, script)
            copy_package_file(pkg_daemon_dir.joinpath(script), dst_script, 0o775)

        for service in ('ptp4l.service', 'timing-monitor.service',
                        'tsu-strobe.service', 'lna-service.service'):
            dst_service = os.path.join(daemon_dir, service)
            copy_package_file(pkg_daemon_dir.joinpath(service), dst_service, 0o664)

        pkg_timing_dir = importlib_files('souk_readout_tools').joinpath('data', 'timing')
        timing_dir = os.path.join(HOME, '.souk_readout_tools', 'timing')
        os.makedirs(timing_dir, exist_ok=True)
        if SUDO and os.path.exists(timing_dir):
            os.chown(timing_dir, TARGET_UID, TARGET_GID)

        for config_file in ('ptp4l.conf', 'ptp-phc.conf', '90-ptp-end0.rules',
                            '10-wait-for-ptp4l.conf'):
            dst_config = os.path.join(timing_dir, config_file)
            copy_package_file(pkg_timing_dir.joinpath(config_file), dst_config, 0o664)

    except Exception as e:
        print(f"{bcolors.WARNING}Warning: Could not copy daemon files: {e}{bcolors.ENDC}")


def extract_pipeline_id_from_config(config_file):
    """
    Extract pipeline_id from the config at ``config_file`` without fully
    loading it.  Returns the pipeline_id (int) or 0 if not found.
    """
    if config_file is None:
        return 0
    try:
        # Handle .lnk files that contain a path to the real config
        with open(config_file, 'r') as f:
            content = yaml.safe_load(f)
        if isinstance(content, str):
            # It's a link file, follow it
            linked_file = content
            if not os.path.exists(linked_file):
                # Try searching in standard locations
                for pid in (0, 1):
                    test_path = os.path.join(get_pipeline_dirs(pid)['config'], linked_file)
                    if os.path.exists(test_path):
                        linked_file = test_path
                        break
            with open(linked_file, 'r') as f:
                content = yaml.safe_load(f)
        if isinstance(content, dict) and 'firmware' in content:
            return content['firmware'].get('pipeline_id', 0)
    except Exception as e:
        print(f"Warning: Could not extract pipeline_id from {config_file}: {e}")
    return 0


# Legacy module-level variables for backward compatibility
# These will be overwritten per-instance in ReadoutServer
USER_CONFIG_DIR = os.path.join(HOME, '.souk_readout_tools', 'pipeline_0', 'config')
USER_CALIBRATIONS_DIR = os.path.join(HOME, '.souk_readout_tools', 'pipeline_0', 'calibrations')
DEFAULT_CONFIG = os.path.join(USER_CONFIG_DIR, 'default_config.lnk')
PROCESS_NAME_COMM_LIMIT = 15

def check_if_running_on_rfsoc_arm():
    """
    Check if the script is running on the RFSoC ARM processor.
    Looks for "xilinx" in output of uname.
    """
    import os
    if 'xilinx' not in os.uname().release:
        print('This script should only be run on the RFSoC ARM processor')
        raise RuntimeError('This script should only be run on the RFSoC ARM processor')
    
def set_process_name(pipeline_id=None):
    """
    Set the process name for the current process.
    Useful for identifying the process in the output of 'top' or 'ps caux'.

    Linux task names shown by top/ps comm are limited to 15 visible bytes, so
    keep the default short enough that the pipeline suffix is not truncated.

    ``pipeline_id`` is appended to the process name when given so the two
    pipelines are distinguishable in ``top``/``ps``.
    """
    import os
    import ctypes
    default_process_name = (
        f'readout_srv_{pipeline_id}' if pipeline_id is not None else 'readout_server'
    )
    requested_process_name = os.getenv('READOUT_SERVER_NAME', default_process_name)
    legacy_process_names = set()
    if pipeline_id is not None:
        legacy_process_names.update({
            f'readout_daemon_{pipeline_id}',
            f'readout_server_{pipeline_id}',
        })
    if requested_process_name in legacy_process_names:
        requested_process_name = default_process_name
    process_name = requested_process_name
    if len(process_name.encode('utf-8')) > PROCESS_NAME_COMM_LIMIT:
        process_name = (
            process_name.encode('utf-8')[:PROCESS_NAME_COMM_LIMIT]
            .decode('utf-8', errors='ignore')
        )
        print(
            f"Warning: READOUT_SERVER_NAME '{requested_process_name}' exceeds "
            f"{PROCESS_NAME_COMM_LIMIT} bytes; using '{process_name}' for top/ps."
        )
    libc = ctypes.CDLL('libc.so.6')
    libc.prctl(15, ctypes.c_char_p(process_name.encode('utf-8')), 0, 0, 0)
    return process_name

def get_host_ips():
    """
    Get the IP addresses of the host machine.
    """
    from subprocess import check_output
    host_ips = check_output(['hostname', '--all-ip-addresses']).strip().decode()
    return host_ips


class ModulationScheduler:
    """
    Drive fast tone-frequency modulation across N points using the two firmware
    control buffers, with correct double-buffer ping-pong for any N.

    The firmware has exactly two LO control buffers. To change every tone's
    frequency without disturbing the point currently being accumulated, we
    write the *next* point's words into the **inactive** buffer, then flip the
    active-buffer index and optionally pulse sync. The just-vacated buffer is
    then free to receive the following point during the current point's dwell,
    so for N > 2 the per-visit buffer write is hidden under the accumulation
    window.

    Why not reuse ``apply_sweep_step_fast``: its buffer assignment is by point
    parity (0,1,0,1,...), which is only safe for a single forward traversal (a
    sweep). When *cycling* (…, N-1, 0, 1, …) that scheme can write the next
    point into the buffer that is still active — corrupting live data for odd N.
    This scheduler instead tracks which point lives in each buffer and only ever
    writes the inactive one.

    N=2 fast path: points 1 and 2 live permanently in buffers 0 and 1 and never
    collide, so after arming each visit is just a buffer-index flip + optional
    sync with **no** per-visit buffer write. This falls out naturally from the
    "skip the write if the inactive buffer already holds the wanted point" rule.

    Channel maps are applied **once** at arm and never touched afterwards — the
    armed maps are held fixed and tones ride the ~2x filterbank overlap (see
    :func:`firmware_lib.prepare_modulation_settings_fast`).

    Parameters
    ----------
    r_fast : object
        Fast firmware interface used for all control-buffer / sync writes.
    bundle : dict
        Output of :func:`firmware_lib.prepare_modulation_settings_fast`
        (per-point control words + armed channel maps + tone indices).
    samples_per_point : int
        Number of accumulations emitted per point per cycle (the dwell).
    n_settle : int
        Number of leading samples per point flagged as settling/transient.
    revision : int
        Configuration revision stamped into each emitted frame's tag.
    autosync : bool, optional
        Whether each per-step buffer flip should pulse firmware sync. Defaults
        to ``False`` (v7.10 no longer needs a per-step sync).
    setup_sync : bool, optional
        Whether to pulse one firmware sync at :meth:`arm` to establish the TX/RX
        phase reference before any buffer flips. Defaults to ``True``.
        Independent of ``autosync``.
    mrst : bool, optional
        Whether the per-step (``autosync``) sync also pulses master-reset (v7.10).
        Defaults to ``False`` (light re-reference, rides continuous accumulation).
    setup_mrst : bool, optional
        Whether the :meth:`arm` (``setup_sync``) sync also pulses master-reset.
        Defaults to ``False`` (light re-reference; v7.10 no longer needs a reset).
    buffer_reuse_delay_accs : int, optional
        Number of emitted/read accumulations to wait after a buffer flip before
        rewriting the just-vacated buffer with the following point. Defaults to
        ``3`` (must stay below ``samples_per_point`` for N>2); ``0`` keeps the
        original immediate preload behaviour.
    """

    def __init__(self, r_fast, bundle, samples_per_point, n_settle, revision,
                 autosync=False, setup_sync=True, mrst=False, setup_mrst=False,
                 buffer_reuse_delay_accs=3):
        self.r_fast = r_fast
        self.bundle = bundle
        self.N = int(bundle['num_points'])
        self.samples_per_point = int(samples_per_point)
        self.n_settle = int(n_settle)
        self.revision = int(revision)
        self.autosync = bool(autosync)        # per-step sync after each buffer flip
        self.setup_sync = bool(setup_sync)    # one sync at arm to establish the TX/RX phase reference
        self.mrst = bool(mrst)                # per-step sync also pulses master-reset (v7.10)
        self.setup_mrst = bool(setup_mrst)    # arm-time sync also pulses master-reset (v7.10)
        self.buffer_reuse_delay_accs = int(buffer_reuse_delay_accs)
        self._validate_buffer_reuse_delay()
        # Bookkeeping: which modulation point currently lives in each buffer, and
        # which buffer/point is live. ``None`` = unknown/empty.
        self._buf_holds = {0: None, 1: None}
        self._active_buf = 0
        self._active_point = 0
        self._pending_preload = None
        self._preload_delay_remaining = 0

    def _validate_buffer_reuse_delay(self):
        if self.buffer_reuse_delay_accs < 0:
            raise ValueError('buffer_reuse_delay_accs must be >= 0')
        if self.N > 2 and self.buffer_reuse_delay_accs < 1:
            # Frames are tagged from the firmware buffer_id: the first read after a
            # flip returns the just-vacated buffer's accumulation (v7.11 switches
            # on the accumulation edge). That buffer must still hold its old point
            # when that read is tagged, so the following-point preload into it must
            # be delayed at least one accumulation.
            raise ValueError(
                'buffer_reuse_delay_accs must be >= 1 for N>2 modulation so the '
                'just-vacated control buffer keeps its point until its final '
                'accumulation has been read back and tagged')
        if (self.N > 2
                and self.buffer_reuse_delay_accs >= self.samples_per_point):
            raise ValueError(
                'buffer_reuse_delay_accs must be smaller than samples_per_point '
                'for N>2 modulation, otherwise the following point cannot be '
                'preloaded before it is needed')

    def _write_point(self, buf, point):
        """Write point ``point``'s control words into control buffer ``buf``.

        ``buf`` is the target buffer index (0 or 1); ``point`` is the modulation
        point index (0-based). Records the buffer's contents so future visits can
        skip redundant writes (this is what gives the N=2 fast path).
        """
        firmware_lib.write_control_buffer_data_fast(
            self.r_fast, buf,
            self.bundle['control_values'][point],
            self.bundle['control_indices'][point])
        self._buf_holds[buf] = point

    def _queue_or_write_following_point(self):
        """Preload, or schedule preloading, of the point after the live one."""
        following = (self._active_point + 1) % self.N
        new_inactive = 1 - self._active_buf
        if self._buf_holds[new_inactive] == following:
            self._pending_preload = None
            self._preload_delay_remaining = 0
            return
        if self.buffer_reuse_delay_accs == 0:
            self._write_point(new_inactive, following)
            self._pending_preload = None
            self._preload_delay_remaining = 0
            return
        self._pending_preload = (new_inactive, following)
        self._preload_delay_remaining = self.buffer_reuse_delay_accs

    def after_sample(self):
        """
        Notify the scheduler that one accumulation has been emitted/read for the
        current dwell. Used to delay reuse of the just-vacated buffer by a
        programmable number of accumulations.
        """
        if self._pending_preload is None:
            return
        if self._preload_delay_remaining > 0:
            self._preload_delay_remaining -= 1
        if self._preload_delay_remaining <= 0:
            buf, point = self._pending_preload
            self._write_point(buf, point)
            self._pending_preload = None

    def arm(self):
        """
        Load the armed channel maps and prime both buffers so the first emitted
        sample is **point 1** (index 0), already live.

        Writes the chanmaps once, loads point 0 into buffer 0 and makes it
        active (index flip + optional sync), then pre-loads point 1 into buffer
        1 ready for the first swap. Safe to call again to re-arm after a
        pause/update.
        """
        # Channel maps: written once here, never in the hot loop.
        firmware_lib.psb_chanselect_set_channel_inmap(self.r_fast, self.bundle['chanmap_psb_inmap'])
        firmware_lib.chanselect_set_channel_outmap(self.r_fast, self.bundle['chanmap_pfb'])
        # The mixer dwell register gates all allowed LO switches, including the
        # ping-pong buffer flips this scheduler drives. A previous firmware-slot
        # modulation run leaves it at its n_dwell, which makes our flips latch
        # late (skipped points, corrupted dwells) -- force per-accumulation
        # switching before arming.
        self.r_fast.mixer.set_dwell_accs(1)
        # Phase offsets don't change across points, so write them once into BOTH
        # buffers here (never in the per-point hot loop). This keeps the two
        # ping-pong buffers' phase reference identical, so a buffer flip changes
        # only the frequency, not the absolute phase. Armed bins are fixed, so
        # the tone LO slots never move during a run.
        phase_offsets = self.bundle.get('phase_offsets')
        if phase_offsets is not None:
            firmware_lib.write_phase_offsets_both_buffers_fast(
                self.r_fast, phase_offsets, tone_indices=self.bundle['tone_indices'])
        # Point 0 -> buffer 0, make it the live buffer.
        self._write_point(0, 0)
        firmware_lib.set_control_buffer_idx_fast(self.r_fast, 0)
        # One-time sync at arm establishes the TX/RX phase reference. This is
        # independent of the per-step (``autosync``) sync: with setup_sync=True,
        # autosync=False the LO is aligned once here and then rides continuous
        # accumulation across buffer flips with no per-step sync.
        if self.setup_sync:
            firmware_lib.force_sync_fast(self.r_fast, mrst=self.setup_mrst)
        self._active_buf = 0
        self._active_point = 0
        # Pre-load the next point into the inactive buffer (nothing to do for N=1).
        if self.N > 1:
            self._write_point(1, 1 % self.N)
        self._pending_preload = None
        self._preload_delay_remaining = 0

    def install_bundle(self, bundle, revision, samples_per_point, n_settle,
                       autosync=None, mrst=None, buffer_reuse_delay_accs=None):
        """
        Swap in a new per-point control bundle **without re-arming** — used for a
        seamless live update whose channel maps are unchanged.

        Parameters
        ----------
        bundle : dict
            New per-point control words (same armed maps as the running config).
        revision : int
            New configuration revision to stamp into subsequent frames.
        samples_per_point : int
            Updated dwell (samples per point per cycle).
        n_settle : int
            Updated settling-sample count per point.
        autosync : bool or None
            Updated sync mode. ``None`` preserves the current setting.

        Buffer bookkeeping is invalidated so each subsequent :meth:`advance`
        re-writes the inactive buffer with the new words; the live buffer picks up
        the new frequencies within one cycle (no chanmap change, no reset).
        """
        self.bundle = bundle
        self.N = int(bundle['num_points'])
        self.revision = int(revision)
        self.samples_per_point = int(samples_per_point)
        self.n_settle = int(n_settle)
        if autosync is not None:
            self.autosync = bool(autosync)
        if mrst is not None:
            self.mrst = bool(mrst)
        if buffer_reuse_delay_accs is not None:
            self.buffer_reuse_delay_accs = int(buffer_reuse_delay_accs)
        self._validate_buffer_reuse_delay()
        self._buf_holds = {0: None, 1: None}
        self._pending_preload = None
        self._preload_delay_remaining = 0
        if self._active_point >= self.N:
            self._active_point = 0

    def current_point(self):
        """Return the 0-based modulation point index that is currently live."""
        return self._active_point

    def advance(self):
        """
        Step to the next modulation point: flip to the buffer already holding it
        (index flip + optional sync), then pre-load the *following* point into the now
        inactive buffer during this point's dwell.

        For N <= 2 the pre-load is skipped whenever the inactive buffer already
        holds the wanted point, which is always the case once armed — that is the
        zero-extra-write fast path. No-op for N == 1.
        """
        if self.N <= 1:
            return
        if self._pending_preload is not None:
            # A delayed preload can still be outstanding when the read cadence
            # and the dwell grid are phase-shifted (the buffer_id tag lags the
            # commanded flip, so a capture's final short dwell may advance
            # after fewer than buffer_reuse_delay_accs reads). The delay guard
            # tracks *reads* as a proxy for firmware time, and real
            # accumulations have kept ticking regardless, so servicing the
            # write now is safe -- and even a genuinely-late write cannot
            # mislabel data, because frames are tagged from the firmware
            # buffer_id read-back. Heal and log rather than kill the capture.
            buf, point = self._pending_preload
            _server_log(
                f'servicing delayed modulation preload late (buffer {buf}, '
                f'point {point + 1}); read cadence and dwell grid were '
                'phase-shifted', source='modulation')
            self._write_point(buf, point)
            self._pending_preload = None
            self._preload_delay_remaining = 0
        nxt = (self._active_point + 1) % self.N
        inactive = 1 - self._active_buf
        # Normally the inactive buffer was pre-loaded with ``nxt`` last visit; only
        # write if not (e.g. immediately after arming, or after a re-arm).
        if self._buf_holds[inactive] != nxt:
            self._write_point(inactive, nxt)
        # Flip live buffer to the one holding ``nxt`` and optionally latch with a sync.
        firmware_lib.set_control_buffer_idx_fast(self.r_fast, inactive)
        if self.autosync:
            firmware_lib.force_sync_fast(self.r_fast, mrst=self.mrst)
        self._active_buf = inactive
        self._active_point = nxt
        # Pre-load the following point into the freshly-vacated buffer. With a
        # non-zero reuse delay this write is queued until ``after_sample`` has
        # observed enough accumulations in the new dwell.
        self._queue_or_write_following_point()


class ReadoutServer:
    """
    This server provides an interface for external clients to interact with the RFSoC firmware.
    
    Connected clients can get and set parameters, enable and disable streaming, and perform sweeps and retuning.

    There is a request server that responds to client requests and a stream server that streams data to clients.
    
    Tasks for continuous data streaming and triggered streaming are started automatically and enabled/disabled by request.
    """

    def __init__(self, config_file=None, pipeline_id=None):
        """
        Initializes the readout server.
        The server will load the specified configuration file and create the firmware interface.
        
        For dual-pipeline support, each pipeline uses separate directories:
          ~/.souk_readout_tools/pipeline_0/  (for pipeline_id=0)
          ~/.souk_readout_tools/pipeline_1/  (for pipeline_id=1)
        
        The pipeline_id is determined from the config file's firmware.pipeline_id value,
        which is authoritative since it's used to create firmware interfaces.
        
        The explicit pipeline_id parameter is only used as a hint for locating the 
        default config when no config_file is specified.
        
        Args:
            config_file: Path to config YAML. If None, uses default_config.lnk from
                         the pipeline directory specified by pipeline_id.
            pipeline_id: Only used when config_file is None, to select which pipeline's
                         default config to load. Ignored if config_file is provided
                         (config file's pipeline_id takes precedence).
        """
        _server_log_fields('starting readout server', [
            ('config file', config_file or 'default'),
            ('pipeline hint', pipeline_id if pipeline_id is not None else 'default'),
        ], source='init')
        check_if_running_on_rfsoc_arm()
        self.ip_addresses = get_host_ips()
        self.server_start_unix_s = time.time()
        
        # Step 1: Use pipeline_id hint to find default config if none specified
        startup_config_was_explicit = config_file is not None
        initial_pipeline_id = pipeline_id if pipeline_id is not None else 0
        
        if config_file is None:
            # Use the hint pipeline_id to find the default config
            hint_dirs = ensure_pipeline_dirs(initial_pipeline_id)
            config_file = hint_dirs['default_config']
            _server_log(f'default config link: {config_file}', source='init')
        
        # Step 2: Load and parse config to get the authoritative pipeline_id
        # (We need to do this before setting up directories)
        resolved_config_file = config_file
        if not os.path.exists(resolved_config_file):
            hint_dirs = get_pipeline_dirs(initial_pipeline_id)
            resolved_config_file = os.path.join(hint_dirs['config'], config_file)
        
        with open(resolved_config_file, 'r') as file:
            config = yaml.safe_load(file)
        
        if type(config) is str:
            # File contains a link to another config file
            resolved_config_file = config
            if not os.path.exists(resolved_config_file):
                for pid in (0, 1):
                    test_path = os.path.join(get_pipeline_dirs(pid)['config'], resolved_config_file)
                    if os.path.exists(test_path):
                        resolved_config_file = test_path
                        break
            with open(resolved_config_file, 'r') as file:
                config = yaml.safe_load(file)
        
        # Step 3: Extract pipeline_id FROM THE CONFIG (this is authoritative)
        self.pipeline_id = config.get('firmware', {}).get('pipeline_id', 0)
        self.process_name = set_process_name(self.pipeline_id)
        
        # Warn if explicit pipeline_id was provided and differs from config
        if pipeline_id is not None and pipeline_id != self.pipeline_id:
            _server_log(
                f'ERROR: explicit pipeline_id {pipeline_id} differs from '
                f'config pipeline_id {self.pipeline_id}',
                source='init',
            )
            _server_log(
                f'using config pipeline_id={self.pipeline_id}; this is what '
                f'the firmware interfaces use',
                source='init',
            )
        
        _server_log_fields('config selected', [
            ('config file', resolved_config_file),
            ('pipeline', self.pipeline_id),
        ], source='init')
        
        # Step 4: Now set up directories based on CONFIG's pipeline_id
        self.pipeline_dirs = ensure_pipeline_dirs(self.pipeline_id)
        self.user_config_dir = self.pipeline_dirs['config']
        self.user_calibrations_dir = self.pipeline_dirs['calibrations']
        self.default_config = self.pipeline_dirs['default_config']

        _server_log_fields(f'pipeline {self.pipeline_id} directories', [
            ('config', self.user_config_dir),
            ('calibrations', self.user_calibrations_dir),
        ], source='init')

        if startup_config_was_explicit:
            self._make_config_default(resolved_config_file, source='init')

        #server attributes
        self.config = None
        self.config_file = None
        self.applied_config = None
        self.request_clients = []
        self.stream_clients = []
        self.sweep_task = None
        self.stream_task = None
        self.triggered_stream_task = None
        self.e_stream_enabled = _PublishedEvent(self)
        self.e_stream_stopped = asyncio.Event()     # the inverse, for waiters
        self.e_stream_stopped.set()
        self.e_triggered_stream_enabled = asyncio.Event()
        self.tasks = []
        self.fake_trigger_event = asyncio.Event()
        self.stream_flags = [_PublishedEvent(self) for _ in range(8)]

        #fast frequency modulation state
        self.e_modulation_enabled = asyncio.Event()   # modulation armed (alongside e_stream_enabled)
        self.modulation_params = None                 # prepared bundle (per-point freq words + shared amp/phase + armed maps)
        self.modulation_cfg = None                    # center, offsets, mod_indices, samples_per_point, n_settle
        self.modulation_state = None                  # per-tone observability + revision (served by get_info)
        self.modulation_sched = None                  # ModulationScheduler owning the two control buffers
        self._pending_modulation = None               # latest-wins command applied by the frame producer at a cycle boundary
        self._modulation_owner = None                 # acquisition-owner lock: 'stream' | 'samples' | None
        self._modulation_command_epoch = 0            # invalidates stale in-flight prepare jobs
        self._modulation_revision = 0
        self._modulation_revision_history = {}        # revision -> {center, offsets, mod_indices, autosync, ts}

        #firmware-slot frequency modulation state (v7.11)
        # The mixer holds up to n_slots full combs; the firmware (auto) or the
        # software (manual) switches between them and stamps each accumulation
        # with its live slot. Mutually exclusive with the software modulation
        # above -- both ride the frame[-5] tag word, so only one runs at a time.
        self.e_fw_modulation_enabled = _PublishedEvent(self)  # fw-slot modulation active
        self.fw_modulation_params = None                # prepared per-slot control bundle
        self.fw_modulation_cfg = None                   # center, slot offsets, mod_indices, n_dwell, mode
        self.fw_modulation_state = None                 # get_info payload
        self._fw_modulation_revision = 0
        self._fw_modulation_revision_history = {}       # revision -> {center, slot_offsets, mod_indices, n_dwell, n_settle, mode, ts}
        self._mod_dwell_tag = -1                        # last slot seen by prepare_frame
        self._mod_dwell_pos = 0                          # accumulations into the current dwell
        self._frame_cache = None                        # (n_data, length prefix)
        self._frames_since_yield = 0                    # frames written since the last drain/yield
        self._last_yield = 0.0                          # time.monotonic() of the last drain/yield
        self.loop_timing = np.zeros((LOOP_TIMING_FRAMES, 6))   # ring buffer, see _info_loop_timing
        self._loop_timing_n = 0                         # rows written since the capture began
        self._loop_timing_last = None                   # (perf_counter at last prepare_frame exit, cnt)
        self.loss_records = np.zeros((LOSS_RECORDS, 2 + 6 * LOSS_RECORD_FRAMES))  # see _record_loss
        self._loss_records_n = 0                        # records written since the capture began

        #FFM tone tracking (doc/tone_tracking.md): off by default -- zero
        # behavioural change while None. The TrackingRuntime owns the ring
        # buffer + consumer task; stream_data's hot path only calls tap().
        self.tracking = None

        #firmware interface attributes
        self.r = None
        self.r_fast = None
        self._clock_fault = None        # latched clock fault (issue #14); None = healthy
        self._last_timed_sync = None    # result dict of the last timed_sync_arm (for timed_sync_check)
        self._last_tt_load_unix_s = None  # wall-clock of the last TT *load* (drift reference)
        self.active_tone_indices = None
        self._tone_state_cache = None              # user-order freqs/amps/phases last applied by this server
        self.latest_sweep_results = {}
        self.latest_sweep_data_valid = False
        # Resonator calibration record pushed by a client
        # (set_resonator_calibrations); served in get_info('resonators') and
        # so recorded with every stream. Its validity is worked out on read.
        self.resonator_calibration = None
        self.sweep_progress = 0.0
        self.sweep_state = {'state': 'idle', 'message': 'No sweep in progress'}

        #rf peripheral controller
        self.rf_peripherals = None

        # initialize server with the selected config
        self.init_server(resolved_config_file, ensure_ready=True, force_ready=False)
    
    
    def ensure_ready(self, config_file=None, level="pipeline", log_source='ready'):
        """
        Ensure the firmware is ready up to the requested init level.

        Does NOT force reprogramming or reinitialisation if not needed.

        Does not notice if config parameters have changed - but it definitely should!
        
        config_file:
          optional config to (re)load first; None keeps the current config.
        level:
          - "server": no firmware operations
          - "firmware": (re)program if needed, then initialise shared resources
          - "pipeline": firmware level + initialise pipeline resources
        log_source:
          label used to tag this operation's server-log lines.
        """
        if level not in ("server", "firmware", "pipeline"):
            raise ValueError(f"Invalid ready level: {level}")

        if config_file is not None or self.config is None:
            self.load_config(config_file, log_source=log_source)

        if level == "server":
            return

        # Refuse to progress while a clock fault is latched. Only an explicit
        # recovery (hard_reset/force_ready) may run the deprogram-first reload
        # that re-inits the clocks, and it clears the fault on success.
        if getattr(self, '_clock_fault', None):
            raise firmware_lib.ClockFault(
                self._clock_fault['message'],
                fault=self._clock_fault.get('fault'),
            )

        self._create_firmware_interfaces(source=log_source)

        if level == "firmware":
            # 1) Program firmware if needed (verbose so the log records *why*)
            if firmware_lib.needs_programming(self.r, self.config, verbose=True):
                self._pause_stream_process()
                self.r, self.r_fast = firmware_lib.reload_firmware(self.config, r=self.r)
            # 2) Shared resources init if needed
            if firmware_lib.needs_shared_resource_initialising(self.r, self.config):
                self._pause_stream_process()
                firmware_lib.initialise_shared_resources(self.r, self.config)
            
            #re-establish firmware interfaces in case they were initially created before programming
            self._create_firmware_interfaces(source=log_source)


            return

        if level == "pipeline":
            # 1) Program firmware if needed (verbose so the log records *why*)
            if firmware_lib.needs_programming(self.r, self.config, verbose=True):
                self._pause_stream_process()
                self.r, self.r_fast = firmware_lib.reload_firmware(self.config, r=self.r)
            # 2) Shared resources init if needed
            if firmware_lib.needs_shared_resource_initialising(self.r, self.config):
                self._pause_stream_process()
                firmware_lib.initialise_shared_resources(self.r, self.config)
            # 3) Pipeline resources init if needed
            if firmware_lib.needs_pipeline_initialising(self.r, self.config):
                self._pause_stream_process()
                firmware_lib.initialise_pipeline_resources(self.r, self.r_fast, self.config)
                self.applied_config = copy.deepcopy(self.config)

            #re-establish firmware interfaces in case they were initially created before programming
            self._create_firmware_interfaces(source=log_source)
                
            return

    def _enter_clock_fault(self, message, fault=None, source='clock'):
        """Drop to server level (no firmware interfaces) and latch a clock fault.

        The fault is sticky: until an explicit recovery (hard_reset/force_ready)
        clears it, the ready framework refuses to progress and get_info will not
        query the firmware. See issue #14 - touching AXI with a dead fabric clock
        hangs the PS.
        """
        self._pause_stream_process(strict=False)
        self._fabric_ok = False
        self.r = None
        self.r_fast = None
        self._clock_fault = {
            'message': message,
            'fault': fault,
            'timestamp': time.time(),
        }
        _server_log(f'clock fault - dropping to server level: {message}', source=source)

    def _require_clocks_locked(self, source='firmware', config=None):
        """Pure clock gate - blocks firmware access unless the clock tree is healthy.

        Never runs ``krc-utils init`` (that only happens in the deprogram-first
        reload_firmware recovery). Raises ``ClockFault`` - and latches the fault
        via :meth:`_enter_clock_fault` - if any PLL is unlocked, or if the
        configured clock source differs from the live selection (which requires a
        reprogram to apply safely). Safe to call anytime: the check is a PS-side
        read that never touches the fabric/AXI bus.
        """
        config = self.config if config is None else config
        cls = firmware_lib.classify_clock_status()

        if not cls.get('available', True):
            # krc-utils not installed (non-SOUK host, e.g. RFSoC 4x2): there is
            # no LMK/LMX clock tree to gate on, so skip the lock and
            # source-match checks entirely and let the operation proceed.
            _server_log('clock gate: krc-utils unavailable; skipping clock check',
                        source=source)
            return cls

        if cls['fault'] == 'lmk':
            msg = ('Reference clock (LMK04208) unlocked - the PL power rail may be '
                   'down; a power cycle is likely required. A hard_reset will attempt '
                   'deprogram -> clock-init -> reprogram but may not recover.')
            self._enter_clock_fault(msg, fault='lmk', source=source)
            raise firmware_lib.ClockFault(msg, fault='lmk', status=cls)
        if cls['fault'] == 'lmx':
            msg = ('PLL (LMX2594) unlocked - run hard_reset to recover (reprograms '
                   'and resets BOTH pipelines).')
            self._enter_clock_fault(msg, fault='lmx', source=source)
            raise firmware_lib.ClockFault(msg, fault='lmx', status=cls)

        desired = firmware_lib._configured_clock_source(config) if config else None
        live = firmware_lib.get_clock_source() if desired is not None else None
        if desired is not None and live != desired:
            # Clocks are locked and the firmware is safe to read - this is not a
            # hardware fault, just a pending source change that can only be
            # applied by a reprogram. Reject the operation but leave any running
            # pipeline intact; do not latch a sticky fault.
            msg = (f'Configured clock source ({desired!r}) differs from the live '
                   f'selection ({live!r}); run hard_reset to apply it (reprograms '
                   f'and resets BOTH pipelines).')
            _server_log(f'clock gate: {msg}', source=source)
            raise firmware_lib.ClockFault(msg, fault=None, status=cls)

        return cls

    def _assert_pipeline_ready(self, source='config'):
        """Raise ``RuntimeError`` if the pipeline did not actually come up ready.

        souk_mkid_readout's constructor catches its own block-init failures and
        returns a half-built object, so ensure_ready()/force_ready() can complete
        without raising even when the firmware never initialised (unprogrammed, a
        firmware/register-map mismatch, or a clock problem). Re-run the readiness
        predicates so callers that report success to a client - notably
        set_config/push_config - fail loudly instead of persisting a config that
        never took effect.
        """
        if self.r is None:
            raise RuntimeError('firmware interface was not created (see server log)')

        reason = None
        if firmware_lib.needs_programming(self.r, self.config):
            reason = ('firmware is not programmed with the configured image, or its '
                      'block interfaces failed to build (unsupported firmware?)')
        elif firmware_lib.needs_shared_resource_initialising(self.r, self.config):
            reason = 'shared firmware resources are not initialised'
        elif firmware_lib.needs_pipeline_initialising(self.r, self.config):
            reason = 'pipeline firmware resources are not initialised'

        if reason is not None:
            msg = (f'pipeline did not come up ready on the pushed config: {reason}. '
                   f'The configured .fpg may have failed to program or the board may '
                   f'be running firmware unsupported by this software - check the '
                   f'server log and retry (e.g. hard_reset).')
            _server_log(f'not ready after apply: {reason}', source=source)
            raise RuntimeError(msg)

    def _create_firmware_interfaces(self, source='firmware'):
        """Create firmware interfaces only after the PL clocks are locked."""
        self._require_clocks_locked(source=source)
        fw_config_file = self.config['firmware']['fw_config_file']
        pipeline_id = self.config['firmware']['pipeline_id']
        self.r = firmware_lib.create_standard_readout_interface(
            fw_config_file, pipeline_id)
        self.r_fast = firmware_lib.create_fast_readout_interface(
            fw_config_file, pipeline_id)
        # The software-modulation scheduler keeps its own r_fast; move it to this
        # one, or it would write through a second, soon stale, copy of the LO
        # control registers (firmware_lib.get_control_shadow).
        if getattr(self, 'modulation_sched', None) is not None:
            self.modulation_sched.r_fast = self.r_fast
        # Opt-in DMA read path. Recorded on the module so every
        # get_fast_read_params() call in this process picks it up; the reader
        # falls back to the CPU mapping (with a warning) if the buffer or a DMA
        # channel is unavailable, so a wrong setting degrades rather than fails.
        fw_cfg = self.config.get('firmware', {})
        # (With a stream process, the DMA channel is that process's.)
        if fw_cfg.get('zdma') and self.stream_process is None:
            firmware_lib.ZDMA_ENABLED = True
            firmware_lib.ZDMA_UDMABUF = fw_cfg.get('zdma_udmabuf', 'udmabuf0')
            firmware_lib.ZDMA_CHANNEL = int(fw_cfg.get('zdma_channel', 0))
            _server_log(f"accumulator reads may use ZDMA via "
                        f"{firmware_lib.ZDMA_UDMABUF}, channel "
                        f"{firmware_lib.ZDMA_CHANNEL}", source='firmware')
        else:
            # A push with zdma: false turns it back off.
            firmware_lib.ZDMA_ENABLED = False

        # Advise when the interface did not come up against the loaded image.
        # _require_clocks_locked above already ruled out a PLL/reference fault, so
        # a half-built interface here means the board *is* programmed but with an
        # image the configured .fpg register map does not fit (a manually loaded
        # bitfile, or one whose clock routing yields get_fpga_clock()==0). Log one
        # clear line instead of leaving only souk_mkid_readout's cryptic
        # "FPGA is not clocking" cascade; the caller (ensure_ready/set_config)
        # reprograms with the configured image to recover.
        ok, reason = firmware_lib.interface_is_healthy(self.r)
        if ok:
            # Every fast tone write goes through a RAM copy of the LO control
            # registers; start it from the firmware's current words (~3 ms).
            # Only on a healthy interface: reading an unclocked fabric hangs the PS.
            try:
                firmware_lib.get_control_shadow(self.r_fast, refresh=True)
            except Exception as e:
                _server_log(f'_create_firmware_interfaces: control-register copy not read ({e})',
                            source=source)
            # A previous server process may have left firmware-slot modulation
            # running. This process has no config for it, so it would report "not
            # modulating" and disable_modulation() would take the software path
            # and never stop the mixer. Rest it so hardware matches the state.
            if not self.e_fw_modulation_enabled.is_set():
                try:
                    mixer = self.r_fast.mixer
                    if (mixer.get_slot_mode() == 'auto' or mixer.get_manual_slot() != 0
                            or mixer.get_dwell_accs() != 1):
                        firmware_lib.disable_fw_modulation(self.r_fast)
                        _server_log('firmware-slot modulation left running by a previous '
                                    'server; stopped (slot 0, dwell 1)', source=source)
                except Exception as e:
                    _server_log(f'_create_firmware_interfaces: fw modulation state not '
                                f'checked ({e})', source=source)
        if not ok and self.r is not None and getattr(self.r, 'fpga', None) is not None:
            try:
                programmed = self.r.fpga.is_programmed()
            except Exception:
                programmed = False
            if programmed:
                _server_log(
                    f'_create_firmware_interfaces: interface did not build ({reason}); '
                    f'board is programmed and PLLs locked - loaded firmware does not '
                    f'match config',
                    source=source,
                )
        # The stream process may read the fabric again once it is known good.
        self._fabric_ok = ok
        if ok and self.stream_process is not None:
            self.stream_process.resume()
        return self.r, self.r_fast

    def force_ready(self, level='pipeline'):
        """
        Ensure the firmware is ready up to the requested init level by applying init.

        Forces reprogramming and reinitialisation up to the requested init level.

        level:
          - "server": no firmware operations
          - "firmware": (re)program, then initialise shared resources
          - "pipeline": firmware level + initialise pipeline resources
        """
        if level not in ("server", "firmware", "pipeline"):
            raise ValueError(f"Invalid ready level: {level}")

        if level == "server":
            self.init_server(self.config_file,ensure_ready=False, force_ready=False)
            return

        # This is the explicit recovery path: clear any latched clock fault and
        # attempt the deprogram-first reload (which re-inits the clocks on a
        # blank PL). If the clocks still cannot be locked, re-latch the fault so
        # the server stays at server level with a clear "reset required" status.
        self._clock_fault = None
        try:
            if level == "firmware":
                # 1) Program firmware
                self._pause_stream_process()
                self.r, self.r_fast = firmware_lib.reload_firmware(self.config, r=self.r)
                # 2) Shared resources
                self._pause_stream_process()
                firmware_lib.initialise_shared_resources(self.r, self.config)

                #re-establish firmware interfaces in case they were initially created before programming
                self._create_firmware_interfaces(source='firmware')

                return

            if level == "pipeline":
                # 1) Program firmware
                self._pause_stream_process()
                self.r, self.r_fast = firmware_lib.reload_firmware(self.config, r=self.r)
                # 2) Shared resources
                self._pause_stream_process()
                firmware_lib.initialise_shared_resources(self.r, self.config)
                # 3) Pipeline resources
                self._pause_stream_process()
                firmware_lib.initialise_pipeline_resources(self.r, self.r_fast, self.config)
                self.applied_config = copy.deepcopy(self.config)

                #re-establish firmware interfaces in case they were initially created before programming
                self._create_firmware_interfaces(source='pipeline')

                return
        except firmware_lib.ClockFault as exc:
            self._enter_clock_fault(str(exc), fault=getattr(exc, 'fault', None))
            raise
        return
  

    def init_server(self, config_file,ensure_ready=False, force_ready=False):
        """
        Initialize server runtime + load config + create firmware interfaces.

        ``config_file`` is the configuration to load on startup.

        If ensure_ready is True, bring system to pipeline-ready state

        If force_ready is True, reprogram and bring system to pipeline-ready state

        """

        _server_log_fields('initialising runtime', [
            ('config file', config_file),
            ('ensure ready', ensure_ready),
            ('force ready', force_ready),
        ], source='init')

        #server attributes
        self.config = None
        self.config_file = None
        self.applied_config = None
        self.request_clients = []
        self.stream_clients = []
        self.sweep_task = None
        self.stream_task = None
        self.triggered_stream_task = None
        self.e_stream_enabled = _PublishedEvent(self)
        self.e_stream_stopped = asyncio.Event()     # the inverse, for waiters
        self.e_stream_stopped.set()
        self.e_triggered_stream_enabled = asyncio.Event()
        self.tasks = []
        self.stream_flags = [_PublishedEvent(self) for _ in range(8)]

        #fast frequency modulation state
        self.e_modulation_enabled = asyncio.Event()   # modulation armed (alongside e_stream_enabled)
        self.modulation_params = None                 # prepared bundle (per-point freq words + shared amp/phase + armed maps)
        self.modulation_cfg = None                    # center, offsets, mod_indices, samples_per_point, n_settle
        self.modulation_state = None                  # per-tone observability + revision (served by get_info)
        self.modulation_sched = None                  # ModulationScheduler owning the two control buffers
        self._pending_modulation = None               # latest-wins command applied by the frame producer at a cycle boundary
        self._modulation_owner = None                 # acquisition-owner lock: 'stream' | 'samples' | None
        self._modulation_command_epoch = 0            # invalidates stale in-flight prepare jobs
        self._modulation_revision = 0
        self._modulation_revision_history = {}        # revision -> {center, offsets, mod_indices, autosync, ts}

        #firmware-slot frequency modulation state (v7.11)
        # The mixer holds up to n_slots full combs; the firmware (auto) or the
        # software (manual) switches between them and stamps each accumulation
        # with its live slot. Mutually exclusive with the software modulation
        # above -- both ride the frame[-5] tag word, so only one runs at a time.
        self.e_fw_modulation_enabled = _PublishedEvent(self)  # fw-slot modulation active
        self.fw_modulation_params = None                # prepared per-slot control bundle
        self.fw_modulation_cfg = None                   # center, slot offsets, mod_indices, n_dwell, mode
        self.fw_modulation_state = None                 # get_info payload
        self._fw_modulation_revision = 0
        self._fw_modulation_revision_history = {}       # revision -> {center, slot_offsets, mod_indices, n_dwell, n_settle, mode, ts}
        self._mod_dwell_tag = -1                        # last slot seen by prepare_frame
        self._mod_dwell_pos = 0                          # accumulations into the current dwell
        self._frame_cache = None                        # (n_data, length prefix)
        self._frames_since_yield = 0                    # frames written since the last drain/yield
        self._last_yield = 0.0                          # time.monotonic() of the last drain/yield
        self.loop_timing = np.zeros((LOOP_TIMING_FRAMES, 6))   # ring buffer, see _info_loop_timing
        self._loop_timing_n = 0                         # rows written since the capture began
        self._loop_timing_last = None                   # (perf_counter at last prepare_frame exit, cnt)
        self.loss_records = np.zeros((LOSS_RECORDS, 2 + 6 * LOSS_RECORD_FRAMES))  # see _record_loss
        self._loss_records_n = 0                        # records written since the capture began

        #FFM tone tracking (doc/tone_tracking.md): off by default -- zero
        # behavioural change while None. The TrackingRuntime owns the ring
        # buffer + consumer task; stream_data's hot path only calls tap().
        self.tracking = None

        #firmware interface attributes
        self.r = None
        self.r_fast = None
        self._clock_fault = None        # latched clock fault (issue #14); None = healthy
        self._last_timed_sync = None    # result dict of the last timed_sync_arm (for timed_sync_check)
        self._last_tt_load_unix_s = None  # wall-clock of the last TT *load* (drift reference)
        self.active_tone_indices = None
        self._tone_state_cache = None              # user-order freqs/amps/phases last applied by this server
        self.latest_sweep_results = {}
        self.latest_sweep_data_valid = False
        # Resonator calibration record pushed by a client
        # (set_resonator_calibrations); served in get_info('resonators') and
        # so recorded with every stream. Its validity is worked out on read.
        self.resonator_calibration = None
        self.sweep_progress = 0.0
        self.sweep_state = {'state': 'idle', 'message': 'No sweep in progress'}

        #load config
        self.load_config(config_file, log_source='init')
        for w in check_config_keys(self.config):
            _server_log(f'warning: {w}', source='config')
        self.server_address = '0.0.0.0'
        self.request_server_port = self.config['rfsoc_host']['request_port']
        self.stream_server_port = self.config['rfsoc_host']['stream_port']
        # trigger_source_pin: prefer firmware section, fall back to rfsoc_host for older configs
        self.trigger_source_pin = self.config.get('firmware', {}).get(
            'trigger_source_pin',
            self.config.get('rfsoc_host', {}).get('trigger_source_pin', 0)
        )

        # Capture the launch identity of this server process exactly once. The
        # pipeline and the listening address/ports are fixed when the server is
        # started; a pushed config must not redefine them (see set_config /
        # _enforce_launch_identity).
        if not hasattr(self, 'launch_identity'):
            self.launch_identity = {
                'pipeline_id': self.pipeline_id,
                'address': self.config.get('rfsoc_host', {}).get('address'),
                'request_port': self.request_server_port,
                'stream_port': self.stream_server_port,
            }

        if ensure_ready and force_ready:
            ensure_ready=False

        ready_error = None
        if force_ready:
            self.force_ready(level='pipeline')
        elif ensure_ready:
            try:
                self.ensure_ready(level="pipeline", log_source='init')
            except Exception as e:
                ready_error = e
                self.r = None
                self.r_fast = None
                _server_log(f'ensure_ready failed: {e}', source='init')
                _server_log(
                    'server remains at server level; firmware interfaces were '
                    'not created. Use a client to diagnose and retry '
                    '(ensure_ready / hard_reset)',
                    source='init',
                )

        if self.r_fast is not None:
            # WORKAROUND: measure the accumulator TT correction for this start.
            try:
                firmware_lib.refresh_acc_tt_correction(self.r_fast, source='server start')
            except Exception as e:
                _server_log(f'warning: acc_tt correction not measured: {e}', source='init')

        if self.r is not None:
            #see if we can succesfully load system information
            try:
                self.get_info()
                self.update_active_tone_indices()
            except Exception as e:
                _server_log(f'warning: could not get system information from firmware: {e}', source='init')
                _server_log('try hard reset', source='init')

            firmware_needs_programming = firmware_lib.needs_programming(
                self.r, self.config, verbose=True
            )
            shared_needs_initialising = firmware_lib.needs_shared_resource_initialising(
                self.r, self.config, verbose=True
            )
            pipeline_needs_initialising = firmware_lib.needs_pipeline_initialising(
                self.r, self.config, verbose=True
            )

            if firmware_needs_programming:
                _server_log('warning: firmware needs programming', source='init')
            if shared_needs_initialising:
                _server_log('warning: shared resources need initialising', source='init')
            if pipeline_needs_initialising:
                _server_log('warning: pipeline resources need initialising', source='init')
        elif ready_error is None:
            _server_log(
                'server initialised at server level; firmware interfaces were '
                'not requested',
                source='init',
            )

        # initialise rf peripheral controller (attenuators, amp bypass)
        try:
            self.rf_peripherals = RFPeripheralController(self.config, self.pipeline_id)
        except Exception as e:
            _server_log(f'warning: init failed: {e}', source='rf')
            self.rf_peripherals = None

        if self.rf_peripherals is not None and self.rf_peripherals.enabled:
            _server_log(
                f'frontend initialised: {self.rf_peripherals.attenuator_backend}, '
                f'hardware={_format_log_value(self.rf_peripherals.is_hardware)}',
                source='rf',
            )
            if (self.rf_peripherals.is_hardware
                    or self.rf_peripherals.attenuator_backend == 'fixed'):
                status = self.rf_peripherals.get_status()
                tx_bypass = _format_log_value(status.get('tx_amp_bypass', 'unknown'))
                rx_bypass = _format_log_value(status.get('rx_amp_bypass', 'unknown'))

                # None where the module has no model: a path with no bypass
                # amp (e.g. rx_prototype's RX) has no total_gain_model.
                def _db(value):
                    return 'n/a' if value is None else f'{value:.1f} dB'

                _server_log(
                    f'  TX: atten={_db(status["tx_attenuation_db"])}, '
                    f'amp_bypass={tx_bypass}, '
                    f'total_gain_model={_db(status["tx_total_gain_db"])}',
                    source='rf',
                )
                _server_log(
                    f'  RX: atten={_db(status["rx_attenuation_db"])}, '
                    f'amp_bypass={rx_bypass}, '
                    f'total_gain_model={_db(status["rx_total_gain_db"])}',
                    source='rf',
                )

        # initialise LNA bias controller
        try:
            self.lna_controller = LNABiasController(self.config, self.pipeline_id)
        except Exception as e:
            _server_log(f'warning: bias init failed: {e}', source='lna')
            self.lna_controller = None

        if self.lna_controller is not None and self.lna_controller.enabled:
            _server_log(
                f'bias controller initialised: {self.lna_controller.backend}, '
                f'channel={self.lna_controller.lna_channel}, '
                f'hardware={_format_log_value(self.lna_controller.is_hardware)}',
                source='lna',
            )

        return
   
             
    def init_firmware(self,config_file=None):
        """
        Reprogram firmware (optionally using config_file), then init shared fw resources.
        Does NOT implicitly also init pipeline unless you request ensure_ready("pipeline").
        """
        _server_log_fields('initialising firmware', [
            ('config file', config_file),
        ], source='firmware')
        
        if config_file is not None:
            self.load_config(config_file, log_source='firmware')
       
        self.force_ready(level="firmware")

        return


    def init_pipeline(self, config_file=None):
        """
        Ensure shared resources and pipeline resources are initialised.
        Does not force a reprogram unless needs_programming() says so.
        Does not force shared resource initialisation unless needs_shared_resource_initialising() says so.

        ``config_file`` optionally (re)loads a config first; ``None`` keeps the
        current one.
        """
        _server_log_fields('initialising pipeline', [
            ('config file', config_file),
        ], source='pipeline')

        if config_file is not None:
            self.load_config(config_file, log_source='pipeline')

        
        #ensure pipeline is ready
        self.ensure_ready(level="pipeline", log_source='pipeline')
    
        #force pipeline init
        self._pause_stream_process()
        firmware_lib.initialise_pipeline_resources(self.r, self.r_fast, self.config)
        self.applied_config = copy.deepcopy(self.config)
        if self.stream_process is not None and getattr(self, '_fabric_ok', False):
            self.stream_process.resume()

        return



    def _resolve_request_config_file(self, config_file):
        """Resolve the config file for an init/reset request, with fallback.

        If the caller supplied an explicit path, it is returned (or rejected
        upstream if missing). If the caller supplied None, fall back to
        ``self.config_file`` if it still exists on disk, otherwise to
        ``default_config.lnk``. This handles the case where the active config
        file was deleted out from under the server.
        """
        if config_file is not None:
            return config_file
        if self.config_file and os.path.exists(self.config_file):
            return self.config_file
        if self.default_config and os.path.exists(self.default_config):
            if self.config_file:
                _server_log(
                    f'active config {self.config_file} no longer exists; '
                    f'falling back to {self.default_config}',
                    source='config',
                )
            return self.default_config
        return self.config_file

    def load_config(self, config_file, log_source='config'):
        """
        Load a new configuration file.
        Does not reload or initialise the firmware.
        Uses pipeline-specific directories.

        ``config_file`` is the config path to load (``None`` falls back to the
        pipeline default); ``log_source`` tags this operation's server-log lines.
        """
        requested_config_file = config_file
        if config_file is None:
            config_file = self.default_config
        if not os.path.exists(config_file):
            #print(f'Config file not found {config_file}, searching in {self.user_config_dir}')
            config_file = os.path.join(self.user_config_dir, config_file)
        with open(config_file, 'r') as file:
            config = yaml.safe_load(file)
        if type(config) is str:
            #file contains a link to a config file
            config_file = config
            if not os.path.exists(config_file):
                #print(f'Linked config file not found {config_file}, searching in {self.user_config_dir}')
                config_file = os.path.join(self.user_config_dir, config_file)
            #file is a link, try again using the link contents as the config file path
            with open(config_file,'r') as file:
                config = yaml.safe_load(file)
        if requested_config_file != config_file:
            _server_log(
                f'config loaded: {config_file} (requested {requested_config_file or "default"})',
                source=log_source,
            )
        else:
            _server_log(f'config loaded: {config_file}', source=log_source)
        self.config = config
        self.config_file = config_file
        with open(config_file, 'r') as file:
            self.config_raw_text = file.read()
        if hasattr(self, '_tone_state_cache'):
            self._tone_state_cache = None
            self._seed_tone_state_cache_from_config()

        return config

    def _make_config_default(self, config_file, source='config'):
        """Persist ``config_file`` as this pipeline's reboot/default config."""
        defaultname = self.default_config
        prevname = os.path.join(self.user_config_dir, 'previous_default.lnk')
        config_file = os.path.abspath(config_file)

        current_default = None
        if os.path.exists(defaultname):
            with open(defaultname, 'r') as file:
                current_default = file.read().strip()

        if current_default == config_file:
            _server_log(
                f'default config already current: {defaultname} -> {config_file}',
                source=source,
            )
            return False

        if os.path.exists(defaultname):
            shutil.copy(defaultname, prevname)
            os.chmod(prevname, 0o664)
            if SUDO:
                os.chown(prevname, int(TARGET_UID), int(TARGET_GID))

        with open(defaultname, 'w') as file:
            file.write(config_file)
        os.chmod(defaultname, 0o664)
        if SUDO:
            os.chown(defaultname, int(TARGET_UID), int(TARGET_GID))

        _server_log(
            f'default config updated: {defaultname} -> {config_file}',
            source=source,
        )
        return True

    def _render_config_text(self):
        """YAML text for the active config file.

        ``pull_config()`` deliberately returns the desired/applied config file,
        not a live-state patched view. Runtime hardware state is available via
        status/info calls and can be explicitly captured by the client.
        """
        if self.config_file and os.path.exists(self.config_file):
            with open(self.config_file, 'r') as file:
                return file.read()
        raw = getattr(self, 'config_raw_text', None)
        if raw:
            return raw
        return yaml.dump(self.config, sort_keys=False)

    def set_config(self, config_filename, config_contents, default=True):
        """
        Apply a new configuration and re-initialise the firmware
        If default is true, overwrites the default_config.lnk so that this config is persistent
        Uses pipeline-specific directories.

        Now also applies any modified config parameters in hardware.

        ``config_filename`` is the name to save the config under and
        ``config_contents`` is its text (e.g. uploaded by a client).

        Returns a list of warning strings (e.g. ignored address/port changes)
        for the caller to relay to the client. Raises ``ValueError`` if the
        pushed config targets a different pipeline than the running server.
        """
        # The pipeline and listening address/ports are fixed when the server
        # starts; a client push can only change operational settings. Guard the
        # launch identity before anything is written or applied.
        launch = self.launch_identity
        host = config_contents.get('rfsoc_host', {})
        identity_warnings = []

        # This process was set up for its launch pipeline (firmware interface,
        # config/calibration directories and ports); those don't follow a pushed
        # pipeline change, so switching mid-session leaves the server inconsistent
        # (Issue #12 where the DAC/ADC tiles and user dirs stopped matching). Reject.
        pushed_pid = config_contents.get('firmware', {}).get('pipeline_id', None)
        if pushed_pid is not None and pushed_pid != launch['pipeline_id']:
            raise ValueError(
                f"This config is for pipeline {pushed_pid}, but this server is running "
                f"pipeline {launch['pipeline_id']} (ports {launch['request_port']}/"
                f"{launch['stream_port']}). A server is tied to one pipeline when it "
                f"starts: it sets up the firmware interface, the config and calibration "
                f"directories, and the network ports for that pipeline only. Switching "
                f"the pipeline now would leave those out of step with each other. To "
                f"work on pipeline {pushed_pid}, start a server for it. To use this "
                f"server, set 'firmware.pipeline_id: {launch['pipeline_id']}' in your "
                f"client config."
            )

        # Address/ports can't be rebound by the running process: warn and keep
        # the launch value in the config that gets saved.
        if host.get('address') is not None and host['address'] != launch['address']:
            identity_warnings.append(
                f"Clients cannot modify the server IP address (config requested "
                f"{host['address']!r}, keeping {launch['address']!r}); log in to the "
                f"board to change this.")
            host['address'] = launch['address']
        if host.get('request_port') is not None and host['request_port'] != launch['request_port']:
            identity_warnings.append(
                f"Clients cannot modify the server request port (config requested "
                f"{host['request_port']!r}, keeping {launch['request_port']!r}); log in "
                f"to the board to change this.")
            host['request_port'] = launch['request_port']
        if host.get('stream_port') is not None and host['stream_port'] != launch['stream_port']:
            identity_warnings.append(
                f"Clients cannot modify the server stream port (config requested "
                f"{host['stream_port']!r}, keeping {launch['stream_port']!r}); log in to "
                f"the board to change this.")
            host['stream_port'] = launch['stream_port']

        identity_warnings += check_config_keys(config_contents)

        # The stream process (and its DMA channel) is set up when the server
        # starts, so a push cannot change it: say so rather than ignore it.
        from souk_readout_tools.server import stream_process as sp_mod
        sp = self.stream_process
        fw = config_contents.get('firmware', {})
        if sp_mod.wanted(config_contents) != (sp is not None):
            identity_warnings.append(
                'firmware.stream_process only takes effect when the server starts '
                '(or SOUK_STREAM_PROCESS overrides it); restart the server to apply it.')
        elif sp is not None and (
                bool(fw.get('zdma')), fw.get('zdma_udmabuf', 'udmabuf0'),
                int(fw.get('zdma_channel', 0))) != (
                sp.settings['zdma'], sp.settings['zdma_udmabuf'],
                sp.settings['zdma_channel']):
            identity_warnings.append(
                "firmware.zdma / zdma_udmabuf / zdma_channel are the stream "
                "process's and only take effect when the server starts; restart "
                "the server to apply them.")

        for w in identity_warnings:
            _server_log(w, source='config')

        _server_log_fields('applying config', [
            ('config filename', config_filename),
        ], source='config')

        filename = os.path.join(self.user_config_dir, os.path.basename(config_filename))
        with open( filename, 'w') as file:
            file.write(yaml.dump(config_contents,sort_keys=False))
        os.chmod(filename,0o664)

        if SUDO:
            os.chown(filename,int(TARGET_UID),int(TARGET_GID))

        _server_log(f'saved config: {filename}', source='config')

        self._require_clocks_locked(source='config', config=config_contents)

        # A config that changes the firmware image (a different .fpg than the one
        # the running config named) cannot be applied as a live parameter tweak - it
        # needs a full deprogram/reprogram. needs_programming() compares the config's
        # fpg against the existing self.r *before* it is rebuilt against the new
        # register map, so a config-driven image switch is still caught by name here.
        # force_ready deprograms first and re-applies every config value during
        # pipeline init; applying config to the outgoing image first is pointless and,
        # against a mismatched register map, actively misleading.
        if firmware_lib.needs_programming(self.r, config_contents, verbose=True):
            _server_log('config changes the firmware image; reprogramming', source='config')
            self.load_config(filename, log_source='config')
            self.force_ready(level="pipeline")
            self.applied_config = copy.deepcopy(self.config)
            self.update_active_tone_indices()
        else:
            # The fpg name matches the running config, but self.r is a cached object -
            # it cannot see that the board was reprogrammed underneath us (e.g. an
            # experimental .fpg loaded by hand). Rebuild the interface against the
            # pushed config and re-read the board: if it does not come up healthy
            # (empty block interfaces - wrong image, or one whose clock routing yields
            # get_fpga_clock()==0), this is not a live tweak. Reprogram with the
            # configured image, i.e. do the hard_reset for the operator.
            self.load_config(filename, log_source='config')
            self._create_firmware_interfaces(source='config')
            healthy, reason = firmware_lib.interface_is_healthy(self.r)
            if not healthy:
                _server_log(
                    f'set_config: loaded firmware unusable with config ({reason}); '
                    f'reprogramming', source='config')
                self.force_ready(level="pipeline")
                self.applied_config = copy.deepcopy(self.config)
                self.update_active_tone_indices()
            else:
                # While modulation or tracking drives the tones, the live tone
                # words are theirs (slot offsets, tracked centres): leave them.
                tones_busy = (self.e_fw_modulation_enabled.is_set()
                              or self.e_modulation_enabled.is_set()
                              or (self.tracking is not None and self.tracking.enabled))
                if tones_busy and firmware_lib.get_configured_tone_plan(
                        config_contents)['num_tones'] > 0:
                    msg = ('tones not applied: modulation or tracking is driving them; '
                           'stop it and push again to apply the config\'s tones.')
                    _server_log(msg, source='config')
                    identity_warnings.append(msg)
                firmware_lib.apply_config(config_contents, self.r, self.r_fast,
                                          self.applied_config, tones=not tones_busy)
                self.applied_config = copy.deepcopy(config_contents)
                self.update_active_tone_indices()
                self.ensure_ready(config_file=filename, level="pipeline", log_source='config')

        # Only report success (and persist this config as the default, below) if the
        # pipeline actually came up on it. souk_mkid_readout's constructor swallows
        # block-init failures - it logs a traceback but returns a half-built object -
        # so ensure_ready()/force_ready() can return without raising even though the
        # firmware never initialised. Re-check readiness so the client gets a clear
        # error instead of a false success.
        self._assert_pipeline_ready(source='config')

        # Rebind/rebuild RF peripheral control after ensure_ready() reloads
        # self.config, then apply the requested RF settings to that live dict.
        try:
            self.rf_peripherals = RFPeripheralController(self.config, self.pipeline_id)
            if self.rf_peripherals.enabled:
                self.rf_peripherals.apply_config(config_contents)
        except Exception as e:
            _server_log(f'warning: re-init failed: {e}', source='rf')
            self.rf_peripherals = None

        try:
            self.lna_controller = LNABiasController(self.config, self.pipeline_id)
            if self.lna_controller.enabled:
                self.lna_controller.apply_config(config_contents)
        except Exception as e:
            _server_log(f'warning: bias re-init failed: {e}', source='lna')
            self.lna_controller = None

        # Read when a trigger wait starts, so a pushed pin applies from the next one.
        self.trigger_source_pin = self.config.get('firmware', {}).get(
            'trigger_source_pin',
            self.config.get('rfsoc_host', {}).get('trigger_source_pin', 0)
        )

        if default:
            self._make_config_default(filename, source='config')



        return identity_warnings


    # ------------------------------------------------------------------
    # Structured info system
    # ------------------------------------------------------------------

    DEFAULT_INFO_SECTIONS = [
        'server', 'versions', 'clock', 'timing', 'sync', 'fpga', 'rfdc',
        'pipeline', 'tones', 'rf_frontend', 'lna', 'rfsoc_sensors',
    ]
    ALL_INFO_SECTIONS = DEFAULT_INFO_SECTIONS + [
        'diagnostics', 'config', 'calibrations', 'resonators', 'registers',
        'modulation', 'tracking', 'loop_timing', 'control_shadow',
    ]

    # Sections that only read PS-side state (clock chips over I2C/SPI, sysmon,
    # I2C peripherals, FPGA-manager programming state) and never touch the PL
    # fabric/AXI bus. Under an LMK (reference clock) fault, reading any other
    # section could hang the PS, so get_info restricts itself to these (issue #14).
    FAULT_SAFE_INFO_SECTIONS = [
        'server', 'versions', 'clock', 'rfsoc_sensors', 'rf_frontend', 'lna', 'config',
    ]

    def get_info(self, sections=None):
        """Return system information organised by named sections.

        Parameters
        ----------
        sections : str, list of str, ``'all'``, or ``'list'``, optional
            Which sections to include.  ``None`` returns
            ``DEFAULT_INFO_SECTIONS`` (fast path — excludes diagnostics,
            config, calibrations, resonators, and registers).
            ``'all'`` returns every section including expensive ones.
            ``'list'`` returns a catalogue of the available section names
            (``{'all': [...], 'default': [...]}``) instead of any section data.
            A single section name returns that section dictionary directly.
            A list returns a list of section dictionaries in the same order.
        """
        dispatchers = {
            'server':       self._info_server,
            'versions':     self._info_versions,
            'clock':        self._info_clock,
            'timing':       self._info_timing,
            'sync':         self._info_sync,
            'fpga':         self._info_fpga,
            'rfdc':         self._info_rfdc,
            'pipeline':     self._info_pipeline,
            'tones':        self._info_tones,
            'rf_frontend':  self._info_rf_frontend,
            'lna':          self._info_lna,
            'rfsoc_sensors': self._info_rfsoc_sensors,
            'diagnostics':  self._info_diagnostics,
            'config':       self._info_config,
            'calibrations': self._info_calibrations,
            'resonators':   self._info_resonators,
            'registers':    self._info_registers,
            'modulation': self._info_modulation,
            'tracking': self._info_tracking,
            'loop_timing': self._info_loop_timing,
            'control_shadow': self._info_control_shadow,
        }
        if sections == 'list':
            # Catalogue of available sections (derived from what's actually
            # dispatchable, so it can never drift from the implementation).
            return {
                'all': [s for s in self.ALL_INFO_SECTIONS if s in dispatchers],
                'default': [s for s in self.DEFAULT_INFO_SECTIONS if s in dispatchers],
            }

        # Under an LMK fault the fabric is unsafe to read: restrict to PS-side
        # sections and stub the rest with the reset-required message (issue #14).
        clock_fault = getattr(self, '_clock_fault', None)
        lmk_fault = bool(clock_fault) and clock_fault.get('fault') == 'lmk'

        def _dispatch(name):
            if lmk_fault and name not in self.FAULT_SAFE_INFO_SECTIONS:
                return {'ready': False, 'reset_required': True,
                        'message': clock_fault['message']}
            return dispatchers[name]()

        if sections is None:
            return {
                s: _dispatch(s)
                for s in self.DEFAULT_INFO_SECTIONS
                if s in dispatchers
            }
        if sections == 'all':
            return {
                s: _dispatch(s)
                for s in self.ALL_INFO_SECTIONS
                if s in dispatchers
            }
        if isinstance(sections, str):
            if sections not in dispatchers:
                return {}
            return _dispatch(sections)
        return [_dispatch(s) for s in sections if s in dispatchers]

    def _rf_context(self):
        """RF frontend settings to log with an over-voltage event, or {}."""
        rf = getattr(self, 'rf_peripherals', None)
        context = {}
        if rf is None or not getattr(rf, 'enabled', False):
            return context
        for key, getter in (('rx_attenuation_db', 'get_rx_attenuation'),
                            ('tx_attenuation_db', 'get_tx_attenuation'),
                            ('rx_amp_bypass', 'get_rx_amp_bypass'),
                            ('tx_amp_bypass', 'get_tx_amp_bypass')):
            try:
                context[key] = getattr(rf, getter)()
            except Exception:
                pass
        return context

    async def _acc_tt_monitor(self):
        """WORKAROUND (remove with firmware_lib's acc_tt correction): once a second,
        check the corrected accumulator TT against the mixer's live TT and re-measure
        the correction if a sync or reset has changed it."""
        _server_log(f'acc_tt monitor running (every {ACC_TT_MONITOR_S:g} s)', source='tt')
        last_error = None
        last_skip = None
        checks = 0
        while True:
            await asyncio.sleep(ACC_TT_MONITOR_S)
            skip = ('no fast interface' if self.r_fast is None else
                    'fast interface has no accumulators' if not hasattr(self.r_fast, 'accumulators')
                    else None)
            if skip != last_skip and skip is not None:
                _server_log(f'acc_tt monitor: skipping checks ({skip})', source='tt')
            last_skip = skip
            if skip is not None:
                continue
            try:
                # In a worker thread: a re-measure waits for a PPS (up to 1 s).
                result = await asyncio.get_running_loop().run_in_executor(
                    None, firmware_lib.check_acc_tt_correction, self.r_fast)
                checks += 1
                if checks == 1:
                    _server_log(f'acc_tt monitor: first check, stamp {result["lag_s"] * 1e6:+.0f} us '
                                f'behind mix_tt, mix_tt {result["since_pps_s"]:.3f} s after '
                                f'the last PPS', source='tt')
                last_error = None
            except Exception as e:
                message = f'{type(e).__name__}: {e}'
                if message != last_error:
                    print(f'acc_tt monitor: {message}')
                last_error = message

    async def _adc_overvoltage_monitor(self):
        """Read the ADC over-voltage flag every ADC_OVERVOLTAGE_MONITOR_S, logging trips.

        Read-only: a trip is logged (firmware_lib.adc_overvoltage_events and
        the journal), never released here.
        """
        _server_log(f'ADC over-voltage monitor running (every {ADC_OVERVOLTAGE_MONITOR_S:g} s)',
                    source='rfdc')
        last_error = None
        while True:
            await asyncio.sleep(ADC_OVERVOLTAGE_MONITOR_S)
            if self.r is None or self.config is None or not hasattr(self.r, 'rfdc'):
                continue
            try:
                _, flags = firmware_lib.check_rfdc_rts_events(self.r)
                if not flags.get('rts_available'):
                    continue
                latched = bool(flags.get('rts_over_voltage', False))
                changed = latched != firmware_lib.adc_overvoltage_logged_latched()
                firmware_lib.note_adc_overvoltage(
                    self.r, self.config, self.r_fast, 'monitor', latched=latched,
                    context=self._rf_context() if changed else None)
                last_error = None
            except Exception as e:
                message = f'{type(e).__name__}: {e}'
                if message != last_error:
                    print(f'ADC over-voltage monitor: {message}')
                last_error = message

    async def _overvoltage_after_change(self, source, wait=True):
        """After a level change: watch for an ADC over-voltage trip, release it once.

        Returns fields to merge into the response: ``adc_overvoltage`` (the
        release event) and a ``warning``, or ``{}`` when nothing tripped. A trip
        that recurs after the release is left to the hardware protection and
        reported (``still_over_voltage``); the settings are not reverted.
        """
        try:
            if wait:
                await asyncio.sleep(firmware_lib.ADC_OVERVOLTAGE_WATCH_S)
            context = self._rf_context()
            event = firmware_lib.release_adc_overvoltage(
                self.r, self.config, source, watch_s=0.0, r_fast=self.r_fast,
                context=context)
            if event is None:
                return {}
            await asyncio.sleep(firmware_lib.ADC_OVERVOLTAGE_WATCH_S)
            still = firmware_lib.note_adc_overvoltage(
                self.r, self.config, self.r_fast, f'{source} (after release)',
                context=context)
            event['still_over_voltage'] = bool(still)
            if still:
                warning = (f'ADC over-voltage after {source}: released, but it tripped again, so '
                           f'the ADC DSA is held at {firmware_lib.ADC_OVERVOLTAGE_DSA_DB} dB '
                           '(get_dsa does not show this). Reduce the input level '
                           '(more RX attenuation or less TX power).')
            else:
                warning = (f'ADC over-voltage tripped after {source}; released (the DSA was '
                           'rewritten) and it has not recurred. The input is close to the limit.')
            print(f'WARNING: {warning}')
            return {'adc_overvoltage': event, 'warning': warning}
        except Exception as e:
            print(f'ADC over-voltage check after {source} failed: {type(e).__name__}: {e}')
            return {}

    def health_check(self):
        """Compact health summary for intermittent polling."""
        # Initialisation level
        programmed = self.r is not None and firmware_lib.fpga_programmed(self.r)
        shared_ready = programmed and hasattr(self.r, 'autocorr')
        pipeline_ready = (shared_ready and hasattr(self.r, 'accumulators')
                          and len(self.r.accumulators) > 0
                          and self.r.mixer.get_acc_len() > 0)
        if pipeline_ready:
            init_level = 'pipeline'
        elif shared_ready:
            init_level = 'shared'
        elif programmed:
            init_level = 'programmed'
        else:
            init_level = 'not_programmed'

        clock = firmware_lib.get_clock_status()
        timing = get_timing_status(timeout_s=0.2)

        # Diagnostics — only run if pipeline is ready
        adc_sat = dac_sat = dsp_ovf = False
        if pipeline_ready:
            try:
                adc_sat, _ = firmware_lib.check_input_saturation(
                    self.r, self.r_fast, iterations=10, verbose=False)
            except Exception:
                pass
            try:
                dac_sat, _ = firmware_lib.check_output_saturation(
                    self.r_fast, iterations=10, verbose=False)
            except Exception:
                pass
            try:
                dsp_ovf, _ = firmware_lib.check_dsp_overflow(
                    self.r, duration_s=0.05, verbose=False)
            except Exception:
                pass

        # RTS events (read only: never cleared here)
        rts_any = False
        overvoltage = None
        dsa_programmed = dsa_effective = None
        try:
            rts_any, rts_flags = firmware_lib.check_rfdc_rts_events(self.r, clear=False)
            if rts_flags.get('rts_available'):
                overvoltage = bool(rts_flags.get('rts_over_voltage', False))
                tile, block = firmware_lib._adc_tile_block(self.config)
                dsa_programmed = int(self.r.rfdc.core.get_dsa(tile, block)['dsa'])
                dsa_effective = firmware_lib.effective_adc_dsa_db(dsa_programmed, overvoltage)
        except Exception:
            pass
        overvoltage_events = firmware_lib.adc_overvoltage_events()

        # Tone count
        tone_count = 0
        if pipeline_ready:
            try:
                tone_count = len(firmware_lib.get_tone_frequencies(self.r, self.r_fast, self.config))
            except Exception:
                pass

        # Tone-tracking health (compact summary; full detail via
        # get_info('tracking')).
        tracking_summary = None
        resonators_tracking = False
        max_detuning_hz = None
        if self.tracking is not None:
            try:
                # Cached snapshot (O(1) on the event loop; rebuilt off-loop
                # by the tracking consumer) -- health_check runs on the loop.
                tracking_summary = self.tracking.status()['summary']
                resonators_tracking = bool(tracking_summary['enabled']
                                           and not tracking_summary['dry_run'])
                max_detuning_hz = tracking_summary['max_abs_center_detuning_hz']
            except Exception:
                pass

        clock_fault = getattr(self, '_clock_fault', None)
        return {
            'initialisation_level': init_level,
            'clock_locked': clock.get('all_locked', False),
            'reset_required': bool(clock_fault),
            'clock_fault_message': clock_fault['message'] if clock_fault else None,
            'timing_ready': timing.get('ready_for_firmware_sync', False),
            'timing_state': timing.get('state'),
            'streaming': self._stream_running(),
            'triggered_streaming': self.e_triggered_stream_enabled.is_set() and self.triggered_stream_task is not None and not self.triggered_stream_task.done(),
            'modulation_streaming': self.e_modulation_enabled.is_set(),
            'sweeping': self.sweep_task is not None and not self.sweep_task.done(),
            'rts_events': rts_any,
            # A latched trip holds the ADC DSA at 15 dB, unseen by get_dsa.
            'adc_overvoltage': overvoltage,
            'adc_dsa_programmed_db': dsa_programmed,
            'adc_dsa_effective_db': dsa_effective,
            'adc_overvoltage_events': len(overvoltage_events),
            'adc_overvoltage_last': overvoltage_events[-1] if overvoltage_events else None,
            'adc_saturated': adc_sat,
            'dac_saturated': dac_sat,
            'dsp_overflow': dsp_ovf,
            'rf_frontend_available': (getattr(self, 'rf_peripherals', None) is not None
                                      and self.rf_peripherals.enabled
                                      and self.rf_peripherals.is_hardware),
            'lna_available': (getattr(self, 'lna_controller', None) is not None
                              and self.lna_controller.enabled
                              and self.lna_controller.is_hardware),
            'tone_count': tone_count,
            'client_count': len(self.request_clients),
            'resonators_tracking': resonators_tracking,
            'max_detuning_hz': max_detuning_hz,
            'tracking': tracking_summary,
        }

    # -- Section helpers for get_info --

    def _info_server(self):
        programmed = self.r is not None and firmware_lib.fpga_programmed(self.r)
        shared_ready = programmed and hasattr(self.r, 'autocorr')
        pipeline_ready = (shared_ready and hasattr(self.r, 'accumulators')
                          and len(self.r.accumulators) > 0
                          and self.r.mixer.get_acc_len() > 0)
        if pipeline_ready:
            init_level = 'pipeline'
        elif shared_ready:
            init_level = 'shared'
        elif programmed:
            init_level = 'programmed'
        else:
            init_level = 'not_programmed'

        now_unix_s = time.time()
        try:
            with open('/proc/uptime', 'r') as fh:
                board_uptime_s = float(fh.read().split()[0])
        except Exception:
            board_uptime_s = None

        return {
            'ready': True,
            'process_name': self.process_name,
            'ip_addresses': self.ip_addresses,
            'pipeline_id': self.pipeline_id,
            'pipeline_dirs': self.pipeline_dirs,
            'pwd': os.getcwd(),
            'sys_executable': sys.executable,
            'sys_argv': sys.argv,
            'uname': (os.uname().nodename + ' ' + os.uname().sysname + ' '
                      + os.uname().release + ' ' + os.uname().version
                      + ' ' + os.uname().machine),
            'python_version': sys.version,
            'server_version': importlib.metadata.version('souk_readout_tools'),
            'config_file': self.config_file,
            'initialisation_level': init_level,
            'reset_required': bool(getattr(self, '_clock_fault', None)),
            'clock_fault_message': (self._clock_fault['message']
                                    if getattr(self, '_clock_fault', None) else None),
            'current_time_unix_s': now_unix_s,
            'current_time_iso': datetime.datetime.fromtimestamp(now_unix_s, datetime.timezone.utc).isoformat(),
            'server_start_unix_s': self.server_start_unix_s,
            'server_start_iso': datetime.datetime.fromtimestamp(self.server_start_unix_s, datetime.timezone.utc).isoformat(),
            'server_uptime_s': now_unix_s - self.server_start_unix_s,
            'board_uptime_s': board_uptime_s,
            'request_clients': len(self.request_clients),
            'request_client_addrs': [c.get_extra_info('peername') for c in self.request_clients],
            'stream_clients': len(self.stream_clients),
            'stream_client_addrs': [c.get_extra_info('peername') for c in self.stream_clients],
            'streaming': self._stream_running(),
            'triggered_streaming': (self.e_triggered_stream_enabled.is_set()
                                    and self.triggered_stream_task is not None
                                    and not self.triggered_stream_task.done()),
            'modulation_streaming': self.e_modulation_enabled.is_set(),
            'sweeping': self.sweep_task is not None and not self.sweep_task.done(),
            'task_count': len(self.tasks),
            'latest_sweep_data_valid': self.latest_sweep_data_valid,
            'firmware_interface_exists': bool(self.r),
            'firmware_interface_ready': bool(self.r) and hasattr(self.r, 'accumulators'),
            'firmware_fast_interface_exists': bool(self.r_fast),
            'firmware_fast_interface_ready': bool(self.r_fast) and hasattr(self.r_fast, 'adc_clk_hz'),
        }

    def _info_versions(self):
        return firmware_lib.info_versions()

    def _info_clock(self):
        return firmware_lib.info_clock()

    def _info_timing(self):
        timing = get_timing_summary(timeout_s=0.2)
        # Fold the firmware-sync readiness verdict (a pure function of the summary) into
        # the timing view, so get_info('timing') reports ptp_ready / pps_active / can_sync
        # directly. PS-side only -- no firmware access, stays fault-safe.
        try:
            timing['sync_readiness'] = report_sync_readiness(timing.get('summary', {}))
        except Exception:
            pass
        return timing

    def _instant_drift(self, pps_boundary_offset_s, now_unix_s):
        """Instant TT-vs-PPS drift from the accumulated boundary offset and the time since
        the last TT *load* (update_internal_time) -- the moment the offset was last ~0,
        verified on hardware to be the only thing that re-zeroes it (a sync/mrst does not).
        The PPS-aligned load second is cached in self._last_tt_load_unix_s (this session).
        ``now_unix_s`` is the current firmware last-PPS second, so the elapsed time is a
        clean firmware-firmware difference.

        Returns (drift_ppm, tt_loaded_unix_s, tt_loaded_utc, time_since_tt_load_s). drift_ppm
        is None when no load has happened this session or too little time has elapsed (< ~2 s,
        ill-conditioned -- use timed_sync_check(resample_drift=True) then).
        """
        loaded = self._last_tt_load_unix_s
        if loaded is None:
            return None, None, None, None
        elapsed = now_unix_s - loaded
        drift_ppm = (pps_boundary_offset_s / elapsed) * 1e6 if elapsed >= 2.0 else None
        return drift_ppm, loaded, unix_to_iso(loaded), elapsed

    def _info_sync(self):
        """Firmware timed-sync status for ``get_info('sync')``.

        Alignment, instant drift, and the last firmware sync (time since, drift), plus the
        readiness gate. Reads the fabric (r_fast) via timed_sync_alignment, so it is NOT
        fault-safe and returns an ``available: False`` stub when the pipeline is not ready
        or a clock fault is set. Fast -- the drift is the instant estimate (no sampling).
        """
        if self.r_fast is None:
            return {'available': False,
                    'reason': 'firmware interface not ready (pipeline not initialised)'}
        if self._clock_fault:
            return {'available': False, 'reason': self._clock_fault['message']}
        align = firmware_lib.timed_sync_alignment(self.r_fast)
        ready = report_sync_readiness(get_timing_summary(timeout_s=0.2)['summary'])
        ever_synced = self._last_timed_sync is not None
        aligned = bool(abs(align['pps_boundary_offset_s']) < DEFAULT_ALIGN_TOL_S)
        # The firmware tt_sync register survives a server restart, so a board can be synced
        # even if THIS session did not arm it; treat either as "has been synced".
        synced = align['last_sync_tt'] is not None or ever_synced
        state = 'never_synced' if not synced else ('aligned' if aligned else 'drifted')
        drift_ppm, tt_loaded_unix_s, tt_loaded_utc, time_since_tt_load_s = \
            self._instant_drift(align['pps_boundary_offset_s'], align['last_pps_unix_s'])
        # Everything above is the sync block's PPS-latched TT; streams carry the
        # accumulator's, which can be far off while the sync block looks fine.
        anchor = self._time_anchor()
        if anchor is None:
            anchor = {'tt_unix_s': None, 'tt_offset_s': None, 'tt_ok': None}
        acc_tt = {
            'acc_tt_unix_s': anchor['tt_unix_s'],
            'acc_tt_utc': unix_to_iso(anchor['tt_unix_s']),
            'acc_tt_offset_s': anchor['tt_offset_s'],
            'acc_tt_ok': anchor['tt_ok'],
            # WORKAROUND: the measured acc_tt error already subtracted from the above
            # and from every stamp (firmware_lib.refresh_acc_tt_correction)
            'acc_tt_correction_s': anchor.get('acc_tt_correction_s'),
        }
        if anchor['tt_ok'] is False:
            acc_tt['acc_tt_warning'] = (
                f"accumulator TT (the one streams carry) is {anchor['tt_offset_s']:+.1f} s "
                'off the server clock')
        return {
            **acc_tt,
            'available': True,
            'state': state,
            'ever_synced': ever_synced,
            'readiness': {'ptp_ready': ready['ptp_ready'], 'pps_active': ready['pps_active'],
                          'can_sync': ready['can_sync']},
            'aligned': aligned,
            'align_tol_s': DEFAULT_ALIGN_TOL_S,
            'pps_boundary_offset_s': align['pps_boundary_offset_s'],
            'system_offset_s': align['system_offset_s'],
            'last_pps_unix_s': align['last_pps_unix_s'],
            'last_pps_utc': align['last_pps_utc'],
            'last_sync_tt': align['last_sync_tt'],
            'last_sync_unix_s': align['last_sync_unix_s'],
            'last_sync_utc': align['last_sync_utc'],
            'time_since_last_sync_s': align['time_since_last_sync_s'],
            'time_since_last_sync': format_duration_s(align['time_since_last_sync_s']),
            'tt_loaded_unix_s': tt_loaded_unix_s,
            'tt_loaded_utc': tt_loaded_utc,
            'time_since_tt_load_s': time_since_tt_load_s,
            'drift_ppm': drift_ppm,
            'drift_offset_s': align['pps_boundary_offset_s'],
            'last_armed': self._last_timed_sync,
        }

    def _info_fpga(self):
        return firmware_lib.info_fpga(self.r, self.r_fast)

    def _info_rfdc(self):
        return firmware_lib.info_rfdc(self.r, self.config)

    def _info_pipeline(self):
        return firmware_lib.info_pipeline(self.r)

    def _info_tones(self):
        info = firmware_lib.info_tones(
            self.r, self.r_fast, self.config, rf_peripherals=self.rf_peripherals)
        # Compact unified modulation hint so a get_info('tones') caller sees which
        # engine is active without the full per-tone detail (in 'modulation').
        try:
            m = self._info_modulation()
            info['modulation'] = {
                'engine': m.get('engine'),
                'enabled': bool(m.get('enabled')),
                'mode': m.get('mode'),
                'num_points': m.get('num_points', 0),
                'any_beyond_half_bin': bool(m.get('any_beyond_half_bin')),
                'any_at_limit': bool(m.get('needs_recenter')),
            }
        except Exception:
            pass
        return info

    def _info_modulation(self):
        """
        Return the unified modulation state for ``get_info('modulation')``.

        Software and firmware-slot modulation are mutually exclusive; this reports
        whichever is active as a single payload with an ``engine`` field
        (``'fw'`` | ``'sw'`` | ``None``). When neither is enabled it reports the
        resident (last-armed) config, or an off stub if nothing was ever armed.
        Pure read (no hardware access).
        """
        fw_on = self.e_fw_modulation_enabled.is_set()
        sw_on = self.e_modulation_enabled.is_set()
        if fw_on:
            engine, state = 'fw', self._info_fw_modulation()
        elif sw_on:
            engine, state = 'sw', self._info_tone_modulation()
        elif self.fw_modulation_state is not None:
            engine, state = 'fw', self._info_fw_modulation()
        elif self.modulation_state is not None or self._pending_modulation is not None:
            engine, state = 'sw', self._info_tone_modulation()
        else:
            return {'engine': None, 'enabled': False, 'num_points': 0, 'tones': []}
        state = dict(state)
        state['engine'] = engine
        return state

    def _info_tone_modulation(self):
        """
        Return the cached software-modulation state (the ``sw`` half of
        ``get_info('modulation')``).

        This is a pure read of the applied or pending modulation state — it
        performs **no hardware access**, so a client can poll it without
        perturbing the streaming hot loop. ``enabled`` is refreshed from the live
        event so it always reflects the current armed/paused state. Returns a
        minimal ``{'enabled': False, ...}`` stub when modulation has never been
        armed.
        """
        state = self._current_modulation_info_state()
        if state is None:
            return {'enabled': False, 'num_points': 0, 'tones': []}
        # Reflect the live armed flag (state snapshot may predate a pause/resume).
        state['enabled'] = bool(self.e_modulation_enabled.is_set())
        return state

    def _info_fw_modulation(self):
        """
        Return the cached firmware-slot modulation state (the ``fw`` half of
        ``get_info('modulation')``). Pure read (no hardware access); ``enabled``
        is refreshed from the live event. Returns a minimal stub when firmware-slot
        modulation has never been armed.
        """
        if self.fw_modulation_state is None:
            return {'enabled': False, 'n_slots': 0, 'tones': []}
        state = copy.deepcopy(self.fw_modulation_state)
        state['enabled'] = bool(self.e_fw_modulation_enabled.is_set())
        return state

    def _current_modulation_info_state(self):
        """
        Return a copy of the best modulation state to expose through ``get_info``.

        A freshly accepted ``enable_modulation`` / ``update_modulation`` command
        may be pending until the next frame producer starts. Surface that pending
        state so clients can see the armed configuration before the first
        streamed/captured frame applies it to hardware.
        """
        cmd = self._pending_modulation
        if cmd is not None and cmd.get('op') in ('enable', 'update', 'recenter'):
            state = copy.deepcopy(cmd.get('state'))
            if isinstance(state, dict):
                state['pending_op'] = cmd.get('op')
                return state
        if self.modulation_state is None:
            return None
        return copy.deepcopy(self.modulation_state)

    def _info_rf_frontend(self):
        rf = getattr(self, 'rf_peripherals', None)
        rf_cfg = self.config.get('rf_frontend', {})
        attn_cfg   = rf_cfg.get('attenuator', {}) or {}
        mixerless_cfg = rf_cfg.get('mixerless_module', {}) or {}

        if rf is None or not rf.enabled:
            return {'ready': False, 'connected': rf_cfg.get('connected', False)}

        status = rf.get_status()
        info = {
            'ready': True,
            'connected': rf_cfg.get('connected', False),
            'hardware_id': rf_cfg.get('hardware_id'),
            'hardware_available': rf.is_hardware,
            'controllable': rf.is_controllable,
            'supports_bypass_amps': rf.supports_bypass_amps,
            'bypass_amp_paths': [p for p in ('tx', 'rx') if rf.has_bypass_amp(p)],
            'attenuator_backend': rf.attenuator_backend,
            'rf_channel': status.get('rf_channel', mixerless_cfg.get('rf_channel')),
        }
        if mixerless_cfg.get('connected', False):
            info['mixerless_module_model'] = rf.mixerless_model

        # Backend-specific identity
        if rf.attenuator_backend == 'rudat':
            info['rudat_tx_serial'] = attn_cfg.get('rudat_tx_serial')
            info['rudat_rx_serial'] = attn_cfg.get('rudat_rx_serial')

        # Live state from hardware, or explicit fixed values from config.
        if rf.is_hardware or rf.attenuator_backend == 'fixed':
            tx_total_gain_model = status.get('tx_total_gain_db')
            rx_total_gain_model = status.get('rx_total_gain_db')
            tx_total_gain_cal = firmware_lib.estimate_rf_total_gain_from_config(
                self.config, status, 'tx')
            rx_total_gain_cal = firmware_lib.estimate_rf_total_gain_from_config(
                self.config, status, 'rx')
            info['tx_attenuation_db'] = status.get('tx_attenuation_db')
            info['rx_attenuation_db'] = status.get('rx_attenuation_db')
            info['tx_total_gain_db'] = (
                tx_total_gain_cal
                if tx_total_gain_cal is not None else tx_total_gain_model
            )
            info['rx_total_gain_db'] = (
                rx_total_gain_cal
                if rx_total_gain_cal is not None else rx_total_gain_model
            )
            info['tx_total_gain_source'] = (
                'calibrated_config'
                if tx_total_gain_cal is not None else 'peripheral_model'
            )
            info['rx_total_gain_source'] = (
                'calibrated_config'
                if rx_total_gain_cal is not None else 'peripheral_model'
            )
            info['tx_total_gain_model_db'] = tx_total_gain_model
            info['rx_total_gain_model_db'] = rx_total_gain_model
            info['tx_total_gain_calibrated_estimate_db'] = tx_total_gain_cal
            info['rx_total_gain_calibrated_estimate_db'] = rx_total_gain_cal
            info['tx_input_1db_comp_dbm'] = status.get('tx_input_1db_comp_dbm')
            info['rx_input_1db_comp_dbm'] = status.get('rx_input_1db_comp_dbm')
        else:
            info['tx_attenuation_db'] = None
            info['rx_attenuation_db'] = None
            info['tx_total_gain_db'] = None
            info['rx_total_gain_db'] = None
            info['tx_total_gain_source'] = None
            info['rx_total_gain_source'] = None
            info['tx_total_gain_model_db'] = None
            info['rx_total_gain_model_db'] = None
            info['tx_total_gain_calibrated_estimate_db'] = None
            info['rx_total_gain_calibrated_estimate_db'] = None
            info['tx_input_1db_comp_dbm'] = None
            info['rx_input_1db_comp_dbm'] = None

        # Bypass-amp state (only when the mixerless module is the active
        # frontend; a path with no bypass amp reads as never bypassed)
        if 'tx_amp_bypass' in status:
            tx_amp_bypass = status.get('tx_amp_bypass')
            rx_amp_bypass = status.get('rx_amp_bypass')
            tx_amp_model = status.get('tx_bypass_amp_s21_db')
            rx_amp_model = status.get('rx_bypass_amp_s21_db')
            tx_amp_cal = (
                firmware_lib.estimate_rf_bypass_amp_s21_from_config(
                    self.config, 'tx', bool(tx_amp_bypass))
                if tx_amp_bypass is not None else None
            )
            rx_amp_cal = (
                firmware_lib.estimate_rf_bypass_amp_s21_from_config(
                    self.config, 'rx', bool(rx_amp_bypass))
                if rx_amp_bypass is not None else None
            )
            info['tx_amp_bypass'] = status.get('tx_amp_bypass')
            info['rx_amp_bypass'] = status.get('rx_amp_bypass')
            info['tx_bypass_amp_s21_db'] = (
                tx_amp_cal if tx_amp_cal is not None else tx_amp_model
            )
            info['rx_bypass_amp_s21_db'] = (
                rx_amp_cal if rx_amp_cal is not None else rx_amp_model
            )
            info['tx_bypass_amp_s21_source'] = (
                'calibrated_config'
                if tx_amp_cal is not None else 'peripheral_model'
            )
            info['rx_bypass_amp_s21_source'] = (
                'calibrated_config'
                if rx_amp_cal is not None else 'peripheral_model'
            )
            info['tx_bypass_amp_s21_model_db'] = tx_amp_model
            info['rx_bypass_amp_s21_model_db'] = rx_amp_model
            info['tx_bypass_amp_s21_calibrated_estimate_db'] = tx_amp_cal
            info['rx_bypass_amp_s21_calibrated_estimate_db'] = rx_amp_cal

        # Updownconverter characterisation (from config, flat keys)
        for key in ('tx_mixer_lo_frequency_hz', 'rx_mixer_lo_frequency_hz',
                     'tx_mixer_sideband', 'rx_mixer_sideband',
                     'tx_mixer_conversion_loss_db', 'rx_mixer_conversion_loss_db',
                     'tx_combiner_loss_db', 'rx_combiner_loss_db',
                     'tx_if_s21_db', 'rx_if_s21_db',
                     'tx_rf_s21_db', 'rx_rf_s21_db',
                     'loopback'):
            info[key] = rf_cfg.get(key)

        # Mixerless-module measured calibration overrides.
        for key in ('tx_amp_enabled_s21_db', 'tx_amp_bypassed_s21_db',
                     'tx_amp_bypass_delta_s21_db',
                     'rx_amp_enabled_s21_db', 'rx_amp_bypassed_s21_db',
                     'rx_amp_bypass_delta_s21_db',
                     'tx_group_delay_ns', 'rx_group_delay_ns'):
            info[key] = mixerless_cfg.get(key)
        # The P1dB keys above already hold the value in effect -- the override,
        # the component model, or for rx_prototype the override plus the RX
        # attenuation -- so the raw config value only fills a gap.
        for key in ('tx_input_1db_comp_dbm', 'rx_input_1db_comp_dbm'):
            if info.get(key) is None:
                info[key] = mixerless_cfg.get(key)

        return info

    def _info_lna(self):
        lna = getattr(self, 'lna_controller', None)
        cryo_cfg = self.config.get('cryostat', {})
        lna_cfg = cryo_cfg.get('lna_bias', {})

        if lna is None or not lna.enabled:
            return {
                'ready': False,
                'enabled': lna_cfg.get('enabled', False),
                'cryostat_connected': cryo_cfg.get('connected', False),
            }

        lna_status = lna.get_status()
        info = {
            'ready': True,
            'enabled': True,
            'cryostat_connected': cryo_cfg.get('connected', False),
            'hardware_available': lna.is_hardware,
            'controllable': lna.is_controllable,
            'backend': lna.backend,
            'lna_channel': lna.lna_channel,
            'bias_voltage_v': lna_status.get('bias_voltage_v'),
            'soft_off': lna_status.get('soft_off', False),
            'method': lna_status.get('method', lna.DEFAULT_METHOD),
            'blind': lna_status.get('blind', lna.DEFAULT_BLIND),
            'lna_model': cryo_cfg.get('lna_model'),
            'hw_version': lna_status.get('hw_version'),
            'supports_output_enable': lna_status.get(
                'supports_output_enable', False),
            'service_endpoint': lna_status.get('service_endpoint'),
        }

        # Bias readings -- only this pipeline's LNA channel. Reading all 14
        # channels over I2C costs ~2.5s; a single channel is ~14x faster and is
        # all that's relevant to this server's pipeline.
        if lna.is_hardware:
            try:
                info['bias_readings'] = {
                    lna.lna_channel: lna.get_lna_bias_status()
                }
            except Exception:
                info['bias_readings'] = None
        elif lna.backend == 'fixed':
            info['bias_readings'] = {
                lna.lna_channel: lna.get_lna_bias_status()
            }
        else:
            info['bias_readings'] = None

        return info

    def _info_rfsoc_sensors(self):
        return firmware_lib.info_rfsoc_sensors()

    def _info_diagnostics(self):
        return firmware_lib.info_diagnostics(self.r, self.r_fast, self.config)

    def _info_config(self):
        config_text = self._render_config_text()
        config_id = None
        try:
            config_id = self.config.get('config', {}).get('config_id')
        except Exception:
            pass

        matches_applied = False
        if self.applied_config is not None and self.config is not None:
            try:
                matches_applied = self.config == self.applied_config
            except Exception:
                pass

        return {
            'ready': True,
            'config_file': self.config_file,
            'config_id': config_id,
            'config_text': config_text,
            'config_matches_applied': matches_applied,
        }

    def _info_calibrations(self):
        return firmware_lib.info_calibrations(self.r, self.r_fast, self.config)

    def _current_tone_frequencies(self):
        """The tones' frequencies now: the applied modulation centres while
        modulation is armed (tracking moves them), else a live hardware read."""
        cfg = (self.fw_modulation_cfg if self.e_fw_modulation_enabled.is_set()
               else self.modulation_cfg if self.e_modulation_enabled.is_set()
               else None)
        if cfg is not None:
            return np.asarray(cfg['center'], dtype=float)
        try:
            return np.asarray(firmware_lib.get_tone_frequencies(
                self.r, self.r_fast, self.config), dtype=float)
        except Exception:
            return None

    def _info_resonators(self):
        """The resonator calibration record a client pushed.

        ``set_resonator_calibrations`` stores it; every stream sidecar records
        ``get_info('all')``, so it travels with each recording and the analysis
        tools use it by default (``resonator.calibration_from_data``).
        Staleness is per tone and worked out afresh on each read, never
        cached: a tone no longer active, or tuned over five linewidths from
        its calibrated resonance, is dropped from the served ``record`` and
        listed in ``stale_tones``; the rest stays valid.
        """
        from souk_readout_tools.resonator import (calibration_record_subset,
                                                  stale_calibration_tones)
        pushed = getattr(self, 'resonator_calibration', None)
        if pushed is None:
            return {'ready': False, 'valid': False, 'source': None,
                    'invalid_reason': 'no calibration pushed', 'record': None}
        record = pushed['record']
        stale = stale_calibration_tones(record, self._current_tone_frequencies())
        usable = calibration_record_subset(
            record, [t for t in record['tone_indices'] if int(t) not in stale])
        n = len(record['tone_indices'])
        reason = None
        if stale:
            reason = (f'{len(stale)} of {n} calibrated tones stale: '
                      + '; '.join(f'tone {t} {why}' for t, why in list(stale.items())[:5]))
        return {'ready': True, 'valid': bool(usable['tone_indices']),
                'invalid_reason': reason,
                'stale_tones': {str(t): why for t, why in stale.items()},
                'n_pushed_tones': n,
                'source': 'client', 'pushed_unix': pushed['pushed_unix'],
                'record': usable}

    def _chain_info(self):
        """The RX chain state (for recorded_rx_gain_ratio), or None."""
        try:
            return {'rf_frontend': self._info_rf_frontend(), 'rfdc': self._info_rfdc(),
                    'pipeline': self._info_pipeline()}
        except Exception:
            return None

    def _tracking_calibrations(self, tone_indices):
        """The calibrations tracking centres with, their source and RX gain.

        Only the record the client pushed (``set_resonator_calibrations``) --
        the same calibration the analysis of the recording uses. The server
        does no fitting: tones the record does not cover are left alone, and
        without a valid record this raises. The RX gain ratio between the
        record's sweep and the chain now is divided out. Runs in to_thread:
        the validity check reads the tone frequencies.
        """
        from souk_readout_tools.resonator import (calibrations_from_record,
                                                  recorded_rx_gain_ratio)
        status = self._info_resonators()
        if not status['valid']:
            raise ValueError(
                f'no usable resonator calibration ({status["invalid_reason"]}): '
                'push one with client.set_resonator_calibrations(fits, '
                'sweep_data=sweep); the server does no fitting')
        calibrations = calibrations_from_record(
            status['record'], tones=[int(t) for t in tone_indices])
        if not calibrations:
            raise ValueError('the pushed resonator calibration covers none of '
                             'the modulated tones')
        ratio = recorded_rx_gain_ratio(status['record'], self._chain_info())
        return calibrations, 'client', 1.0 if ratio is None else ratio

    def _info_registers(self):
        """Full firmware register dump — placeholder."""
        return {'ready': False, 'available': False, 'dump': None}

    async def handle_request_client(self, reader, writer):
        """
        Handle a request client connection.
        This function is called when a new client connects to the request server.
        The client can send requests to the server to get and set parameters, initialize the firmware, enable and disable streaming, and perform sweeps and retuning.
        """
        addr = writer.get_extra_info('peername')
        print(f"request client connected: {addr}")
        self._size_send_buffer(writer.get_extra_info('socket'))
        self.request_clients.append(writer)

        try:
            while True:
                raw_msglen = await reader.read(4)
                # raw_msglen = await reader.readexactly(4)
                if not raw_msglen:
                    break
                self.stream_flags[FLAG_SERVER_REQUEST].set()
                await asyncio.sleep(0)
                
                msglen = struct.unpack('>I', raw_msglen)[0]

                data = await reader.readexactly(msglen)
                message = json.loads(data.decode())
                request = message.get('request')
                print(f"request: {_format_request_log(message)}")

                if request == 'ensure_ready':
                    level = message.get('level', 'pipeline')
                    config_file = self._resolve_request_config_file(message.get('config_filename', None))
                    if not config_file or not os.path.exists(config_file):
                        await self.send_response(writer, {'status': 'error', 'message': f'Config file {config_file} does not exist on RFSoC'})
                    else:
                        try:
                            self.ensure_ready(config_file=config_file, level=level)
                        except Exception as e:
                            await self.send_response(writer, {'status': 'error', 'message': str(e)})
                        else:
                            await self.send_response(writer, {'status': 'success'})

                elif request == 'hard_reset':
                    config_file = self._resolve_request_config_file(message.get('config_filename', None))
                    if not config_file or not os.path.exists(config_file):
                        await self.send_response(writer, {'status': 'error', 'message': f'Config file {config_file} does not exist on RFSoC'})
                    else:
                        try:
                            self.init_server(config_file,ensure_ready=False, force_ready=True)
                        except Exception as e:
                            await self.send_response(writer, {'status': 'error', 'message': str(e)})
                        else:
                            await self.send_response(writer, {'status': 'success'})

                elif request == 'initialise_server':
                    config_file = self._resolve_request_config_file(message.get('config_filename'))
                    if not config_file or not os.path.exists(config_file):
                        await self.send_response(writer, {'status': 'error', 'message': f'Config file {config_file} does not exist on RFSoC'})
                    else:
                        try:
                            self.init_server(config_file,ensure_ready=False, force_ready=False)
                        except Exception as e:
                            await self.send_response(writer, {'status': 'error', 'message': str(e)})
                        else:
                            await self.send_response(writer, {'status': 'success'})

                elif request == 'initialise_firmware':
                    config_file = self._resolve_request_config_file(message.get('config_filename'))
                    if not config_file or not os.path.exists(config_file):
                        await self.send_response(writer, {'status': 'error', 'message': f'Config file {config_file} does not exist on RFSoC'})
                    else:
                        try:
                            self.init_firmware(config_file)
                        except Exception as e:
                            await self.send_response(writer, {'status': 'error', 'message': str(e)})
                        else:
                            await self.send_response(writer, {'status': 'success'})

                elif request == 'initialise_pipeline':
                    config_file = self._resolve_request_config_file(message.get('config_filename'))
                    if not config_file or not os.path.exists(config_file):
                        await self.send_response(writer, {'status': 'error', 'message': f'Config file {config_file} does not exist on RFSoC'})
                    else:
                        try:
                            self.init_pipeline(config_file)
                        except Exception as e:
                            await self.send_response(writer, {'status': 'error', 'message': str(e)})
                        else:
                            await self.send_response(writer, {'status': 'success'})

                elif request == 'push_config':
                    config_filename = message.get('config_filename')
                    config_contents = message.get('config_contents')
                    make_default = _request_bool(message.get('default'), default=True)
                    try:
                        cfg_warnings = self.set_config(
                            config_filename, yaml.safe_load(config_contents),
                            default=make_default)
                    except (ValueError, RuntimeError) as e:
                        # Reject bad pushes (e.g. wrong pipeline or failed
                        # clock gate) but keep the connection alive so the
                        # client gets a clean error.
                        await self.send_response(writer, {'status': 'error', 'message': str(e)})
                    else:
                        response = {'status': 'success'}
                        if cfg_warnings:
                            response['warnings'] = cfg_warnings
                        await self.send_response(writer, response)

                elif request == 'pull_config':
                    config_text = self._render_config_text()
                    await self.send_response(writer, {'status': 'success', 'config_filename': self.config_file, 'config_contents': config_text})

                elif request == 'set_default_config':
                    config_filename = message.get('config_filename')
                    #self.set_default_config(config_filename)
                    await self.send_response(writer, {'status': 'deprecated',
                        'message':'use "set_config" to push the current config and make it persistent'})

                elif request == 'push_calibration':
                    cal_filename = message.get('cal_filename')
                    cal_contents = message.get('cal_contents')
                    destination_filename = os.path.join(self.user_calibrations_dir, os.path.basename(cal_filename))
                    with open(destination_filename,'w') as file:
                        file.write(cal_contents)
                    if SUDO:
                        os.chown(destination_filename,int(TARGET_UID),int(TARGET_GID))
                    await self.send_response(writer, {'status': 'success'})

                elif request == 'pull_calibration':
                    cal_filename = message.get('cal_filename')
                    with open(os.path.join(self.user_calibrations_dir,os.path.basename(cal_filename))) as file:
                        cal_contents = file.read()
                    await self.send_response(writer, {'status': 'success', 'cal_contents': cal_contents})

                elif request == 'get_info':
                    sections = message.get('sections', None)
                    info = self.get_info(sections)
                    await self.send_response(writer, {'status': 'success', 'data': info})

                elif request == 'health_check':
                    result = self.health_check()
                    await self.send_response(writer, {'status': 'success', 'data': result})

                elif request == 'get_time_anchor':
                    # Server clock + accumulation count + accumulator TT, read
                    # together (firmware_lib.read_time_anchor): a few register
                    # reads, cheap enough to bracket every capture.
                    await self.send_response(writer, {'status': 'success',
                                                      'result': self._time_anchor()})

                elif request == 'get_timing_status':
                    result = get_timing_status()
                    await self.send_response(writer, {'status': 'success', 'data': result})

                # ---- v7.10 firmware timed sync (telescope-time-aligned) ----
                # Four building blocks for one-board and (future) multi-board sync. The
                # firmware work lives in firmware_lib.timed_sync_* (ports of
                # scripts/timed_sync/03,04,07); the readiness gate is
                # timing.report_sync_readiness (port of script 05). All touch the fabric,
                # so each guards r_fast and the latched clock fault (issue #14).
                elif request == 'timed_sync_needed':
                    # "Should I sync, and can I?" -- TT alignment + PTP/strobe readiness.
                    try:
                        if self.r_fast is None:
                            raise RuntimeError('firmware interface not ready (pipeline not initialised)')
                        if self._clock_fault:
                            raise RuntimeError(self._clock_fault['message'])
                        align_tol_s = float(message.get('align_tol_s', DEFAULT_ALIGN_TOL_S))
                        align = firmware_lib.timed_sync_alignment(self.r_fast)
                        ready = report_sync_readiness(get_timing_summary(timeout_s=0.2)['summary'])
                        # Need a sync if none has been armed this session, or the TT has
                        # drifted off the second boundary beyond align_tol_s (default 0.1 ms;
                        # a fresh load is ~1 us).
                        ever_synced = self._last_timed_sync is not None
                        off_boundary = abs(align['pps_boundary_offset_s']) > align_tol_s
                        if not ever_synced:
                            reason = 'no timed sync has been armed since the server started'
                        elif off_boundary:
                            reason = (f"telescope time is {align['pps_boundary_offset_s']*1e6:+.1f} us "
                                      "off the second boundary")
                        else:
                            reason = 'telescope time is aligned on the second boundary'
                        await self.send_response(writer, {'status': 'success', 'result': {
                            'needs_sync': bool((not ever_synced) or off_boundary),
                            'reason': reason,
                            'ever_synced': ever_synced,
                            'can_sync': ready['can_sync'],
                            'ptp_ready': ready['ptp_ready'],
                            'pps_active': ready['pps_active'],
                            'readiness_reasons': ready['reasons'],
                            'align_tol_s': align_tol_s,
                            'pps_boundary_offset_s': align['pps_boundary_offset_s'],
                            'system_offset_s': align['system_offset_s'],
                            'last_pps_tt': align['last_pps_tt'],
                            'last_pps_unix_s': align['last_pps_unix_s'],
                            'last_pps_utc': align['last_pps_utc'],
                        }})
                    except Exception as e:
                        await self.send_response(writer, {'status': 'error', 'message': str(e)})

                elif request == 'timed_sync_ready':
                    # "Are we ready to fire at the target?" -- readiness + target is future
                    # vs server and firmware clocks. Returns server_now_unix_s so the client
                    # can also check the target against ITS OWN clock. No firmware change.
                    try:
                        if self.r_fast is None:
                            raise RuntimeError('firmware interface not ready (pipeline not initialised)')
                        if self._clock_fault:
                            raise RuntimeError(self._clock_fault['message'])
                        target_unix_s = message.get('target_unix_s')
                        seconds_from_now = message.get('seconds_from_now')
                        if target_unix_s is not None and seconds_from_now is not None:
                            raise ValueError('give target_unix_s OR seconds_from_now, not both')
                        ready = report_sync_readiness(get_timing_summary(timeout_s=0.2)['summary'])
                        align = firmware_lib.timed_sync_alignment(self.r_fast)
                        server_now_unix_s = time.time()
                        # Resolve the same target second timed_sync_arm would (preview only).
                        if target_unix_s is not None:
                            target_sec = float(int(round(target_unix_s)))
                        else:
                            lead = 5 if seconds_from_now is None else int(seconds_from_now)
                            target_sec = float(int(align['last_pps_unix_s']) + lead)
                        target_future_server = target_sec > server_now_unix_s + 1
                        target_future_firmware = target_sec > align['last_pps_unix_s'] + 1
                        reasons = list(ready['reasons'])
                        if not target_future_server:
                            reasons.append(f"target {time.ctime(target_sec)} is not >1 s ahead of "
                                           f"server time {time.ctime(server_now_unix_s)}")
                        if not target_future_firmware:
                            reasons.append(f"target {time.ctime(target_sec)} is not >1 s ahead of "
                                           f"firmware telescope time (last PPS) "
                                           f"{time.ctime(align['last_pps_unix_s'])}")
                        await self.send_response(writer, {'status': 'success', 'result': {
                            'ready': bool(ready['can_sync'] and target_future_server
                                          and target_future_firmware),
                            'checks': {
                                'ptp_ready': ready['ptp_ready'],
                                'pps_active': ready['pps_active'],
                                'target_future_server': target_future_server,
                                'target_future_firmware': target_future_firmware,
                            },
                            'reasons': reasons,
                            'target_tt_unix_s': target_sec,
                            'target_tt_utc': unix_to_iso(target_sec),
                            'server_now_unix_s': server_now_unix_s,
                            'server_now_utc': unix_to_iso(server_now_unix_s),
                            'firmware_last_pps_unix_s': align['last_pps_unix_s'],
                            'firmware_last_pps_utc': align['last_pps_utc'],
                            'pps_boundary_offset_s': align['pps_boundary_offset_s'],
                        }})
                    except Exception as e:
                        await self.send_response(writer, {'status': 'error', 'message': str(e)})

                elif request == 'timed_sync_arm':
                    # Perform it: arm set_timed_sync at the target (the firmware re-aligns to
                    # the PPS at fire), reloading the TT value only when needed, then return
                    # (fires autonomously) unless wait=True. Gated on readiness unless
                    # force=True -- without PTP/strobe the sync cannot align cleanly.
                    try:
                        if self.r_fast is None:
                            raise RuntimeError('firmware interface not ready (pipeline not initialised)')
                        if self._clock_fault:
                            raise RuntimeError(self._clock_fault['message'])
                        target_unix_s = message.get('target_unix_s')
                        seconds_from_now = message.get('seconds_from_now')
                        mrst = _request_bool(message.get('mrst'), default=False)
                        wait = _request_bool(message.get('wait'), default=False)
                        force = _request_bool(message.get('force'), default=False)
                        # reload_tt is tri-state: 'auto' (default) or a bool.
                        reload_tt = message.get('reload_tt', 'auto')
                        if reload_tt != 'auto':
                            reload_tt = _request_bool(reload_tt, default=False)
                        proceed = True
                        if not force:
                            ready = report_sync_readiness(get_timing_summary(timeout_s=0.2)['summary'])
                            if not ready['can_sync']:
                                proceed = False
                                await self.send_response(writer, {
                                    'status': 'error',
                                    'message': ('not ready for a timed sync: '
                                                + '; '.join(ready['reasons'])
                                                + ' -- pass force=True to try anyway'),
                                    'readiness': ready})
                        if proceed:
                            # May block (~3-4 s of PPS waits if it reloads the TT, more with
                            # wait=True): run off the event loop.
                            result = await self.to_thread(
                                firmware_lib.timed_sync_arm, self.r_fast,
                                target_unix_s=target_unix_s, seconds_from_now=seconds_from_now,
                                mrst=mrst, reload_tt=reload_tt, wait=wait)
                            self._last_timed_sync = result
                            # A reload re-zeroed the boundary offset -> new drift reference
                            # (the PPS-aligned load second the firmware reports).
                            if result.get('reloaded_tt'):
                                self._last_tt_load_unix_s = result.get('tt_loaded_unix_s') or time.time()
                            await self.send_response(writer, {'status': 'success', 'result': result})
                    except Exception as e:
                        await self.send_response(writer, {'status': 'error', 'message': str(e)})

                elif request == 'timed_sync_check':
                    # "Did it land / how is it holding up?" -- TT alignment + drift now, FAST.
                    # Drift is the instant estimate (boundary offset / time since last sync),
                    # so this does not block. resample_drift=True additionally runs the slow
                    # multi-second sampler (only useful right after a TT set, when the instant
                    # estimate is ill-conditioned -- see firmware_lib.timed_sync_drift).
                    try:
                        if self.r_fast is None:
                            raise RuntimeError('firmware interface not ready (pipeline not initialised)')
                        if self._clock_fault:
                            raise RuntimeError(self._clock_fault['message'])
                        resample_drift = _request_bool(message.get('resample_drift'), default=False)
                        # Alignment tolerance: |pps_boundary_offset_s| under this counts as
                        # aligned. Defaults to 0.1 ms; caller-controllable (a fresh load is ~1 us).
                        align_tol_s = float(message.get('align_tol_s', DEFAULT_ALIGN_TOL_S))
                        align = firmware_lib.timed_sync_alignment(self.r_fast)
                        # Instant drift = boundary offset / time since the last TT load.
                        drift_ppm, tt_loaded_unix_s, tt_loaded_utc, time_since_tt_load_s = \
                            self._instant_drift(align['pps_boundary_offset_s'], align['last_pps_unix_s'])
                        # Fall back to the slow sampler when the instant drift is unavailable
                        # (no TT load cached this session) -- or when the caller forces it.
                        drift_resampled_ppm = None
                        if resample_drift or drift_ppm is None:
                            # Samples over a few seconds -> run off-loop.
                            drift = await self.to_thread(firmware_lib.timed_sync_drift, self.r_fast)
                            drift_resampled_ppm = drift['drift_ppm']
                        summary = get_timing_summary(timeout_s=0.2)['summary']
                        await self.send_response(writer, {'status': 'success', 'result': {
                            'aligned': bool(abs(align['pps_boundary_offset_s']) < align_tol_s),
                            'align_tol_s': align_tol_s,
                            'pps_boundary_offset_s': align['pps_boundary_offset_s'],
                            'system_offset_s': align['system_offset_s'],
                            'last_pps_tt': align['last_pps_tt'],
                            'last_pps_unix_s': align['last_pps_unix_s'],
                            'last_pps_utc': align['last_pps_utc'],
                            'last_sync_tt': align['last_sync_tt'],
                            'last_sync_unix_s': align['last_sync_unix_s'],
                            'last_sync_utc': align['last_sync_utc'],
                            'time_since_last_sync_s': align['time_since_last_sync_s'],
                            'tt_loaded_unix_s': tt_loaded_unix_s,
                            'tt_loaded_utc': tt_loaded_utc,
                            'time_since_tt_load_s': time_since_tt_load_s,
                            'drift_offset_s': align['pps_boundary_offset_s'],
                            'drift_ppm': drift_ppm,
                            'drift_resampled_ppm': drift_resampled_ppm,
                            'strobe_healthy': summary.get('strobe_healthy', False),
                            'last_armed': self._last_timed_sync,
                        }})
                    except Exception as e:
                        await self.send_response(writer, {'status': 'error', 'message': str(e)})

                elif request == 'set_telescope_time':
                    # Load the firmware TT on this pipeline (Sync.update_internal_time):
                    # stage the next integer second, latch it on the next PPS. BLOCKS
                    # ~3-4 s on PPS waits -> run off the event loop. Gated on readiness
                    # unless force=True (no PPS strobe -> the load cannot latch).
                    try:
                        if self.r_fast is None:
                            raise RuntimeError('firmware interface not ready (pipeline not initialised)')
                        if self._clock_fault:
                            raise RuntimeError(self._clock_fault['message'])
                        force = _request_bool(message.get('force'), default=False)
                        proceed = True
                        if not force:
                            ready = report_sync_readiness(get_timing_summary(timeout_s=0.2)['summary'])
                            if not ready['can_sync']:
                                proceed = False
                                await self.send_response(writer, {
                                    'status': 'error',
                                    'message': ('not ready to set the telescope time: '
                                                + '; '.join(ready['reasons'])
                                                + ' -- pass force=True to try anyway'),
                                    'readiness': ready})
                        if proceed:
                            result = await self.to_thread(
                                firmware_lib.set_telescope_time, self.r_fast)
                            # The TT was just (re)loaded -> reset the drift reference to the
                            # PPS-aligned load second (where the boundary offset is ~0).
                            self._last_tt_load_unix_s = result['last_pps_unix_s']
                            await self.send_response(writer, {'status': 'success', 'result': result})
                    except Exception as e:
                        await self.send_response(writer, {'status': 'error', 'message': str(e)})

                elif request == 'get_blind_tones':
                    ref_plane = message.get('reference_plane', 'detector')
                    result = self.get_blind_tones(reference_plane=ref_plane)
                    await self.send_response(writer, {'status': 'success', 'result': result})

                elif request == 'set_blind_tones':
                    self._begin_exclusive_frequency_operation('set_blind_tones')
                    self.stream_flags[FLAG_SET_FREQS].set()
                    self.stream_flags[FLAG_SET_AMPS].set()
                    self.stream_flags[FLAG_SET_PHASES].set()
                    await asyncio.sleep(0)
                    try:
                        result = self.set_blind_tones(
                            message.get('frequencies', []),
                            amplitudes=message.get('amplitudes', None),
                            phases=message.get('phases', None),
                            spans=message.get('spans', None),
                            powers_dbm=message.get('powers_dbm', None),
                            reference_plane=message.get('reference_plane', 'detector'),
                            optimise_dynamic_range=message.get(
                                'optimise_dynamic_range', False),
                            rx_policy=message.get('rx_policy', 'protect'),
                            autosync=message.get('autosync', False),
                            mrst=message.get('mrst', False))
                    finally:
                        self.stream_flags[FLAG_SET_PHASES].clear()
                        self.stream_flags[FLAG_SET_AMPS].clear()
                        self.stream_flags[FLAG_SET_FREQS].clear()
                    await asyncio.sleep(0)
                    checked = await self._overvoltage_after_change('set_blind_tones')
                    await self.send_response(writer, {'status': 'success', 'result': result, **checked})

                elif request == 'remove_blind_tones':
                    self._begin_exclusive_frequency_operation('remove_blind_tones')
                    self.stream_flags[FLAG_SET_FREQS].set()
                    await asyncio.sleep(0)
                    try:
                        result = self.remove_blind_tones(
                            autosync=message.get('autosync', False),
                            mrst=message.get('mrst', False))
                    finally:
                        self.stream_flags[FLAG_SET_FREQS].clear()
                    await asyncio.sleep(0)
                    await self.send_response(writer, {'status': 'success', 'result': result})

                elif request == 'get':
                    param_name = message.get('param')
                    # Adopt control words written outside the server before reading
                    # (firmware_lib.get_control_shadow); off unless the client asks.
                    if message.get('refresh_shadow_copy') and self.r_fast is not None:
                        firmware_lib.get_control_shadow(self.r_fast, refresh=True)
                    response = {'status': 'error', 'message': f'Invalid parameter name {param_name}'}
                    if param_name == 'sample_rate_hz':
                        value = firmware_lib.get_sample_rate(self.r)
                        response = {'status': 'success', 'value': value}
                    elif param_name == 'tone_frequencies':
                        value = firmware_lib.get_tone_frequencies(self.r, self.r_fast, self.config)
                        response = {'status': 'success', 'value': value.tolist()}
                    elif param_name == 'tone_frequencies_detailed':
                        value = firmware_lib.get_tone_frequencies(self.r, self.r_fast, self.config,detailed_output=True)[1]
                        response = {'status': 'success', 'value': value}
                    elif param_name == 'tone_metadata':
                        active_count = len(firmware_lib.get_tone_frequencies(self.r, self.r_fast, self.config))
                        value = firmware_lib.get_configured_tone_metadata(
                            self.config, active_count=active_count)
                        response = {'status': 'success', 'value': value}
                    elif param_name == 'tone_amplitudes':
                        value = firmware_lib.get_tone_amplitudes(self.r, self.r_fast, self.config)
                        response = {'status': 'success', 'value': value.tolist()}
                    elif param_name == 'tone_phases':
                        value = firmware_lib.get_tone_phases(self.r, self.r_fast, self.config)
                        response = {'status': 'success', 'value': value.tolist()}
                    elif param_name == 'tone_powers':
                        ref_plane = message.get('reference_plane', 'detector')
                        value = firmware_lib.get_tone_powers(self.r, self.r_fast, self.config,reference_plane=ref_plane,rf_peripherals=self.rf_peripherals)
                        response = {'status': 'success', 'value': value.tolist()}
                    elif param_name == 'tone_powers_detailed':
                        ref_plane = message.get('reference_plane', 'detector')
                        value = firmware_lib.get_tone_powers(self.r, self.r_fast, self.config,detailed_output=True,reference_plane=ref_plane,rf_peripherals=self.rf_peripherals)[1]
                        response = {'status': 'success', 'value': value}
                    elif param_name == 'telescope_time':
                        fast_read_params = firmware_lib.get_fast_read_params(self.r_fast)
                        value = firmware_lib.read_tt_fast(fast_read_params)
                        response = {'status': 'success', 'value': value}
                    elif param_name == 'cal_freeze':
                        value = firmware_lib.get_cal_freeze(self.r,self.config)
                        if value:
                            self.stream_flags[FLAG_CAL_FREEZE].set()
                        else:
                            self.stream_flags[FLAG_CAL_FREEZE].clear()
                        response = {'status': 'success', 'value': value}

                    elif param_name == 'clock_source':
                        value = firmware_lib.get_clock_source()
                        response = {'status': 'success', 'value': value}

                    elif param_name == 'clock_status':
                        value = firmware_lib.get_clock_status()
                        response = {'status': 'success', 'value': value}

                    elif param_name == 'sync_delay':
                        # v7.11: RX/TX delay moved to the mixer; report live applied value.
                        value = self.r.mixer.read_uint('sync_delay')
                        response = {'status': 'success', 'value': value}
                    elif param_name == 'acc_len':
                        value = self.r.mixer.get_acc_len()
                        response = {'status': 'success', 'value': value}
                    elif param_name == 'internal_loopback':
                        value = self.r.input.loopback_enabled()
                        response = {'status': 'success', 'value': value}
                    elif param_name == 'psb_scale':
                        value = self.r.psbscale.get_scale()
                        response = {'status': 'success', 'value': value}
                    elif param_name == 'psb_fftshift':
                        value = self.r.psb.get_fftshift()
                        response = {'status': 'success', 'value': value}
                    elif param_name == 'pfb_fftshift':
                        value = self.r.pfb.get_fftshift()
                        response = {'status': 'success', 'value': value}

                    await self.send_response(writer, response)

                elif request == 'set':
                    param_name = message.get('param')
                    param_value = message.get('value')
                    autosync = message.get('autosync', False)
                    mrst = message.get('mrst', False)
                    # Per-tone RX phase compensation for the RX-vs-TX path delay,
                    # relevant when setting tones without a sync (autosync=False).
                    compensate_rx_ticks = int(message.get('compensate_rx_ticks', 0))
                    response = {'status': 'error', 'message': f'Invalid parameter name {param_name}'}
                    if param_name in ('sample_rate_hz', 'acc_len'):
                        requested = float(param_value)
                        if not np.isfinite(requested) or requested <= 0:
                            raise ValueError(f'{param_name} must be finite and positive')
                        if param_name == 'sample_rate_hz':
                            firmware_lib.set_sample_rate(self.r, requested, sync=False)
                        else:
                            if requested != int(requested):
                                raise ValueError('acc_len must be an integer')
                            # The window spans four parallel samples, independently
                            # of mixer channel parallelism. Keep the limits aligned.
                            acc_len = min(max(4 * ((int(param_value) + 3) // 4), 4), 65532)
                            self.r.mixer.set_acc_len(acc_len)
                        # acc_len sets the tone grid: move the comb onto the new
                        # grid before the master-reset sync that references it all.
                        self._resnap_comb_to_acc_grid()
                        self.r.sync.sw_sync(mrst=True)
                        acc_len = self.r.mixer.get_acc_len()
                        sample_rate_hz = firmware_lib.get_sample_rate(self.r)
                        value = sample_rate_hz if param_name == 'sample_rate_hz' else acc_len
                        warnings = []
                        if value != requested:
                            warnings.append(f'Requested {param_name}={param_value}; applied {value}')
                        response = {
                            'status': 'success', 'requested_value': param_value,
                            'value': value, 'acc_len': acc_len,
                            'sample_rate_hz': sample_rate_hz, 'warnings': warnings,
                        }

                    elif param_name == 'tone_frequencies':
                        self._begin_exclusive_frequency_operation('set_tone_frequencies')
                        self.stream_flags[FLAG_SET_FREQS].set()
                        await asyncio.sleep(0)
                        param_value = self._expand_frequencies_for_blind(param_value)
                        param_value = np.asarray(param_value, dtype=float)
                        amps = self._tone_value_fallback(len(param_value), 'amplitudes', 1.0)
                        phases = self._tone_value_fallback(len(param_value), 'phases', 0.0)
                        tone_settings = firmware_lib.set_tone_frequencies_fast(
                            self.r, self.r_fast, self.config, param_value,
                            tone_amplitudes=amps, tone_phases=phases,
                            autosync=autosync, mrst=mrst,
                            compensate_rx_ticks=compensate_rx_ticks,
                            snap=message.get('snap'))
                        self._set_tone_state_cache(tone_settings['tone_frequencies'], amps, phases)
                        self._invalidate_modulation('tone frequencies changed')
                        self._set_active_tone_indices_from_settings(tone_settings)
                        self.stream_flags[FLAG_SET_FREQS].clear()
                        await asyncio.sleep(0)
                        response = {'status': 'success'}
                    
                    elif param_name == 'tone_amplitudes':
                        self._begin_exclusive_frequency_operation('set_tone_amplitudes')
                        self.stream_flags[FLAG_SET_AMPS].set()
                        await asyncio.sleep(0)
                        param_value = self._expand_values_for_blind(
                            param_value, firmware_lib.get_tone_amplitudes,
                            plan_values_key='amplitudes', default_value=1.0)
                        firmware_lib.set_tone_amplitudes(
                            self.r, self.config, param_value, autosync=autosync, mrst=mrst,
                            r_fast=self.r_fast)
                        if self._tone_state_cache is not None:
                            self._set_tone_state_cache(
                                self._tone_state_cache['frequencies'],
                                amplitudes=param_value,
                                phases=self._tone_state_cache['phases'])
                        self._invalidate_modulation('tone amplitudes changed')
                        self.stream_flags[FLAG_SET_AMPS].clear()
                        await asyncio.sleep(0)
                        response = {'status': 'success',
                                    **(await self._overvoltage_after_change('set_tone_amplitudes'))}
                    
                    elif param_name == 'tone_phases':
                        self._begin_exclusive_frequency_operation('set_tone_phases')
                        self.stream_flags[FLAG_SET_PHASES].set()
                        await asyncio.sleep(0)
                        param_value = self._expand_values_for_blind(
                            param_value, firmware_lib.get_tone_phases,
                            plan_values_key='phases', default_value=0.0)
                        firmware_lib.set_tone_phases(
                            self.r, self.config, param_value, autosync=autosync, mrst=mrst,
                            r_fast=self.r_fast)
                        if self._tone_state_cache is not None:
                            self._set_tone_state_cache(
                                self._tone_state_cache['frequencies'],
                                amplitudes=self._tone_state_cache['amplitudes'],
                                phases=param_value)
                        self._invalidate_modulation('tone phases changed')
                        self.stream_flags[FLAG_SET_PHASES].clear()
                        await asyncio.sleep(0)
                        response = {'status': 'success'}

                    elif param_name == 'tone_powers':
                        self._begin_exclusive_frequency_operation('set_tone_powers')
                        self.stream_flags[FLAG_SET_AMPS].set()
                        await asyncio.sleep(0)
                        ref_plane = message.get('reference_plane', 'detector')
                        opt_dr = message.get('optimise_dynamic_range', False)
                        rx_pol = message.get('rx_policy', 'protect')
                        param_value = self._expand_values_for_blind(
                            param_value, firmware_lib.get_tone_powers,
                            getter_kwargs={'reference_plane': ref_plane,
                                           'rf_peripherals': self.rf_peripherals},
                            plan_values_key=None, default_value=None)
                        result = firmware_lib.set_tone_powers(
                            self.r, self.r_fast, self.config, param_value,
                            reference_plane=ref_plane,
                            optimise_dynamic_range=opt_dr,
                            rf_peripherals=self.rf_peripherals,
                            rx_policy=rx_pol,
                            autosync=autosync,
                            mrst=mrst,
                            **firmware_lib.select_headroom_kwargs(
                                message, firmware_lib.set_tone_powers),
                            **{k: message[k] for k in firmware_lib.POWER_FORCE_CONTROL_KEYS
                               if k in message})
                        if self._tone_state_cache is not None and result is not None:
                            amps = result.get('amplitudes')
                            if amps is not None and len(amps) == len(self._tone_state_cache['frequencies']):
                                self._set_tone_state_cache(
                                    self._tone_state_cache['frequencies'],
                                    amplitudes=amps,
                                    phases=self._tone_state_cache['phases'])
                        self._invalidate_modulation('tone powers changed')
                        self.stream_flags[FLAG_SET_AMPS].clear()
                        await asyncio.sleep(0)
                        response = {'status': 'success', 'result': result,
                                    **(await self._overvoltage_after_change('set_tone_powers'))}


                    elif param_name == 'cal_freeze':
                        if param_value:
                            self.stream_flags[FLAG_CAL_FREEZE].set()
                        else:
                            self.stream_flags[FLAG_CAL_FREEZE].clear()
                        await asyncio.sleep(0)
                        firmware_lib.set_cal_freeze(self.r, self.config, param_value)
                        response = {'status': 'success'}
                    
                    elif param_name == 'burst_mode':
                        firmware_lib.set_burst_mode(self.r, param_value)
                        response = {'status': 'success'}

                    elif param_name == 'clock_source':
                        # Changing the reference clock runs krc-utils init, which
                        # is only safe on a blank PL (issue #14). Record the new
                        # source in the live config and run the explicit
                        # deprogram-first recovery (force_ready): it deprograms,
                        # re-inits the clocks on a blank PL (apply_clock_config
                        # sees the config/symlink mismatch and re-applies), then
                        # reprograms. This resets BOTH pipelines.
                        normalised = str(param_value).strip().lower()
                        if normalised not in firmware_lib._CLOCK_SOURCE_FILES:
                            response = {'status': 'error',
                                        'message': f"clock_source must be 'internal' or "
                                                   f"'external', got '{param_value}'"}
                        else:
                            try:
                                self.config.setdefault('firmware', {})['clock_source'] = normalised
                                self.force_ready(level='pipeline')
                                response = {'status': 'success',
                                            'clock_status': firmware_lib.get_clock_status()}
                            except (ValueError, FileNotFoundError, firmware_lib.ClockFault) as exc:
                                response = {'status': 'error', 'message': str(exc)}

                    elif param_name == 'sync_delay':
                        # v7.11: sync_delay is deprecated; the mixer owns RX/TX delay and
                        # sets it during init. See firmware_lib._warn_sync_delay_deprecated.
                        firmware_lib._warn_sync_delay_deprecated(param_value)
                        response = {'status': 'success'}
                    elif param_name == 'internal_loopback':
                        if param_value:
                            self.r.input.enable_loopback()
                        else:
                            self.r.input.disable_loopback()
                        response = {'status': 'success'}
                    elif param_name == 'psb_scale':
                        # float: the scale is a UFix16.8 hardware value (an
                        # int() here silently truncated e.g. 2.77 -> 2).
                        self.r.psbscale.set_scale(float(param_value))
                        response = {'status': 'success'}
                    elif param_name == 'psb_fftshift':
                        self.r.psb.set_fftshift(int(param_value))
                        response = {'status': 'success'}
                    elif param_name == 'pfb_fftshift':
                        self.r.pfb.set_fftshift(int(param_value))
                        response = {'status': 'success'}

                    await self.send_response(writer, response)


                elif request == 'enable_stream':
                    if self.sweep_task is not None and not self.sweep_task.done():
                        await self.send_response(writer, {
                            'status': 'error',
                            'message': 'a sweep is in progress; enable_stream after it finishes'})
                    else:
                        self._isolate_frame_thread()       # catch threads started since
                        self._reset_loop_timing()
                        self.stream_sparse_read = message.get('sparse_read')
                        if self.stream_process is not None:
                            self.stream_process.send('sparse_read', self.stream_sparse_read)
                        self.e_triggered_stream_enabled.clear()
                        self._set_streaming(True)
                        print('Stream enabled, clients:', self.stream_clients)
                        await self.send_response(writer, {'status': 'success'})

                elif request == 'disable_stream':
                    if self.e_modulation_enabled.is_set():
                        self._pending_modulation = {'op': 'rest'}
                    self._set_streaming(False)
                    await self.send_response(writer, {'status': 'success'})

                elif request == 'enable_modulation':
                    # Arm fast frequency modulation. Arms only — does NOT start
                    # continuous output (call enable_stream) and does NOT itself
                    # capture (call get_samples). Heavy prep runs off the hot path.
                    try:
                        if self.stream_process is not None:
                            raise ValueError(
                                'the sw modulation engine steps hardware from the frame '
                                'loop, which runs in the stream process here; use the fw '
                                "engine (enable_modulation(engine='fw')), or turn "
                                'firmware.stream_process off')
                        if self.e_stream_enabled.is_set():
                            raise ValueError(
                                'disable_stream before enable_modulation; initial modulation '
                                'arming reloads channel maps/control buffers and cannot be done '
                                'on top of a running continuous stream')
                        if self.e_fw_modulation_enabled.is_set():
                            raise ValueError(
                                'firmware-slot modulation is active; call disable_fw_modulation '
                                'before enable_modulation (the two share the frame[-5] tag word)')
                        requested_autosync = message.get('autosync', None)
                        requested_setup_sync = message.get('setup_sync', None)
                        requested_mrst = message.get('mrst', None)
                        requested_setup_mrst = message.get('setup_mrst', None)
                        requested_compensate_rx_ticks = message.get('compensate_rx_ticks', None)
                        requested_buffer_reuse_delay_accs = message.get('buffer_reuse_delay_accs', None)
                        requested_compensate_filterbank = message.get('compensate_filterbank', None)
                        force = bool(message.get('force', False))
                        if (message.get('offsets') is None and message.get('center') is None
                                and self.modulation_cfg is not None):
                            c = self.modulation_cfg          # resume a resident config
                            center, offsets = c['center'], c['offsets']
                            mod_indices = c['mod_indices']
                            spp, n_settle = c['samples_per_point'], c['n_settle']
                            autosync = (
                                c.get('autosync', False) if requested_autosync is None
                                else bool(requested_autosync))
                            setup_sync = (
                                c.get('setup_sync', True) if requested_setup_sync is None
                                else bool(requested_setup_sync))
                            mrst = (
                                c.get('mrst', False) if requested_mrst is None
                                else bool(requested_mrst))
                            setup_mrst = (
                                c.get('setup_mrst', False) if requested_setup_mrst is None
                                else bool(requested_setup_mrst))
                            compensate_rx_ticks = (
                                c.get('compensate_rx_ticks', 0) if requested_compensate_rx_ticks is None
                                else int(requested_compensate_rx_ticks))
                            buffer_reuse_delay_accs = (
                                c.get('buffer_reuse_delay_accs', 3)
                                if requested_buffer_reuse_delay_accs is None
                                else int(requested_buffer_reuse_delay_accs))
                            compensate_filterbank = (
                                c.get('compensate_filterbank')
                                if requested_compensate_filterbank is None
                                else bool(requested_compensate_filterbank))
                        else:
                            center = message.get('center')
                            offsets = message.get('offsets')
                            mod_indices = message.get('mod_indices')
                            spp = int(message.get('samples_per_point', 4))
                            n_settle = int(message.get('n_settle', 1))
                            autosync = False if requested_autosync is None else bool(requested_autosync)
                            setup_sync = True if requested_setup_sync is None else bool(requested_setup_sync)
                            mrst = False if requested_mrst is None else bool(requested_mrst)
                            setup_mrst = False if requested_setup_mrst is None else bool(requested_setup_mrst)
                            compensate_rx_ticks = (
                                0 if requested_compensate_rx_ticks is None
                                else int(requested_compensate_rx_ticks))
                            buffer_reuse_delay_accs = (
                                3 if requested_buffer_reuse_delay_accs is None
                                else int(requested_buffer_reuse_delay_accs))
                            compensate_filterbank = (
                                None if requested_compensate_filterbank is None
                                else bool(requested_compensate_filterbank))
                            if offsets is None:
                                raise ValueError('offsets required to arm modulation')
                        epoch = self._next_modulation_command_epoch()
                        bundle, state, cfg = await self.to_thread(
                            self._prepare_modulation, center, offsets, mod_indices, spp, n_settle,
                            autosync=autosync, setup_sync=setup_sync, mrst=mrst, setup_mrst=setup_mrst,
                            compensate_rx_ticks=compensate_rx_ticks,
                            buffer_reuse_delay_accs=buffer_reuse_delay_accs,
                            compensate_filterbank=compensate_filterbank)
                        self._check_modulation_command_epoch(epoch)
                        # Optional per-tone linewidths (params_from_sweep's
                        # linewidth_hz): pure metadata carried in the cfg for
                        # the tracking loop; no hardware effect.
                        requested_linewidth = message.get('linewidth_hz')
                        if requested_linewidth is None and self.modulation_cfg is not None:
                            requested_linewidth = self.modulation_cfg.get('linewidth_hz')
                        cfg['linewidth_hz'] = requested_linewidth
                        if bundle['needs_recenter'] and not force:
                            raise ValueError(
                                'modulation offsets push at least one tone beyond fixed-bin coverage; '
                                'reduce offsets, use a sweep/cross-bin method, or pass force=True to '
                                'arm anyway (those tones will wrap to the other end of the bin)')
                        if bundle['needs_recenter']:
                            state.setdefault('warnings', []).append(
                                'forced: %d tone(s) beyond fixed-bin coverage will read back '
                                'wrapped to the other end of the bin' % len(state['tones_beyond_coverage']))
                        rev = self._next_modulation_revision(cfg)
                        state['enabled'] = True
                        state['desired_revision'] = rev
                        state['revision_history'] = dict(self._modulation_revision_history)
                        self._pending_modulation = {
                            'op': 'enable', 'bundle': bundle, 'state': state, 'cfg': cfg, 'revision': rev}
                        self.e_triggered_stream_enabled.clear()
                        self.e_modulation_enabled.set()
                        warnings_list = list(state.get('warnings', []))
                        await self.send_response(writer, {'status': 'success',
                            'warnings': warnings_list,
                            'result': {
                                'revision': rev,
                                'needs_recenter': bundle['needs_recenter'],
                                'forced': bool(bundle['needs_recenter']),
                                'any_beyond_half_bin': state['any_beyond_half_bin'],
                                'tones_beyond_half_bin': state['tones_beyond_half_bin'],
                                'tones_beyond_coverage': state['tones_beyond_coverage'],
                            }})
                    except Exception as e:
                        print(traceback.format_exc())
                        await self.send_response(writer, {'status': 'error', 'message': str(e)})

                elif request == 'update_modulation_to_inflection':
                    try:
                        if getattr(self, '_auto_inflection_busy', False):
                            raise RuntimeError('automatic modulation update is already running')
                        self._auto_inflection_busy = True
                        try:
                            result = await self._update_modulation_to_inflection(
                                engine=message.get('engine'))
                        finally:
                            self._auto_inflection_busy = False
                        await self.send_response(writer, {
                            'status': 'success', 'result': result})
                    except Exception as e:
                        print(traceback.format_exc())
                        await self.send_response(writer, {
                            'status': 'error', 'message': str(e)})

                elif request == 'update_modulation':
                    # Seamless live update of centre and/or offsets. Rides the
                    # existing armed maps; if any (tone,point) would drift beyond
                    # bin coverage it is rejected unless on_map_change='recenter'.
                    try:
                        if self.modulation_cfg is None or self.modulation_params is None:
                            raise ValueError('modulation not armed; call enable_modulation first')
                        c = self.modulation_cfg
                        center = message.get('center', c['center'])
                        offsets = message.get('offsets', c['offsets'])
                        on_map_change = message.get('on_map_change', 'continue')
                        requested_autosync = message.get('autosync', None)
                        autosync = (
                            c.get('autosync', False) if requested_autosync is None
                            else bool(requested_autosync))
                        setup_sync = c.get('setup_sync', True)
                        requested_mrst = message.get('mrst', None)
                        mrst = (
                            c.get('mrst', False) if requested_mrst is None
                            else bool(requested_mrst))
                        setup_mrst = c.get('setup_mrst', False)
                        requested_compensate_rx_ticks = message.get('compensate_rx_ticks', None)
                        compensate_rx_ticks = (
                            c.get('compensate_rx_ticks', 0) if requested_compensate_rx_ticks is None
                            else int(requested_compensate_rx_ticks))
                        requested_buffer_reuse_delay_accs = message.get('buffer_reuse_delay_accs', None)
                        buffer_reuse_delay_accs = (
                            c.get('buffer_reuse_delay_accs', 3)
                            if requested_buffer_reuse_delay_accs is None
                            else int(requested_buffer_reuse_delay_accs))
                        armed = self.modulation_params['armed']
                        epoch = self._next_modulation_command_epoch()
                        bundle, state, cfg = await self.to_thread(
                            self._prepare_modulation, center, offsets, c['mod_indices'],
                            c['samples_per_point'], c['n_settle'],
                            armed=armed, autosync=autosync, setup_sync=setup_sync, mrst=mrst, setup_mrst=setup_mrst,
                            compensate_rx_ticks=compensate_rx_ticks,
                            buffer_reuse_delay_accs=buffer_reuse_delay_accs,
                            compensate_filterbank=c.get('compensate_filterbank'))
                        self._check_modulation_command_epoch(epoch)
                        if bundle['needs_recenter'] and on_map_change != 'recenter':
                            await self.send_response(writer, {'status': 'error',
                                'message': 'update would push tones beyond bin coverage; '
                                           'call recenter_modulation() or pass on_map_change="recenter"',
                                'warnings': list(state.get('warnings', [])),
                                'result': {
                                    'tones_beyond_half_bin': state['tones_beyond_half_bin'],
                                    'tones_beyond_coverage': state['tones_beyond_coverage'],
                                }})
                        else:
                            if bundle['needs_recenter']:
                                # recenter: re-arm with fresh bins/maps for the new centre
                                bundle, state, cfg = await self.to_thread(
                                    self._prepare_modulation, center, offsets, c['mod_indices'],
                                    c['samples_per_point'], c['n_settle'],
                                    autosync=autosync, setup_sync=setup_sync, mrst=mrst, setup_mrst=setup_mrst,
                                    compensate_rx_ticks=compensate_rx_ticks,
                                    buffer_reuse_delay_accs=buffer_reuse_delay_accs,
                                    compensate_filterbank=c.get('compensate_filterbank'))
                                self._check_modulation_command_epoch(epoch)
                                op = 'recenter'
                            else:
                                op = 'update'
                            cfg['linewidth_hz'] = c.get('linewidth_hz')
                            rev = self._next_modulation_revision(cfg)
                            state['enabled'] = True
                            state['desired_revision'] = rev
                            state['revision_history'] = dict(self._modulation_revision_history)
                            self._pending_modulation = {
                                'op': op, 'bundle': bundle, 'state': state, 'cfg': cfg, 'revision': rev}
                            await self.send_response(writer, {'status': 'success',
                                'warnings': list(state.get('warnings', [])),
                                'result': {
                                    'revision': rev,
                                    'op': op,
                                    'any_beyond_half_bin': state['any_beyond_half_bin'],
                                    'tones_beyond_half_bin': state['tones_beyond_half_bin'],
                                }})
                    except Exception as e:
                        print(traceback.format_exc())
                        await self.send_response(writer, {'status': 'error', 'message': str(e)})

                elif request == 'recenter_modulation':
                    # Deliberate brief break: reload chanmaps/mixer for the current
                    # centre and recompute VACC bin-sharing, then re-arm.
                    try:
                        if self.modulation_cfg is None:
                            raise ValueError('modulation not armed; call enable_modulation first')
                        c = self.modulation_cfg
                        requested_autosync = message.get('autosync', None)
                        autosync = (
                            c.get('autosync', False) if requested_autosync is None
                            else bool(requested_autosync))
                        setup_sync = c.get('setup_sync', True)
                        requested_mrst = message.get('mrst', None)
                        mrst = (
                            c.get('mrst', False) if requested_mrst is None
                            else bool(requested_mrst))
                        setup_mrst = c.get('setup_mrst', False)
                        requested_compensate_rx_ticks = message.get('compensate_rx_ticks', None)
                        compensate_rx_ticks = (
                            c.get('compensate_rx_ticks', 0) if requested_compensate_rx_ticks is None
                            else int(requested_compensate_rx_ticks))
                        requested_buffer_reuse_delay_accs = message.get('buffer_reuse_delay_accs', None)
                        buffer_reuse_delay_accs = (
                            c.get('buffer_reuse_delay_accs', 3)
                            if requested_buffer_reuse_delay_accs is None
                            else int(requested_buffer_reuse_delay_accs))
                        epoch = self._next_modulation_command_epoch()
                        bundle, state, cfg = await self.to_thread(
                            self._prepare_modulation, c['center'], c['offsets'],
                            c['mod_indices'], c['samples_per_point'], c['n_settle'],
                            autosync=autosync, setup_sync=setup_sync, mrst=mrst, setup_mrst=setup_mrst,
                            compensate_rx_ticks=compensate_rx_ticks,
                            buffer_reuse_delay_accs=buffer_reuse_delay_accs,
                            compensate_filterbank=c.get('compensate_filterbank'))
                        self._check_modulation_command_epoch(epoch)
                        cfg['linewidth_hz'] = c.get('linewidth_hz')
                        rev = self._next_modulation_revision(cfg)
                        state['enabled'] = True
                        state['desired_revision'] = rev
                        state['revision_history'] = dict(self._modulation_revision_history)
                        self._pending_modulation = {
                            'op': 'recenter', 'bundle': bundle, 'state': state, 'cfg': cfg, 'revision': rev}
                        await self.send_response(writer, {'status': 'success',
                            'warnings': list(state.get('warnings', [])),
                            'result': {
                                'revision': rev,
                                'any_beyond_half_bin': state['any_beyond_half_bin'],
                                'tones_beyond_half_bin': state['tones_beyond_half_bin'],
                            }})
                    except Exception as e:
                        print(traceback.format_exc())
                        await self.send_response(writer, {'status': 'error', 'message': str(e)})

                elif request == 'disable_modulation':
                    # Pause modulation; tones rest at their centres. Bundle stays
                    # resident so enable_modulation() with no args re-arms quickly.
                    self._next_modulation_command_epoch()
                    self.e_modulation_enabled.clear()
                    self._pending_modulation = {'op': 'disable'}
                    if not self.e_stream_enabled.is_set():
                        # No frame producer running: apply the rest-at-centre now.
                        self._apply_pending_modulation_command()
                    await self.send_response(writer, {'status': 'success'})

                elif request == 'enable_fw_modulation':
                    # Arm firmware-slot frequency modulation: load up to n_slots
                    # combs (centre + per-slot offset) into the mixer LO slots and
                    # start switching -- 'auto' (firmware round-robin every n_dwell
                    # accumulations) or 'manual' (software picks the live slot).
                    # Requires continuous streaming disabled (loading rewrites
                    # channel maps / control buffers) and software modulation
                    # disabled (both ride the frame[-5] tag word).
                    try:
                        if self.e_stream_enabled.is_set():
                            raise ValueError(
                                "disable_stream before enable_modulation(engine='fw'); loading "
                                'the slot combs rewrites channel maps/control buffers and cannot '
                                'be done on top of a running continuous stream')
                        if self.e_modulation_enabled.is_set() or self._pending_modulation is not None:
                            raise ValueError(
                                'software modulation is active; call disable_modulation before '
                                "enable_modulation(engine='fw') (the two share the frame[-5] tag "
                                'word)')
                        if (message.get('offsets') is None and message.get('center') is None
                                and self.fw_modulation_cfg is not None):
                            c = self.fw_modulation_cfg          # resume a resident config
                            center, slot_offsets = c['center'], c['slot_offsets']
                            mod_indices = c['mod_indices']
                            n_dwell = int(message.get('n_dwell', c['n_dwell']))
                            n_settle = int(message.get('n_settle', c.get('n_settle', 0)))
                            mode = message.get('mode', c['mode'])
                            compensate_rx_ticks = int(
                                message.get('compensate_rx_ticks', c.get('compensate_rx_ticks', 0)))
                            compensate_filterbank = message.get(
                                'compensate_filterbank', c.get('compensate_filterbank'))
                        else:
                            center = message.get('center')
                            slot_offsets = message.get('offsets')
                            mod_indices = message.get('mod_indices')
                            n_dwell = int(message.get('n_dwell', 4))
                            n_settle = int(message.get('n_settle', 0))
                            mode = message.get('mode', 'auto')
                            compensate_rx_ticks = int(message.get('compensate_rx_ticks', 0))
                            compensate_filterbank = message.get('compensate_filterbank')
                            if slot_offsets is None:
                                raise ValueError(
                                    'offsets (per-slot, shape (n_slots,) or (n_slots, n_mod_tones)) '
                                    'required to arm firmware-slot modulation')
                        if compensate_filterbank is not None:
                            compensate_filterbank = bool(compensate_filterbank)
                        force = bool(message.get('force', False))
                        bundle, state, cfg = await self.to_thread(
                            self._prepare_fw_modulation, center, slot_offsets, mod_indices,
                            n_dwell, mode=mode, n_settle=n_settle,
                            compensate_rx_ticks=compensate_rx_ticks,
                            compensate_filterbank=compensate_filterbank)
                        if bundle['needs_recenter'] and not force:
                            raise ValueError(
                                'slot offsets push at least one tone beyond fixed-bin coverage; '
                                'reduce the offsets or pass force=True to arm anyway (those tones '
                                'will wrap to the other end of the bin)')
                        # Optional per-tone linewidths (params_from_sweep):
                        # pure metadata for demodulation consumers.
                        requested_linewidth = message.get('linewidth_hz')
                        if requested_linewidth is None and self.fw_modulation_cfg is not None:
                            requested_linewidth = self.fw_modulation_cfg.get('linewidth_hz')
                        cfg['linewidth_hz'] = requested_linewidth
                        rev = self._next_fw_modulation_revision(cfg)
                        previous_center = (
                            None if self.fw_modulation_cfg is None else
                            np.asarray(self.fw_modulation_cfg['center'], dtype=float))
                        # Load + start switching (hardware writes) off the event loop.
                        await self.to_thread(self._apply_fw_modulation, bundle, cfg)
                        self.fw_modulation_params = bundle
                        self.fw_modulation_cfg = cfg
                        state['enabled'] = True
                        state['applied_revision'] = rev
                        state['revision_history'] = dict(self._fw_modulation_revision_history)
                        self.fw_modulation_state = state
                        self.e_fw_modulation_enabled.set()
                        self._announce_tone_update('enable', {
                            'cfg': cfg, 'state': state, 'revision': rev,
                            'engine': 'fw'}, previous_center)
                        await self.send_response(writer, {'status': 'success',
                            'warnings': list(state.get('warnings', [])),
                            'result': {
                                'revision': rev,
                                'mode': cfg['mode'],
                                'n_slots': state['n_slots'],
                                'n_dwell': cfg['n_dwell'],
                                'n_settle': cfg['n_settle'],
                                'needs_recenter': bundle['needs_recenter'],
                                'any_beyond_half_bin': state['any_beyond_half_bin'],
                                'tones_beyond_half_bin': state['tones_beyond_half_bin'],
                                'tones_beyond_coverage': state['tones_beyond_coverage'],
                            }})
                    except Exception as e:
                        print(traceback.format_exc())
                        await self.send_response(writer, {'status': 'error', 'message': str(e)})

                elif request == 'set_fw_modulation_slot':
                    # Manual switching: select the live LO slot. The chosen slot
                    # goes live after the next complete accumulation.
                    try:
                        if not self.e_fw_modulation_enabled.is_set():
                            raise ValueError(
                                'firmware-slot modulation not enabled; call '
                                "enable_modulation(engine='fw', mode='manual') first")
                        if message.get('slot') is None:
                            raise ValueError('slot required')
                        slot = int(message['slot'])
                        # Only slots actually loaded hold a valid comb; selecting an
                        # unloaded slot would emit garbage.
                        n_loaded = int(self.fw_modulation_state['n_slots']) if self.fw_modulation_state else 0
                        if not 0 <= slot < n_loaded:
                            raise ValueError(
                                f'slot must be in 0..{n_loaded - 1} (loaded slots), got {slot}')
                        await self.to_thread(firmware_lib.set_fw_modulation_slot, self.r_fast, slot)
                        if self.fw_modulation_cfg is not None:
                            self.fw_modulation_cfg['mode'] = 'manual'
                        if self.fw_modulation_state is not None:
                            self.fw_modulation_state['mode'] = 'manual'
                            self.fw_modulation_state['slot'] = slot
                        await self.send_response(writer, {'status': 'success',
                            'result': {'slot': slot}})
                    except Exception as e:
                        print(traceback.format_exc())
                        await self.send_response(writer, {'status': 'error', 'message': str(e)})

                elif request == 'get_fw_modulation_slot':
                    # Report the live LO slot. Only well-defined in manual mode
                    # (auto round-robins, so the live slot is read per-accumulation
                    # from the frame tag). Pure state read (no hardware access).
                    try:
                        if not self.e_fw_modulation_enabled.is_set():
                            raise ValueError(
                                'firmware-slot modulation not enabled; call '
                                "enable_modulation(engine='fw', mode='manual') first")
                        st = self.fw_modulation_state or {}
                        mode = st.get('mode', 'auto')
                        slot = st.get('slot') if mode == 'manual' else None
                        await self.send_response(writer, {'status': 'success',
                            'result': {'slot': slot, 'mode': mode}})
                    except Exception as e:
                        print(traceback.format_exc())
                        await self.send_response(writer, {'status': 'error', 'message': str(e)})

                elif request == 'update_fw_modulation':
                    # Seamless live update: recompute the slot combs against the
                    # existing armed bins and swap them in via the inactive
                    # ping-pong buffer + flip (glitch-free, no dropped samples).
                    try:
                        if self.fw_modulation_cfg is None or self.fw_modulation_params is None:
                            raise ValueError(
                                'firmware-slot modulation not armed; call '
                                "enable_modulation(engine='fw') first")
                        c = self.fw_modulation_cfg
                        center = message.get('center', c['center'])
                        slot_offsets = message.get('offsets', c['slot_offsets'])
                        n_dwell = int(message.get('n_dwell', c['n_dwell']))
                        n_settle = int(message.get('n_settle', c['n_settle']))
                        mode = message.get('mode', c['mode'])
                        compensate_rx_ticks = int(
                            message.get('compensate_rx_ticks', c.get('compensate_rx_ticks', 0)))
                        force = bool(message.get('force', False))
                        armed = self.fw_modulation_params.get('armed')
                        bundle, state, cfg = await self.to_thread(
                            self._prepare_fw_modulation, center, slot_offsets, c['mod_indices'],
                            n_dwell, mode=mode, n_settle=n_settle,
                            compensate_rx_ticks=compensate_rx_ticks, armed=armed,
                            compensate_filterbank=c.get('compensate_filterbank'))
                        if bundle['needs_recenter'] and not force:
                            raise ValueError(
                                'update pushes at least one tone beyond fixed-bin coverage; '
                                'reduce the offsets, disable+enable to recentre, or pass force=True')
                        cfg['linewidth_hz'] = c.get('linewidth_hz')
                        rev = self._next_fw_modulation_revision(cfg)
                        previous_center = np.asarray(c['center'], dtype=float)
                        await self.to_thread(self._update_fw_modulation, bundle, cfg, rev)
                        self.fw_modulation_params = bundle
                        self.fw_modulation_cfg = cfg
                        state['enabled'] = self.e_fw_modulation_enabled.is_set()
                        state['applied_revision'] = rev
                        state['revision_history'] = dict(self._fw_modulation_revision_history)
                        # A seamless update rides the running slot cycle without
                        # re-selecting, so preserve the live manual slot rather than
                        # snapping the rebuilt state back to slot 0.
                        if cfg['mode'] == 'manual' and self.fw_modulation_state is not None:
                            state['slot'] = self.fw_modulation_state.get('slot', 0)
                        self.fw_modulation_state = state
                        self._announce_tone_update('update', {
                            'cfg': cfg, 'state': state, 'revision': rev,
                            'engine': 'fw'}, previous_center)
                        await self.send_response(writer, {'status': 'success',
                            'warnings': list(state.get('warnings', [])),
                            'result': {
                                'revision': rev, 'mode': cfg['mode'],
                                'n_slots': state['n_slots'], 'n_dwell': cfg['n_dwell'],
                                'n_settle': cfg['n_settle'],
                                'needs_recenter': bundle['needs_recenter'],
                                'any_beyond_half_bin': state['any_beyond_half_bin'],
                                'tones_beyond_half_bin': state['tones_beyond_half_bin'],
                            }})
                    except Exception as e:
                        print(traceback.format_exc())
                        await self.send_response(writer, {'status': 'error', 'message': str(e)})

                elif request == 'recenter_fw_modulation':
                    # Deliberate brief break: reload the channel maps with FRESH
                    # armed bins for the current (or new) centre/offsets and re-apply
                    # -- the case the seamless in-bin ping-pong flip cannot cover
                    # (a tone moving out of its armed FFT bin). The mixer LO combs
                    # are ping-pong buffered but the channel maps are not.
                    try:
                        if self.fw_modulation_cfg is None:
                            raise ValueError(
                                'firmware-slot modulation not armed; call '
                                "enable_modulation(engine='fw') first")
                        c = self.fw_modulation_cfg
                        center = message.get('center', c['center'])
                        slot_offsets = message.get('offsets', c['slot_offsets'])
                        n_dwell = int(message.get('n_dwell', c['n_dwell']))
                        n_settle = int(message.get('n_settle', c['n_settle']))
                        mode = message.get('mode', c['mode'])
                        compensate_rx_ticks = int(
                            message.get('compensate_rx_ticks', c.get('compensate_rx_ticks', 0)))
                        # armed=None -> snap fresh bins/maps for the centre.
                        bundle, state, cfg = await self.to_thread(
                            self._prepare_fw_modulation, center, slot_offsets, c['mod_indices'],
                            n_dwell, mode=mode, n_settle=n_settle,
                            compensate_rx_ticks=compensate_rx_ticks,
                            compensate_filterbank=c.get('compensate_filterbank'))
                        cfg['linewidth_hz'] = c.get('linewidth_hz')
                        rev = self._next_fw_modulation_revision(cfg)
                        previous_center = np.asarray(c['center'], dtype=float)
                        # Full load (writes chanmaps) + restart switching.
                        await self.to_thread(self._apply_fw_modulation, bundle, cfg)
                        self.fw_modulation_params = bundle
                        self.fw_modulation_cfg = cfg
                        state['enabled'] = self.e_fw_modulation_enabled.is_set()
                        state['applied_revision'] = rev
                        state['revision_history'] = dict(self._fw_modulation_revision_history)
                        self.fw_modulation_state = state
                        self._announce_tone_update('recenter', {
                            'cfg': cfg, 'state': state, 'revision': rev,
                            'engine': 'fw'}, previous_center)
                        await self.send_response(writer, {'status': 'success',
                            'warnings': list(state.get('warnings', [])),
                            'result': {
                                'revision': rev, 'mode': cfg['mode'],
                                'n_slots': state['n_slots'], 'n_dwell': cfg['n_dwell'],
                                'n_settle': cfg['n_settle'],
                                'needs_recenter': bundle['needs_recenter'],
                                'any_beyond_half_bin': state['any_beyond_half_bin'],
                                'tones_beyond_half_bin': state['tones_beyond_half_bin'],
                            }})
                    except Exception as e:
                        print(traceback.format_exc())
                        await self.send_response(writer, {'status': 'error', 'message': str(e)})

                elif request == 'disable_fw_modulation':
                    # Stop firmware-slot switching; tones rest at the centre comb
                    # (slot 0). The resident config stays so enable_modulation(
                    # engine='fw') with no args re-arms quickly.
                    try:
                        self.e_fw_modulation_enabled.clear()
                        await self.to_thread(self._rest_fw_modulation)
                        if self.fw_modulation_state is not None:
                            self.fw_modulation_state['enabled'] = False
                        self._announce_tone_update('disable')
                        await self.send_response(writer, {'status': 'success'})
                    except Exception as e:
                        print(traceback.format_exc())
                        await self.send_response(writer, {'status': 'error', 'message': str(e)})

                elif request == 'purge_modulation_revisions':
                    # Clear the accumulated revision->config map and reset the
                    # revision counter to 0 for a clean slate between experiments.
                    # The map only ever grows (one entry per enable/update/recenter)
                    # and is shipped in every get_info('modulation'); purge it
                    # once decoding of the captured frames is done.
                    #
                    # Refuse while modulation is enabled: an armed/updated config
                    # may still be pending (un-applied), carrying its own frozen
                    # revision_history snapshot. The next frame producer applies
                    # that snapshot and silently resurrects the purged entries, so
                    # the purge would not stick. Require disable_modulation first.
                    if self.e_modulation_enabled.is_set() or self.e_fw_modulation_enabled.is_set():
                        await self.send_response(writer, {'status': 'error',
                            'message': 'modulation is enabled; call disable_modulation() '
                                       'before purging revisions (an armed config can carry '
                                       'a pending snapshot that would resurrect the history)'})
                    else:
                        purged = (len(self._modulation_revision_history)
                                  + len(self._fw_modulation_revision_history))
                        self._modulation_revision = 0
                        self._modulation_revision_history = {}
                        if self.modulation_state is not None:
                            self.modulation_state['revision_history'] = {}
                        self._fw_modulation_revision = 0
                        self._fw_modulation_revision_history = {}
                        if self.fw_modulation_state is not None:
                            self.fw_modulation_state['revision_history'] = {}
                        await self.send_response(writer, {'status': 'success',
                            'result': {'purged': purged, 'revision': 0}})

                elif request == 'set_resonator_calibrations':
                    # Store (or with record=None clear) a client's resonator
                    # calibration record; see _info_resonators.
                    try:
                        from souk_readout_tools.resonator import is_calibration_record
                        record = message.get('record')
                        if record is None:
                            self.resonator_calibration = None
                        elif not is_calibration_record(record):
                            raise ValueError('record is not a resonator calibration '
                                             'record (resonator.calibration_record)')
                        else:
                            self.resonator_calibration = {
                                'record': record, 'pushed_unix': time.time()}
                        await self.send_response(writer, {'status': 'success',
                            'result': self._info_resonators()})
                    except Exception as e:
                        print(traceback.format_exc())
                        await self.send_response(writer, {'status': 'error', 'message': str(e)})

                elif request == 'enable_tracking':
                    # Start (or reconfigure) the FFM tone-tracking loop on
                    # whichever modulation engine is armed (fw or sw). Needs
                    # the client's pushed calibration to circle-centre the
                    # I/Q (the server does no fitting);
                    # three distinct offsets for the curvature estimator,
                    # none for 'mobius'. dry_run defaults to True: full
                    # estimate/decide/log/announce pipeline, no hardware
                    # applies.
                    try:
                        params = dict(self.TRACKING_DEFAULTS)
                        for key in params:
                            if key in message:
                                params[key] = message[key]
                        unknown = (set(message) - set(params)
                                   - {'request'})
                        if unknown:
                            raise ValueError(
                                f'unknown tracking parameter(s) {sorted(unknown)}')
                        if self.tracking is not None:
                            self.tracking.stop()
                            self.tracking = None
                        # The estimator works on circle-centred I/Q, so every
                        # tracked tone needs a calibration: the client's pushed
                        # record (which also supplies the linewidths when none
                        # are given).
                        cfg = ((self.fw_modulation_cfg
                                if self.e_fw_modulation_enabled.is_set()
                                else self.modulation_cfg) or self.fw_modulation_cfg)
                        if cfg is None:
                            raise ValueError('modulation must be armed '
                                             '(enable_modulation) before enable_tracking')
                        calibrations, source, rx_gain = await self.to_thread(
                            self._tracking_calibrations,
                            [int(t) for t in cfg['mod_indices']])
                        runtime = tone_tracking.TrackingRuntime(
                            self, params, calibrations, calibration_source=source,
                            rx_gain=rx_gain)
                        runtime.start()
                        self.tracking = runtime
                        await self.send_response(writer, {'status': 'success',
                            'result': runtime.status()})
                    except Exception as e:
                        print(traceback.format_exc())
                        await self.send_response(writer, {'status': 'error', 'message': str(e)})

                elif request == 'disable_tracking':
                    if self.tracking is not None:
                        self.tracking.stop()
                        self.tracking = None
                    await self.send_response(writer, {'status': 'success'})

                elif request == 'hold_tracking':
                    if self.tracking is None:
                        await self.send_response(writer, {'status': 'error',
                            'message': 'tracking is not enabled'})
                    else:
                        self.tracking.held = True
                        await self.send_response(writer, {'status': 'success'})

                elif request == 'resume_tracking':
                    if self.tracking is None:
                        await self.send_response(writer, {'status': 'error',
                            'message': 'tracking is not enabled'})
                    else:
                        self.tracking.held = False
                        await self.send_response(writer, {'status': 'success'})

                elif request == 'commit_tracking_updates':
                    # Immediate on-demand commit of the staged corrections,
                    # optionally filtered by class ('lo'/'bin') and/or tones.
                    try:
                        if self.tracking is None:
                            raise ValueError('tracking is not enabled')
                        classes = message.get('classes')
                        if classes is None:
                            classes = list(tone_tracking.UPDATE_CLASSES)
                        elif isinstance(classes, str):
                            classes = [classes]
                        tones = message.get('tones')
                        if tones is not None:
                            tones = [int(t) for t in tones]
                        results = await self.tracking.commit(
                            classes=classes, tones=tones)
                        await self.send_response(writer, {'status': 'success',
                            'result': {'commits': results}})
                    except Exception as e:
                        print(traceback.format_exc())
                        await self.send_response(writer, {'status': 'error', 'message': str(e)})

                elif request == 'enable_triggered_stream':
                    if self.stream_process is not None:
                        await self.send_response(writer, {'status': 'error', 'message':
                            'triggered streams are not supported with the stream process'})
                    else:
                        self._set_streaming(False)
                        self.e_triggered_stream_enabled.set()
                        await self.send_response(writer, {'status': 'success'})

                elif request == 'disable_triggered_stream':
                    self.e_triggered_stream_enabled.clear()
                    await self.send_response(writer, {'status': 'success'})

                elif request == 'send_fake_trigger':
                    self.fake_trigger_event.set()
                    await self.send_response(writer, {'status': 'error', 'message': 'Not implemented'})

                elif request == 'check_input_saturation':
                    iterations = message.get('iterations')
                    result,details = firmware_lib.check_input_saturation(self.r,self.r_fast,iterations=iterations)
                    await self.send_response(writer, {'status': 'success', 'result': result, 'details': details})

                elif request == 'check_output_saturation':
                    iterations = message.get('iterations')
                    result,details = firmware_lib.check_output_saturation(self.r_fast,iterations=iterations)
                    await self.send_response(writer, {'status': 'success', 'result': result, 'details': details})

                elif request == 'check_dsp_overflow':
                    duration_s = message.get('duration_s')
                    result,details = firmware_lib.check_dsp_overflow(self.r,duration_s=duration_s)
                    await self.send_response(writer, {'status': 'success', 'result': result, 'details': details})

                elif request == 'maximise_tx_power':
                    if 'headroom_db' in message:
                        # Renamed, and select_headroom_kwargs would otherwise
                        # drop it silently and quietly apply the default.
                        raise ValueError(
                            "maximise_tx_power: 'headroom_db' is now "
                            "'dac_headroom_db' (older client)")
                    reference_plane = message.get('reference_plane', 'detector')
                    power_limit_dbm = message.get('power_limit_dbm', None)
                    # compression_headroom_db / compression_check ride along in
                    # headroom_kwargs below.
                    rx_policy = message.get('rx_policy', 'protect')
                    digital_only = message.get('digital_only', False)
                    rf_only = message.get('rf_only', False)
                    forced_controls = {
                        k: message[k] for k in firmware_lib.POWER_FORCE_CONTROL_KEYS
                        if k in message
                    }
                    # Margins are forwarded only when the caller set them, so
                    # firmware_lib holds the one copy of each default.
                    headroom_kwargs = firmware_lib.select_headroom_kwargs(
                        message, firmware_lib.maximise_tx_power)
                    amps,psb_fft_shift,psb_scale,dsp,dac = firmware_lib.maximise_tx_power(
                        self.r, self.r_fast, self.config,
                        reference_plane=reference_plane, rf_peripherals=self.rf_peripherals,
                        power_limit_dbm=power_limit_dbm,
                        rx_policy=rx_policy, digital_only=digital_only,
                        rf_only=rf_only, **headroom_kwargs, **forced_controls)
                    result = {'amps': amps.tolist(), 'psb_fft_shift': psb_fft_shift, 'psbscale': psb_scale, 'dsp_ovf': dsp, 'dac_levels': dac}
                    if isinstance(dac, dict) and 'tx_compression' in dac:
                        result['tx_compression'] = dac['tx_compression']
                    if isinstance(dac, dict) and 'rx_compression' in dac:
                        result['rx_compression'] = dac['rx_compression']
                    checked = await self._overvoltage_after_change('maximise_tx_power')
                    await self.send_response(writer, {'status': 'success', 'result': result, **checked})

                elif request == 'maximise_rx_power':
                    rf_cfg = self.config.get('rf_frontend', {}) or {}
                    rf_peripherals = (
                        self.rf_peripherals
                        if rf_cfg.get('connected', False) else None
                    )
                    kwargs = {'rf_peripherals': rf_peripherals}
                    if 'digital_only' in message:
                        kwargs['digital_only'] = message['digital_only']
                    if 'rf_only' in message:
                        kwargs['rf_only'] = message['rf_only']
                    kwargs.update(firmware_lib.select_headroom_kwargs(
                        message, firmware_lib.maximise_rx_power))
                    for key in firmware_lib.POWER_FORCE_CONTROL_KEYS:
                        if key in message:
                            kwargs[key] = message[key]
                    dsa, pfb_fft_shift, dsp, adc, rx_atten = firmware_lib.maximise_rx_power(self.r, self.r_fast, self.config, **kwargs)
                    # Get RX amp bypass state only when the mixerless module is active.
                    has_bypass_amps = bool(
                        rf_cfg.get('connected', False)
                        and rf_peripherals is not None
                        and getattr(rf_peripherals, 'enabled', False)
                        and getattr(rf_peripherals, 'supports_bypass_amps', False)
                    )
                    rx_amp_bypass = rf_peripherals.get_rx_amp_bypass() if has_bypass_amps else None
                    result = {
                        'dsa': dsa,
                        'pfb_fft_shift': pfb_fft_shift,
                        'dsp_ovf': dsp,
                        'adc_levels': adc,
                        'rx_attenuation_db': rx_atten,
                        'rx_amp_bypass': rx_amp_bypass
                    }
                    if isinstance(adc, dict) and 'rx_compression' in adc:
                        result['rx_compression'] = adc['rx_compression']
                    await self.send_response(writer, {'status': 'success', 'result': result})

                elif request == 'maximise_rx_dsp_gain':
                    pfb_fft_shift, dsp = firmware_lib.maximise_rx_dsp_gain(self.r)
                    result = {
                        'pfb_fft_shift': pfb_fft_shift,
                        'dsp_ovf': dsp,
                    }
                    await self.send_response(
                        writer, {'status': 'success', 'result': result})
                
                elif request == 'optimise_tx_snr':
                    kwargs = {'rf_peripherals': self.rf_peripherals}
                    if 'reference_plane' in message:
                        kwargs['reference_plane'] = message['reference_plane']
                    if 'digital_only' in message:
                        kwargs['digital_only'] = message['digital_only']
                    if 'rf_only' in message:
                        kwargs['rf_only'] = message['rf_only']
                    kwargs.update(firmware_lib.select_headroom_kwargs(
                        message, firmware_lib.optimise_tx_snr))
                    for key in firmware_lib.POWER_FORCE_CONTROL_KEYS:
                        if key in message:
                            kwargs[key] = message[key]
                    amps,psb_fft_shift,psb_scale,dsp,dac = firmware_lib.optimise_tx_snr(self.r,self.r_fast,self.config, **kwargs)
                    result = {'amps': amps.tolist(), 'psb_fft_shift': psb_fft_shift, 'psbscale': psb_scale, 'dsp_ovf': dsp, 'dac_levels': dac}
                    await self.send_response(writer, {'status': 'success', 'result': result})
                
                elif request == 'optimise_rx_snr':
                    kwargs = {'rf_peripherals': self.rf_peripherals}
                    if 'digital_only' in message:
                        kwargs['digital_only'] = message['digital_only']
                    if 'rf_only' in message:
                        kwargs['rf_only'] = message['rf_only']
                    kwargs.update(firmware_lib.select_headroom_kwargs(
                        message, firmware_lib.optimise_rx_snr))
                    for key in firmware_lib.POWER_FORCE_CONTROL_KEYS:
                        if key in message:
                            kwargs[key] = message[key]
                    pfb_fft_shift,dsp,adc = firmware_lib.optimise_rx_snr(self.r,self.r_fast,self.config, **kwargs)
                    result = {'pfb_fft_shift': pfb_fft_shift, 'dsp_ovf': dsp, 'adc_levels': adc}
                    await self.send_response(writer, {'status': 'success', 'result': result})

                elif request == 'fix_dac_saturation':
                    psb_scale, dsp, dac = firmware_lib.fix_dac_saturation(
                        self.r, self.r_fast, self.config,
                        **firmware_lib.select_headroom_kwargs(
                            message, firmware_lib.fix_dac_saturation))
                    result = {'psbscale': psb_scale, 'dsp_ovf': dsp, 'dac_levels': dac}
                    await self.send_response(writer, {'status': 'success', 'result': result})
                
                elif request == 'fix_adc_saturation':
                    result = firmware_lib.fix_adc_saturation(
                        self.r, self.r_fast, self.config,
                        rf_peripherals=self.rf_peripherals,
                        **firmware_lib.select_headroom_kwargs(
                            message, firmware_lib.fix_adc_saturation))
                    await self.send_response(writer, {'status': 'success', 'result': result})

                elif request == 'fix_dsp_overflow':
                    duration_s = message.get('duration_s', 0.5)
                    max_iterations = message.get('max_iterations', 10)
                    changed, details = firmware_lib.fix_dsp_overflow(self.r, duration_s=duration_s, max_iterations=max_iterations)
                    result = {'changed': changed, 'details': details}
                    await self.send_response(writer, {'status': 'success', 'result': result})

                # -- RF peripheral (attenuator / amp bypass) commands --

                elif request == 'get_rf_peripheral_status':
                    if self.rf_peripherals is not None and self.rf_peripherals.enabled:
                        result = self.rf_peripherals.get_status()
                    else:
                        result = {'enabled': False}
                    await self.send_response(writer, {'status': 'success', 'result': result})

                elif request == 'set_tx_attenuation':
                    value = float(message.get('value'))
                    self.rf_peripherals.set_tx_attenuation(value)
                    result = {'tx_attenuation_db': self.rf_peripherals.get_tx_attenuation()}
                    checked = await self._overvoltage_after_change('set_tx_attenuation')
                    await self.send_response(writer, {'status': 'success', 'result': result, **checked})

                elif request == 'get_tx_attenuation':
                    result = {'tx_attenuation_db': self.rf_peripherals.get_tx_attenuation()}
                    await self.send_response(writer, {'status': 'success', 'result': result})

                elif request == 'set_rx_attenuation':
                    value = float(message.get('value'))
                    self.rf_peripherals.set_rx_attenuation(value)
                    result = {'rx_attenuation_db': self.rf_peripherals.get_rx_attenuation()}
                    checked = await self._overvoltage_after_change('set_rx_attenuation')
                    await self.send_response(writer, {'status': 'success', 'result': result, **checked})

                elif request == 'get_rx_attenuation':
                    result = {'rx_attenuation_db': self.rf_peripherals.get_rx_attenuation()}
                    await self.send_response(writer, {'status': 'success', 'result': result})

                elif request == 'set_adc_dsa':
                    value = float(message.get('value'))
                    applied = firmware_lib.set_adc_dsa_db(self.r, self.config, value)
                    result = {'adc_dsa_db': applied}
                    checked = await self._overvoltage_after_change('set_adc_dsa')
                    await self.send_response(writer, {'status': 'success', 'result': result, **checked})

                elif request == 'release_adc_overvoltage':
                    checked = await self._overvoltage_after_change(
                        'release_adc_overvoltage', wait=False)
                    await self.send_response(writer, {
                        'status': 'success', 'released': bool(checked), **checked})

                elif request == 'get_adc_dsa':
                    programmed = firmware_lib.get_adc_dsa_db(self.r, self.config)
                    # get_dsa cannot see a latched over-voltage trip's 15 dB.
                    latched = firmware_lib.note_adc_overvoltage(
                        self.r, self.config, self.r_fast, 'get_adc_dsa')
                    result = {'adc_dsa_db': programmed,
                              'adc_overvoltage': latched,
                              'adc_dsa_effective_db': firmware_lib.effective_adc_dsa_db(
                                  programmed, bool(latched)),
                              'adc_dsa_effective_uncertain': firmware_lib.effective_adc_dsa_uncertain(
                                  programmed, bool(latched))}
                    await self.send_response(writer, {'status': 'success', 'result': result})

                elif request == 'set_tx_amp_bypass':
                    bypass = bool(message.get('bypass'))
                    self.rf_peripherals.set_tx_amp_bypass(bypass)
                    result = {'tx_amp_bypass': self.rf_peripherals.get_tx_amp_bypass()}
                    checked = await self._overvoltage_after_change('set_tx_amp_bypass')
                    await self.send_response(writer, {'status': 'success', 'result': result, **checked})

                elif request == 'get_tx_amp_bypass':
                    result = {'tx_amp_bypass': self.rf_peripherals.get_tx_amp_bypass()}
                    await self.send_response(writer, {'status': 'success', 'result': result})

                elif request == 'set_rx_amp_bypass':
                    bypass = bool(message.get('bypass'))
                    self.rf_peripherals.set_rx_amp_bypass(bypass)
                    result = {'rx_amp_bypass': self.rf_peripherals.get_rx_amp_bypass()}
                    checked = await self._overvoltage_after_change('set_rx_amp_bypass')
                    await self.send_response(writer, {'status': 'success', 'result': result, **checked})

                elif request == 'get_rx_amp_bypass':
                    result = {'rx_amp_bypass': self.rf_peripherals.get_rx_amp_bypass()}
                    await self.send_response(writer, {'status': 'success', 'result': result})

                # --- LNA bias control ---

                elif request == 'get_lna_controller_status':
                    if self.lna_controller is not None:
                        result = self.lna_controller.get_status()
                    else:
                        result = {'enabled': False}
                    await self.send_response(writer, {'status': 'success', 'result': result})

                elif request == 'get_lna_bias_status':
                    channel = message.get('channel')
                    if channel is not None:
                        channel = int(channel)
                    result = self.lna_controller.get_lna_bias_status(channel)
                    await self.send_response(writer, {'status': 'success', 'result': result})

                elif request == 'get_lna_bias_status_all':
                    result = self.lna_controller.get_lna_bias_status_all()
                    await self.send_response(writer, {'status': 'success', 'result': result})

                elif request == 'set_lna_bias_voltage':
                    voltage_v = float(message.get('voltage_v'))
                    channel = message.get('channel')
                    if channel is not None:
                        channel = int(channel)
                    method = message.get('method', 'remote')
                    blind = message.get('blind', False)
                    result = self.lna_controller.set_lna_bias_voltage(
                        voltage_v, channel, method, blind,
                    )
                    if not result.get('success', True):
                        await self.send_response(writer, {
                            'status': 'error',
                            'message': result.get('message', 'LNA bias set failed'),
                            'result': result,
                        })
                    else:
                        await self.send_response(writer, {'status': 'success', 'result': result})

                elif request == 'soft_off_lna_bias':
                    channel = message.get('channel')
                    if channel is not None:
                        channel = int(channel)
                    result = self.lna_controller.soft_off_lna_bias(channel)
                    if not result.get('success', True):
                        await self.send_response(writer, {
                            'status': 'error',
                            'message': result.get('message', 'LNA soft off failed'),
                            'result': result,
                        })
                    else:
                        await self.send_response(writer, {'status': 'success', 'result': result})

                elif request == 'set_lna_bias_voltage_all':
                    voltage_v = float(message.get('voltage_v'))
                    method = message.get('method', 'remote')
                    blind = message.get('blind', False)
                    result = self.lna_controller.set_lna_bias_voltage_all(
                        voltage_v, method, blind,
                    )
                    failed = [r for r in result.values() if not r.get('success', True)]
                    if failed:
                        msgs = '; '.join(
                            f"chn {r['channel']}: {r.get('message', 'failed')}"
                            for r in failed
                        )
                        await self.send_response(writer, {
                            'status': 'error',
                            'message': f'{len(failed)}/{len(result)} channels failed: {msgs}',
                            'result': result,
                        })
                    else:
                        await self.send_response(writer, {'status': 'success', 'result': result})

                elif request == 'soft_off_lna_bias_all':
                    result = self.lna_controller.soft_off_lna_bias_all()
                    failed = [r for r in result.values() if not r.get('success', True)]
                    if failed:
                        msgs = '; '.join(
                            f"chn {r['channel']}: {r.get('message', 'failed')}"
                            for r in failed
                        )
                        await self.send_response(writer, {
                            'status': 'error',
                            'message': f'{len(failed)}/{len(result)} channels failed: {msgs}',
                            'result': result,
                        })
                    else:
                        await self.send_response(writer, {'status': 'success', 'result': result})

                elif request == 'set_lna_output_enabled':
                    enabled = bool(message.get('enabled'))
                    channel = message.get('channel')
                    if channel is not None:
                        channel = int(channel)
                    result = self.lna_controller.set_lna_output_enabled(
                        enabled, channel,
                    )
                    if not result.get('success', True):
                        await self.send_response(writer, {
                            'status': 'error',
                            'message': result.get(
                                'message', 'LNA output enable failed'),
                            'result': result,
                        })
                    else:
                        await self.send_response(writer, {'status': 'success', 'result': result})

                elif request == 'set_lna_output_enabled_all':
                    enabled = bool(message.get('enabled'))
                    result = self.lna_controller.set_lna_output_enabled_all(enabled)
                    failed = [r for r in result.values() if not r.get('success', True)]
                    if failed:
                        msgs = '; '.join(
                            f"chn {r['channel']}: {r.get('message', 'failed')}"
                            for r in failed
                        )
                        await self.send_response(writer, {
                            'status': 'error',
                            'message': f'{len(failed)}/{len(result)} channels failed: {msgs}',
                            'result': result,
                        })
                    else:
                        await self.send_response(writer, {'status': 'success', 'result': result})

                elif request == 'get_samples':
                    num_samples = message.get('num_samples')
                    burst = message.get('burst', False)
                    task = asyncio.create_task(self.get_samples(
                        writer, num_samples, burst=burst,
                        sparse_read=message.get('sparse_read'),
                        warmup=message.get('warmup')))
                    self.tasks.append(task)

                elif request == 'get_accumulator_snapshots':
                    tone_index = message.get('tone_index')
                    num_snapshots = message.get('num_snapshots')
                    if message.get('fast', False):
                        task = asyncio.create_task(self.batch_accumulator_snapshots(writer, [tone_index], num_snapshots))
                    else:
                        task = asyncio.create_task(self.get_accumulator_snapshots(writer, tone_index, num_snapshots))
                    self.tasks.append(task)

                elif request == 'batch_accumulator_snapshots':
                    tone_indices = message.get('tone_indices')
                    num_snapshots = message.get('num_snapshots')
                    task = asyncio.create_task(self.batch_accumulator_snapshots(writer, tone_indices, num_snapshots))
                    self.tasks.append(task)

                elif request == 'batch_adc_snapshots':
                    num_snapshots = message.get('num_snapshots', 1)
                    task = asyncio.create_task(self.batch_adc_snapshots(writer, num_snapshots))
                    self.tasks.append(task)

                elif request == 'batch_dac_snapshots':
                    num_snapshots = message.get('num_snapshots', 1)
                    task = asyncio.create_task(self.batch_dac_snapshots(writer, num_snapshots))
                    self.tasks.append(task)

                elif request == 'get_adc_snapshot':
                    try:
                        snapshot, tt = firmware_lib.get_adc_snapshot_fast(self.r_fast, with_tt=True)
                        data = base64.b64encode(snapshot.tobytes()).decode()
                        result = {'snapshot': data, 'length': len(snapshot), 'timestamp': tt}
                        await self.send_response(writer, {'status': 'success', 'result': result})
                    except Exception as e:
                        await self.send_response(writer, {'status': 'error', 'message': str(e)})

                elif request == 'get_dac_snapshot':
                    try:
                        dac0, dac1, tt = firmware_lib.get_dac_snapshot_fast(self.r_fast, with_tt=True)
                        data0 = base64.b64encode(dac0.tobytes()).decode()
                        data1 = base64.b64encode(dac1.tobytes()).decode()
                        result = {'dac0': data0, 'dac1': data1, 'length': len(dac0), 'timestamp': tt}
                        await self.send_response(writer, {'status': 'success', 'result': result})
                    except Exception as e:
                        await self.send_response(writer, {'status': 'error', 'message': str(e)})

                elif request == 'sweep':
                    if self.sweep_task is None or self.sweep_task.done():
                        try:
                            self._refuse_while_streaming('sweep')
                            self._begin_exclusive_frequency_operation('sweep')
                            centers = message.get('centers')
                            spans = message.get('spans')
                            points = message.get('points')
                            samples_per_point = message.get('samples_per_point')
                            direction = message.get('direction')
                            refresh_adc_cal = message.get('refresh_adc_cal', True)
                            adc_cal_settle_time = message.get('adc_cal_settle_time', 2.0)
                            autosync = message.get('autosync', False)
                            setup_sync = message.get('setup_sync', True)
                            mrst = message.get('mrst', False)
                            setup_mrst = message.get('setup_mrst', False)
                            compensate_rx_ticks = int(message.get('compensate_rx_ticks', 0))
                            settle_accumulations = int(message.get('settle_accumulations', 4))
                            chanmap_settle_accumulations = int(message.get('chanmap_settle_accumulations', 4))
                            compensate_filterbank = message.get('compensate_filterbank')
                            if compensate_filterbank is not None:
                                compensate_filterbank = bool(compensate_filterbank)
                            snap = message.get('snap')
                            self.latest_sweep_data_valid = False
                            self.sweep_progress = 0.0
                            self.sweep_state = {'state': 'running', 'message': 'Sweep in progress'}
                            #print('asyncio create task, sweep task')
                            self.sweep_task = asyncio.create_task(
                                self.sweep(centers, spans, points, samples_per_point,
                                           direction, refresh_adc_cal=refresh_adc_cal,
                                           adc_cal_settle_time=adc_cal_settle_time,
                                           autosync=autosync, setup_sync=setup_sync, mrst=mrst, setup_mrst=setup_mrst,
                                           compensate_rx_ticks=compensate_rx_ticks,
                                           settle_accumulations=settle_accumulations,
                                           chanmap_settle_accumulations=chanmap_settle_accumulations,
                                           compensate_filterbank=compensate_filterbank, snap=snap)
                            )

                            #print('await send response')
                            await self.send_response(writer, {'status': 'success', 'message': 'Sweep in progress'})
                        except Exception as e:
                            self.sweep_progress = 1.0
                            self.sweep_state = {'state': 'error', 'message': str(e)}
                            await self.send_response(writer, {'status': 'error', 'message': str(e)})
                    else:
                        await self.send_response(writer, {'status': 'error', 'message': 'Sweep already in progress'})
                
                elif request == 'get_sweep_progress':
                    progress = self.sweep_progress
                    if self.sweep_task is not None and not self.sweep_task.done():
                        progress = min(progress, 0.999999)
                    response = {'status': 'success', 'progress': progress}
                    response.update(self.sweep_state)
                    await self.send_response(writer, response)
                    
                elif request == 'get_sweep_data':
                    if self.latest_sweep_data_valid:
                        sweep_f = self.latest_sweep_results['sweep_frequencies'].astype('f8')
                        sweep_z = self.latest_sweep_results['sweep_responses'].astype('complex128')
                        sweep_e = self.latest_sweep_results['sweep_sems'].astype('complex128')
                        sweep_tt = self.latest_sweep_results['telescope_time'].astype('u8')
                        sweep = {}
                        sweep['f'] = base64.b64encode(sweep_f.tobytes()).decode()
                        sweep['z'] = base64.b64encode(sweep_z.tobytes()).decode()
                        sweep['e'] = base64.b64encode(sweep_e.tobytes()).decode()
                        sweep['tt'] = base64.b64encode(sweep_tt.tobytes()).decode()
                        readout_corr = self.latest_sweep_results.get('readout_correction')
                        if readout_corr is not None:
                            sweep['readout_correction'] = base64.b64encode(
                                np.asarray(readout_corr, dtype='f8').tobytes()).decode()

                        # for i in range(len(sweep_f[0])):
                        #     tone={}
                        #     tone['f'] = sweep_f[:,i].tolist()
                        #     tone['i'] = sweep_z[:,i].real.tolist()
                        #     tone['q'] = sweep_z[:,i].imag.tolist()
                        #     tone['ei'] = sweep_e[:,i].real.tolist()
                        #     tone['eq'] = sweep_e[:,i].imag.tolist()
                        #     sweep[f'{i:04d}'] = tone

                        data={'date': time.strftime("%Y-%m-%d %H:%M:%S UTC%z"),
                              'num_tones': len(sweep_f[0]),
                              'num_points': len(sweep_f),
                              'centers': self.latest_sweep_results.get('centers'),
                              'spans': self.latest_sweep_results.get('spans'),
                              'samples_per_point': self.latest_sweep_results['samples_per_point'],
                              'settle_accumulations': self.latest_sweep_results.get('settle_accumulations', 4),
                              'chanmap_settle_accumulations': self.latest_sweep_results.get('chanmap_settle_accumulations', 4),
                              'sweep': sweep,
                              'info': self.latest_sweep_results.get('info') or self.get_info('all')}
                        

                        await self.send_response(writer, {'status': 'success', 'data': data})
                    else:
                        await self.send_response(writer, {'status': 'error', 'message': 'No valid sweep data available yet, please perform a sweep first'})
                
                elif request == 'get_sweep_raw_samples':
                    if self.latest_sweep_data_valid:
                        sweep_z = self.latest_sweep_data['sweep_data']
                        samples,points,tones = sweep_z.shape

                        # data_i = sweep_z.real.tolist()
                        # data_q = sweep_z.imag.tolist()
                        data_i = base64.b64encode(sweep_z.real.astype('float64').tobytes()).decode()
                        data_q = base64.b64encode(sweep_z.imag.astype('float64').tobytes()).decode()
                        data = {'samples':samples,
                                'points':points,
                                'tones':tones,
                                'data_i': data_i,
                                'data_q': data_q}
                        
                        await self.send_response(writer, {'status': 'success', 'data': data})
                    else:
                        await self.send_response(writer, {'status': 'error', 'message': 'No valid sweep data available yet, please perform a sweep first'})
                



                elif request == 'get_sweep_txt':
                    if self.latest_sweep_data_valid:
                        sweep_f = self.latest_sweep_results['sweep_frequencies']
                        sweep_z = self.latest_sweep_results['sweep_responses']
                        sweep_e = self.latest_sweep_results['sweep_sems']
                        data = '# Sweep file\n'
                        data += f'# date: {time.strftime("%Y-%m-%d %H:%M:%S %Z")}\n'
                        data += f'# num_tones: {len(sweep_f[0])}\n'
                        data += f'# num_points: {len(sweep_f)}\n'
                        data += f'# centers: {self.latest_sweep_results.get("centers")}\n'
                        data += f'# spans: {self.latest_sweep_results.get("spans")}\n'
                        data += f'# samples_per_point: {self.latest_sweep_results["samples_per_point"]}\n'
                        data += f'# settle_accumulations: {self.latest_sweep_results.get("settle_accumulations", 4)}\n'
                        data += f'# chanmap_settle_accumulations: {self.latest_sweep_results.get("chanmap_settle_accumulations", 4)}\n'
                        
                        data += '# info: '+str(self.latest_sweep_results.get('info') or self.get_info('all')) +'\n'
                        data += '#' + ' '.join([f'sweep_f_{k:04d} sweep_i_{k:04d} sweep_q_{k:04d} err_i_{k:04d} err_q_{k:04d}' for k in range(len(sweep_f))]) + '\n'

                        for j in range(len(sweep_f)):
                            for i in range(len(sweep_f[0])):
                                data += f'{sweep_f[i][j]:.6f} {sweep_z[i][j].real:.6f} {sweep_z[i][j].imag:.6f} {sweep_e[i][j].real:.6f} {sweep_e[i][j].imag:.6f} '
                            data += '\n'
                        

                        await self.send_response(writer, {'status': 'success', 'data': data})
                    else:
                        await self.send_response(writer, {'status': 'error', 'message': 'No valid sweep data available yet, please perform a sweep first'})

                elif request == 'retune':
                    if self.sweep_task is None or self.sweep_task.done():
                        try:
                            self._refuse_while_streaming('retune')
                            self._begin_exclusive_frequency_operation('retune')
                            centers = message.get('centers')
                            spans = message.get('spans')
                            points = message.get('points')
                            samples_per_point = message.get('samples_per_point')
                            direction = message.get('direction')
                            method = message.get('method')
                            freq_offsets = message.get('freq_offsets', None)
                            refresh_adc_cal = message.get('refresh_adc_cal', True)
                            adc_cal_settle_time = message.get('adc_cal_settle_time', 2.0)
                            autosync = message.get('autosync', False)
                            setup_sync = message.get('setup_sync', True)
                            mrst = message.get('mrst', False)
                            setup_mrst = message.get('setup_mrst', False)
                            compensate_rx_ticks = int(message.get('compensate_rx_ticks', 0))
                            settle_accumulations = int(message.get('settle_accumulations', 4))
                            chanmap_settle_accumulations = int(message.get('chanmap_settle_accumulations', 4))
                            compensate_filterbank = message.get('compensate_filterbank')
                            if compensate_filterbank is not None:
                                compensate_filterbank = bool(compensate_filterbank)
                            snap = message.get('snap')
                            self.latest_sweep_data_valid = False
                            self.sweep_progress = 0.0
                            self.sweep_state = {'state': 'running', 'message': 'Retune in progress'}
                            self.sweep_task = asyncio.create_task(
                                self.retune(centers, spans, points,
                                            samples_per_point, direction, method,
                                            freq_offsets,
                                            refresh_adc_cal=refresh_adc_cal,
                                            adc_cal_settle_time=adc_cal_settle_time,
                                            autosync=autosync, setup_sync=setup_sync, mrst=mrst, setup_mrst=setup_mrst,
                                            compensate_rx_ticks=compensate_rx_ticks,
                                            settle_accumulations=settle_accumulations,
                                            chanmap_settle_accumulations=chanmap_settle_accumulations,
                                            compensate_filterbank=compensate_filterbank, snap=snap)
                            )
                            await self.send_response(writer, {'status': 'success', 'message': 'Retune in progress'})
                        except Exception as e:
                            self.sweep_progress = 1.0
                            self.sweep_state = {'state': 'error', 'message': str(e)}
                            await self.send_response(writer, {'status': 'error', 'message': str(e)})
                    else:
                        await self.send_response(writer, {'status': 'error', 'message': 'Sweep or retune already in progress'})

                elif request == 'refresh_adc_cal':
                    # Inline rather than firmware_lib.refresh_adc_cal() to use
                    # async sleep and keep the stream flag in sync.
                    try:
                        adc_cal_settle_time = message.get('adc_cal_settle_time', 2.0)
                        firmware_lib.set_cal_freeze(self.r, self.config, False)
                        self.stream_flags[FLAG_CAL_FREEZE].clear()
                        await asyncio.sleep(adc_cal_settle_time)
                        firmware_lib.set_cal_freeze(self.r, self.config, True)
                        self.stream_flags[FLAG_CAL_FREEZE].set()
                        await self.send_response(writer, {'status': 'success'})
                    except Exception as e:
                        await self.send_response(writer, {'status': 'error', 'message': str(e)})

                elif request == 'cancel':
                    if self.sweep_task:
                        self.sweep_task.cancel()
                        self.sweep_task = None
                        self.sweep_progress=0.0
                        self.sweep_state = {'state': 'cancelled', 'message': 'Sweep cancelled'}
                    for task in self.tasks:
                        task.cancel()
                    self.tasks = []
                    await self.send_response(writer, {'status': 'success'})

                else:
                    await self.send_response(writer, {'status': 'error', 'message': f'Invalid request {request}'})
                
                self.stream_flags[FLAG_SERVER_REQUEST].clear()
                await asyncio.sleep(0)
                

        except asyncio.IncompleteReadError:
            print(f"request client disconnected unexpectedly: {addr} (IncompleteReadError)")
        except firmware_lib.FpgaWriteError as e:
            # A register write to the FPGA failed (e.g. the katcp link to
            # tcpborphserver dropped mid-write). Clear any in-progress tone
            # set-flags so streaming state is not left wedged, and return a
            # clean, typed error reply describing the real failure rather than
            # letting the masked UnicodeDecodeError surface. ``fatal`` lets the
            # caller (e.g. the power sweep) stop instead of silently degrading.
            for flag in (FLAG_SET_FREQS, FLAG_SET_AMPS, FLAG_SET_PHASES,
                         FLAG_SERVER_REQUEST):
                self.stream_flags[flag].clear()
            fatal = isinstance(e, firmware_lib.DeviceDisconnected)
            print(f"FPGA write failure handling request client {addr}: {e}")
            print(traceback.format_exc())
            await self.send_response(writer, {
                'status': 'error',
                'message': str(e),
                'error_type': type(e).__name__,
                'fatal': fatal,
            })
        except Exception as e:
            self.stream_flags[FLAG_SERVER_REQUEST].clear()
            print(f"Error handling request client {addr}: {e}")
            print(traceback.format_exc())
            await self.send_response(writer, {'status': 'error', 'message': f'Error handling request: {e}'})
        finally:
            print(f"request client disconnected: {addr}")
            if writer in self.request_clients:
                self.request_clients.remove(writer)
            writer.close()
            await writer.wait_closed()

    def _size_send_buffer(self, sock):
        """
        Pin the socket send buffer instead of letting the kernel autotune it up
        from its 16 KiB default -- only two frames at 1000 tones.

        A frame producer must finish inside one accumulation period, so it
        cannot wait out the autotuning ramp: ``drain()`` blocks until the buffer
        grows and the accumulations missed meanwhile appear as a burst of
        startup gaps at fixed sample positions whose size grows with rate
        (measured on ``get_samples``: none at 600 Hz, 23 samples at 1 kHz, 366
        at 2 kHz, always around samples 25/43/46-82). The continuous stream does
        not show them because its socket is long-lived and has already grown.

        Capped at ``net.core.wmem_max`` by the kernel unless SO_SNDBUFFORCE is
        used, so a request for more silently lands lower -- that is fine, any
        pinned size beats ramping from 16 KiB.
        """
        if sock is None:            # get_extra_info returns None on a closed transport
            return
        try:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, STREAM_SEND_BUFFER_BYTES)
        except OSError as exc:
            print(f"Could not set send buffer: {exc}")

    def stream_keepalive(self, sock, after_idle_sec=1, interval_sec=3, max_fails=5):
        """
        Enable TCP keepalive on the open socket ``sock``.
        If the connection is idle for after_idle_sec seconds, start sending keepalive packets every interval_sec seconds.
        If max_fails keepalive packets are sent with no response, the connection is considered dead.
        If the connection is dead, the next operation on the socket will raise an exception, the socket will be closed, and the client will be disconnected (removed from the list of clients).
        """
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_KEEPIDLE, after_idle_sec)
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_KEEPINTVL, interval_sec)
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_KEEPCNT, max_fails)


    # -- the stream loop in its own process (stream_process.py) ----------------
    # None unless firmware.stream_process / SOUK_STREAM_PROCESS is on. Everything
    # the frame loop reads from this server goes through the two properties
    # below and the _PublishedEvent flags, so no call site needs to know.
    stream_process = None

    @property
    def active_tone_indices(self):
        """Accumulator channels the frames carry, in user tone order."""
        return self._active_tone_indices

    @active_tone_indices.setter
    def active_tone_indices(self, value):
        self._active_tone_indices = value
        if self.stream_process is not None:
            self.stream_process.publish_tones(value)

    @property
    def fw_modulation_state(self):
        """The fw engine's get_info payload (carries ``applied_revision``)."""
        return self._fw_modulation_state

    @fw_modulation_state.setter
    def fw_modulation_state(self, value):
        self._fw_modulation_state = value
        self._publish_stream_state()

    def _publish_stream_state(self):
        """Hand the stream process the mode, the flags and the fw revision."""
        sp = self.stream_process
        if sp is None:
            return
        flags = 0
        for i, flag in enumerate(getattr(self, 'stream_flags', ())):
            if flag.is_set():
                flags |= 1 << i
        state = getattr(self, '_fw_modulation_state', None)
        cfg = getattr(self, 'fw_modulation_cfg', None)
        fw = getattr(self, 'e_fw_modulation_enabled', None)
        on = getattr(self, 'e_stream_enabled', None)
        sp.publish(streaming=bool(on is not None and on.is_set()),
                   fw=bool(fw is not None and fw.is_set()),
                   flags=flags,
                   fw_rev=int(state['applied_revision']) if state else 0,
                   fw_n_settle=int(cfg.get('n_settle', 0)) if cfg else 0,
                   fw_buffer_revs=self._fw_buffer_revisions())

    def _fw_buffer_revisions(self):
        """The revision each ping-pong LO buffer holds, ``(buffer 0, buffer 1)``.

        Frames are tagged with the revision of the buffer their accumulation
        used (``prepare_frame``'s ``buffer_revisions``), so a seamless update is
        tagged from the accumulation its flip lands on. After an arm both
        buffers hold the applied revision.
        """
        held = getattr(self, '_fw_buffer_revision_held', None)
        if held is not None:
            return tuple(held)
        state = getattr(self, '_fw_modulation_state', None)
        rev = int(state['applied_revision']) if state else 0
        return (rev, rev)

    def _stream_running(self):
        """Streaming is enabled and a frame loop is alive to do it."""
        if not self.e_stream_enabled.is_set():
            return False
        if self.stream_process is not None:
            return self.stream_process.alive()
        return self.stream_task is not None and not self.stream_task.done()

    def _pause_stream_process(self, strict=True):
        """Before anything that can reprogram the FPGA or its clocks: returns once
        the stream process has stopped reading (unclocked fabric hangs the
        board). It resumes when _create_firmware_interfaces finds the fabric
        healthy again. Raises if it does not confirm, unless not ``strict``."""
        if self.stream_process is None:
            return
        try:
            self.stream_process.pause()
        except RuntimeError as e:
            if strict:
                raise
            _server_log(str(e), source='clock')

    async def _start_stream_process(self):
        """Start the stream loop in its own process (async_main, when wanted)."""
        from souk_readout_tools.server import stream_process as sp_mod
        fw_cfg = self.config.get('firmware', {}) if self.config else {}
        sp = sp_mod.StreamProcess({
            'fw_config_file': fw_cfg.get('fw_config_file'),
            'pipeline_id': fw_cfg.get('pipeline_id', 0),
            'address': self.server_address, 'port': self.stream_server_port,
            'zdma': bool(fw_cfg.get('zdma')),
            'zdma_udmabuf': fw_cfg.get('zdma_udmabuf', 'udmabuf0'),
            'zdma_channel': int(fw_cfg.get('zdma_channel', 0))})
        # The stream process claims the DMA channel and its landing buffer; this
        # process reads (sweeps, get_samples) through the CPU mapping instead.
        firmware_lib.ZDMA_ENABLED = False
        sp.snapshot_frame = lambda: tone_tracking.pack_typed_frame(
            tone_tracking.FRAME_TYPE_SNAPSHOT, self._tone_update_snapshot())
        # The stream process gets SOUK_STREAM_CPUS, or else this server's own
        # CPUs as the unit gave them; this server then moves to the workers
        # BEFORE spawning, so multiprocessing's helper process lands there too.
        sp.settings['cpus'] = sorted(_cpus_from_env('SOUK_STREAM_CPUS')
                                     or os.sched_getaffinity(0))
        self.stream_process = sp
        if _cpus_from_env('SOUK_WORKER_CPUS'):
            self._isolate_frame_thread()
        else:
            _server_log('stream process without SOUK_WORKER_CPUS: it shares a core '
                        'with this server, which will preempt it', source='network')
        self._publish_stream_state()
        sp.publish_tones(self.active_tone_indices)
        sp.start(paused=not getattr(self, '_fabric_ok', False))
        atexit.register(sp.stop)

    def _set_streaming(self, on):
        """Start/stop the frame producer, keeping ``e_stream_stopped`` in step.

        A stream client handler waits on both a subscribe line and
        ``e_stream_stopped``, so it never wakes on a timer while frames flow.
        """
        (self.e_stream_enabled.set if on else self.e_stream_enabled.clear)()
        (self.e_stream_stopped.clear if on else self.e_stream_stopped.set)()
        if getattr(self, 'stream_process', None) is not None:
            return                  # the stream process manages its own collector
        # Garbage collection while frames flow: a collection runs inside the
        # frame loop and, at 2400 Hz, ~130 us of slack per period is not enough
        # to absorb it. Freeze what is already alive and stop collecting; the
        # frame path itself allocates no cycles, and a full collection runs when
        # the stream stops. Under test for the 4 s loss comb (doc/v712-notes.md).
        if on:
            gc.freeze()
            gc.disable()
        else:
            gc.enable()
            gc.collect()

    async def handle_stream_client(self, reader, writer):
        """
        Handle a new stream client connection.
        Data streams will be sent to all connected stream clients.
        Simply keep the stream alive by sending zero length frames every second.
        Clients should receive that the length is zero and not try to unpack the frame.

        Typed-frame opt-in: a client may send one JSON line (e.g.
        ``{"subscribe": ["tone_updates"]}\\n``) at any time after connecting to
        receive typed frames (SNAPSHOT immediately, then TONE_UPDATE on every
        modulation revision change) interleaved with the data stream. Typed
        frames put a nonzero type code in the top byte of the 4-byte length
        prefix (data frames are far below 16 MB, so that byte is always 0x00
        for them). Clients that send nothing get a byte-identical legacy
        stream. See doc/tone_tracking.md.
        """
        addr = writer.get_extra_info('peername')
        print(f"Stream client connected: {addr}")
        sock = writer.get_extra_info('socket')
        self.stream_keepalive(sock) # Enable TCP keepalive so we can detect when the client disconnects
        self._size_send_buffer(sock)
        writer.addr = addr
        writer.typed_updates = False
        self.stream_clients.append(writer)

        reader_eof = False
        read_task = None
        try:
            while writer in self.stream_clients:
                try:
                    # Skip the heartbeat while the streamer is running: the data
                    # frames already prove liveness, and this loop's wake costs
                    # the streamer an accumulation (see STREAM_KEEPALIVE_IDLE_S).
                    streaming = self.e_stream_enabled.is_set()
                    if not streaming:
                        writer.write(b'\x00\x00\x00\x00')
                        await writer.drain()
                    if reader_eof:
                        await asyncio.sleep(1)
                        continue
                    # One long-lived read for the optional subscribe line
                    # (legacy clients never write), so no buffered line is lost
                    # when this loop goes round.
                    if read_task is None:
                        read_task = asyncio.ensure_future(reader.readline())
                    if streaming:
                        # No timer while frames flow: every wake here costs the
                        # frame producer an accumulation (at 2400 Hz nearly all
                        # of the 120 wakes an hour did). Wake on a subscribe
                        # line, or when the stream stops and the heartbeat is
                        # due again.
                        stopped = asyncio.ensure_future(self.e_stream_stopped.wait())
                        try:
                            done, _ = await asyncio.wait(
                                {read_task, stopped}, return_when=asyncio.FIRST_COMPLETED)
                        finally:
                            stopped.cancel()
                        if read_task not in done:
                            continue
                    else:
                        try:
                            await asyncio.wait_for(asyncio.shield(read_task),
                                                   timeout=STREAM_KEEPALIVE_IDLE_S)
                        except asyncio.TimeoutError:
                            continue
                    line = read_task.result()
                    read_task = None
                    if not line:
                        reader_eof = True
                        continue
                    self._handle_stream_subscribe(writer, line)
                except ConnectionError as exc:
                    # A client going away mid-stream is routine -- a capture
                    # script stopping, a Ctrl-C, a dropped link. Catch the whole
                    # ConnectionError family, not ConnectionResetError alone:
                    # a failed write raises BrokenPipeError, and asyncio
                    # delivers it through whichever await is pending (usually
                    # the readline above), so it used to escape into
                    # client_connected_cb and be logged as an unhandled
                    # exception with a full traceback.
                    print(f"Stream client disconnected: {addr} "
                          f"({type(exc).__name__})")
                    break
        finally:
            # Must happen on every exit path. When the BrokenPipeError escaped,
            # the writer was left in stream_clients and the streamer kept
            # writing to a dead socket.
            if read_task is not None:
                read_task.cancel()
            if writer in self.stream_clients:
                self.stream_clients.remove(writer)

    def _handle_stream_subscribe(self, writer, line):
        """Parse a stream client's JSON subscribe line and mark the writer.

        On a valid subscription the writer is flagged update-capable and a
        SNAPSHOT typed frame (current revision, modulation table, tracking
        status) is sent immediately so late joiners synchronise without a
        request-port round trip. Malformed lines are logged and ignored.
        """
        try:
            message = json.loads(line.decode())
        except Exception:
            print(f"stream client {getattr(writer, 'addr', '?')} sent an "
                  "unparseable line; ignoring")
            return
        wants = message.get('subscribe')
        if isinstance(wants, list):
            subscribed = 'tone_updates' in wants
        else:
            subscribed = bool(wants)
        if subscribed and not writer.typed_updates:
            writer.typed_updates = True
            print(f"stream client {getattr(writer, 'addr', '?')} subscribed "
                  "to typed tone-update frames")
            try:
                writer.write(tone_tracking.pack_typed_frame(
                    tone_tracking.FRAME_TYPE_SNAPSHOT,
                    self._tone_update_snapshot()))
            except Exception as e:
                print(f"Error sending SNAPSHOT frame: {e}")

    @staticmethod
    def _stream_modulation_state(state, engine, revision=None):
        """Self-contained modulation metadata for one tagged stream revision.

        Keep per-tone offsets and RX readout correction; a centre-only delta
        cannot decode an offset change or correct raw I/Q at the new centre.
        Omit the accumulating revision history from every typed announcement.
        """
        if state is None:
            return None
        snapshot = {key: copy.deepcopy(value) for key, value in state.items()
                    if key != 'revision_history'}
        snapshot['engine'] = engine
        if revision is not None:
            snapshot['applied_revision'] = int(revision)
        return snapshot

    def _time_anchor(self):
        """Server clock + accumulation count + accumulator TT, read together, for
        the typed frames: a recording can then place its samples in time even when
        the TT was never loaded (``firmware_lib.read_time_anchor``). None if the
        firmware cannot be read."""
        if getattr(self, 'r_fast', None) is None or getattr(self, '_clock_fault', None):
            return None
        try:
            anchor = firmware_lib.read_time_anchor(self.r_fast)
        except Exception:
            return None
        # The modulation revision applied now (either engine), so two anchors
        # around a capture show whether a commit landed inside it.
        for state in (getattr(self, '_fw_modulation_state', None),
                      getattr(self, 'modulation_state', None)):
            if isinstance(state, dict) and state.get('applied_revision') is not None:
                anchor['modulation_revision'] = int(state['applied_revision'])
                break
        return anchor

    def _tone_update_snapshot(self):
        """Build the SNAPSHOT payload sent to a newly subscribed client.

        Reports whichever modulation engine is active (fw and sw are
        mutually exclusive), matching ``get_info('modulation')``'s
        resolution order.
        """
        payload = {'type': 'SNAPSHOT', 'ts': time.time(),
                   'time_anchor': self._time_anchor()}
        fw_on = self.e_fw_modulation_enabled.is_set()
        sw_on = self.e_modulation_enabled.is_set()
        if (fw_on or (self.fw_modulation_cfg is not None and not sw_on)) \
                and self.fw_modulation_state is not None:
            engine, state, cfg = 'fw', self.fw_modulation_state, \
                self.fw_modulation_cfg
            offsets = cfg.get('slot_offsets')
            enabled = fw_on
            num_points = state.get('n_slots')
            samples_per_point = cfg.get('n_dwell')
        elif self.modulation_state is not None and \
                self.modulation_cfg is not None:
            engine, state, cfg = 'sw', self.modulation_state, \
                self.modulation_cfg
            offsets = cfg.get('offsets')
            enabled = sw_on
            num_points = state.get('num_points')
            samples_per_point = state.get('samples_per_point')
        else:
            payload['revision'] = 0
            payload['modulation'] = None
            payload['modulation_state'] = None
            payload['tracking'] = (self.tracking.status() if self.tracking
                                   else {'enabled': False})
            return payload

        center = np.asarray(cfg['center'], dtype=float)
        mod_indices = [int(i) for i in state.get('mod_indices', [])]
        payload['revision'] = int(state.get('applied_revision', 0))
        payload['modulation'] = {
            'enabled': enabled,
            'engine': engine,
            'num_points': num_points,
            'samples_per_point': samples_per_point,
            'n_settle': state.get('n_settle'),
            'mod_indices': mod_indices,
            'centers_hz': {str(i): float(center[i]) for i in mod_indices
                           if i < len(center)},
            'offsets_hz': np.asarray(offsets, dtype=float).tolist(),
        }
        payload['modulation_state'] = self._stream_modulation_state(
            state, engine, payload['revision'])
        payload['tracking'] = (self.tracking.status() if self.tracking
                               else {'enabled': False})
        return payload

    def _write_typed_update_frame(self, frame_bytes):
        """Send one typed frame to every update-subscribed stream client.

        Unsubscribed (legacy) clients never receive typed frames, so their
        byte stream is unchanged. With a stream process, that process owns the
        clients and this hands the frame over.
        """
        if self.stream_process is not None:
            self.stream_process.send_typed(frame_bytes)
            return
        for client in list(self.stream_clients):
            if not getattr(client, 'typed_updates', False):
                continue
            try:
                client.write(frame_bytes)
            except Exception as e:
                print(f"Error sending typed frame to client: {e}")
                self.stream_clients.remove(client)

    def _announce_tone_update(self, op, cmd=None, previous_center=None):
        """Emit a TONE_UPDATE typed frame for a modulation revision change.

        Called from :meth:`_apply_pending_modulation_command` -- the single
        place revisions land -- so **every** revision change is announced
        regardless of origin (client command or tracking). ``kind`` is
        ``'lo'`` for the seamless in-place update path (LO/mixer words only)
        and ``'bin'`` for FFT-bin / channel-map changes (enable/recenter),
        which disturb the stream briefly (``expected_transient_cycles``).
        """
        try:
            if self.stream_process is None and not any(
                    getattr(c, 'typed_updates', False) for c in self.stream_clients):
                return
            payload = {'type': 'TONE_UPDATE', 'ts': time.time(), 'op': op,
                       'time_anchor': self._time_anchor()}
            if cmd is not None:
                cfg = cmd['cfg']
                state = cmd['state']
                center = np.asarray(cfg['center'], dtype=float)
                mod_indices = [int(i) for i in cfg['mod_indices']]
                kind = 'lo' if op == 'update' else 'bin'
                changed = mod_indices
                if previous_center is not None and \
                        len(previous_center) == len(center):
                    previous_center = np.asarray(previous_center, dtype=float)
                    changed = [i for i in mod_indices
                               if center[i] != previous_center[i]]
                payload.update({
                    'revision': int(cmd['revision']),
                    'kind': kind,
                    'engine': cmd.get('engine', 'sw'),
                    'modulation_state': self._stream_modulation_state(
                        state, cmd.get('engine', 'sw'), cmd['revision']),
                    'source': cmd.get('source', 'client'),
                    'mod_indices': mod_indices,
                    'centers_hz': {str(i): float(center[i]) for i in changed},
                    'warnings': list(state.get('warnings', [])),
                })
                if kind == 'bin':
                    # Bin/map re-arms disturb the stream briefly; consumers
                    # should mask about one modulation cycle after the
                    # revision edge (plus the usual settling flags).
                    payload['expected_transient_cycles'] = 1
                if 'announce' in cmd:
                    payload.update(cmd['announce'])
            if cmd is None:
                payload['modulation_state'] = None
            self._write_typed_update_frame(tone_tracking.pack_typed_frame(
                tone_tracking.FRAME_TYPE_TONE_UPDATE, payload))
        except Exception as e:
            print(f"Error announcing tone update: {e}")
            print(traceback.format_exc())


    async def send_response(self, writer, response):
        """
        Send a response to a client in JSON format.
        """
        try:
            response_data = json.dumps(response).encode()
            response_len = struct.pack('>I', len(response_data))
            writer.write(response_len + response_data)
            await writer.drain()
        except Exception as e:
            print(f"Error sending response: {response} \n {e}")
            print(traceback.format_exc())
    
    def _tone_plan(self):
        return firmware_lib.get_configured_tone_plan(self.config)

    def _tone_defaults(self):
        return self.config.setdefault('firmware', {}).setdefault('defaults', {})

    def _tone_value_fallback(self, n_values, key, default_value):
        """Return cached/configured per-tone values, else the live hardware ones.

        Hardware is only read when neither the cache nor the config holds
        ``n_values`` values.  That happens after a config push without a comb:
        the push resets the cache but leaves the board's tones in place, and
        falling straight to ``default_value`` there made the next frequency
        write zero every phase (a coherent comb, DAC crest ~18) and reset the
        amplitudes to 1.0.  ``default_value`` is only used when the board has a
        different number of tones too, i.e. for a genuinely new comb.
        """
        if self._tone_state_cache is not None:
            cached = self._tone_state_cache.get(key)
            if cached is not None and len(cached) == n_values:
                return np.asarray(cached, dtype=float).copy()

        plan = self._tone_plan()
        values = plan.get(key)
        if values is not None and len(values) == n_values:
            return np.asarray(values, dtype=float).copy()

        getter = {'amplitudes': firmware_lib.get_tone_amplitudes,
                  'phases': firmware_lib.get_tone_phases}.get(key)
        if getter is not None:
            try:
                live = np.asarray(getter(self.r, self.r_fast, self.config), dtype=float)
                if len(live) == n_values:
                    return live
            except Exception as e:
                _server_log(f'could not read live tone {key}, using {default_value}: {e}',
                            source='tones')

        return np.full(n_values, default_value, dtype=float)

    def _set_tone_state_cache(self, frequencies, amplitudes=None, phases=None,
                              metadata=None):
        """
        Remember the user-order tone state last applied by request-level code.

        Fast modulation preparation must not depend on slow KATCP reads of the
        current maps/control buffer.  Most server requests already know the comb
        they are applying, so keep that as the authoritative request-side state.
        """
        freqs = np.asarray(frequencies, dtype=float).copy()
        n_tones = len(freqs)
        amps = (self._tone_value_fallback(n_tones, 'amplitudes', 1.0)
                if amplitudes is None else np.asarray(amplitudes, dtype=float).copy())
        phases = (self._tone_value_fallback(n_tones, 'phases', 0.0)
                  if phases is None else np.asarray(phases, dtype=float).copy())
        if len(amps) != n_tones:
            raise ValueError(
                f'amplitude cache length ({len(amps)}) must match tone count ({n_tones})')
        if len(phases) != n_tones:
            raise ValueError(
                f'phase cache length ({len(phases)}) must match tone count ({n_tones})')
        if metadata is None:
            metadata = firmware_lib.get_configured_tone_metadata(
                self.config, active_count=n_tones)
        self._tone_state_cache = {
            'frequencies': freqs,
            'amplitudes': amps,
            'phases': phases,
            'metadata': copy.deepcopy(metadata),
            'updated_unix_s': time.time(),
        }
        return freqs, amps, phases, metadata

    def _seed_tone_state_cache_from_config(self):
        """Initialise the tone cache from config defaults if they define a comb."""
        plan = self._tone_plan()
        if plan['num_tones'] > 0:
            self._set_tone_state_cache(
                plan['frequencies'], plan['amplitudes'], plan['phases'])

    @staticmethod
    def _normalise_interactive_values(values, n_values, name,
                                      default_values=None,
                                      default_value=None):
        if n_values == 0:
            return np.array([], dtype=float)
        if values is None:
            if default_values is not None and len(default_values) == n_values:
                return np.asarray(default_values, dtype=float)
            if default_value is None:
                return None
            return np.full(n_values, default_value, dtype=float)
        values = np.atleast_1d(values).astype(float)
        if len(values) == n_values:
            return values
        if len(values) == 1 and n_values > 1:
            return np.full(n_values, float(values[0]), dtype=float)
        raise ValueError(
            f'Number of {name} values ({len(values)}) must match number of '
            f'blind tones ({n_values})')

    def _live_tone_state(self, center=None, prefer_cache=False):
        """
        Return user-order frequencies/amplitudes/phases plus tone metadata.

        ``center`` is already a complete user-order comb, so using it avoids a
        slow and failure-prone KATCP read during modulation preparation.  When no
        centre is provided, prefer the server-side cache/config plan and only
        fall back to hardware reads if no request-level state exists.
        """
        if center is not None:
            freqs = np.asarray(center, dtype=float).copy()
            n_tones = len(freqs)
            metadata = firmware_lib.get_configured_tone_metadata(
                self.config, active_count=n_tones)
            amps = self._tone_value_fallback(n_tones, 'amplitudes', 1.0)
            phases = self._tone_value_fallback(n_tones, 'phases', 0.0)
            return freqs, amps, phases, metadata

        if self._tone_state_cache is not None:
            cache = self._tone_state_cache
            return (
                np.asarray(cache['frequencies'], dtype=float).copy(),
                np.asarray(cache['amplitudes'], dtype=float).copy(),
                np.asarray(cache['phases'], dtype=float).copy(),
                copy.deepcopy(cache['metadata']),
            )

        plan = self._tone_plan()
        if prefer_cache or plan['num_tones'] > 0:
            freqs = np.asarray(plan['frequencies'], dtype=float).copy()
            metadata = firmware_lib.get_configured_tone_metadata(
                self.config, active_count=len(freqs))
            amps = self._tone_value_fallback(len(freqs), 'amplitudes', 1.0)
            phases = self._tone_value_fallback(len(freqs), 'phases', 0.0)
            self._set_tone_state_cache(freqs, amps, phases, metadata)
            return freqs, amps, phases, metadata

        freqs = np.asarray(
            firmware_lib.get_tone_frequencies(self.r, self.r_fast, self.config),
            dtype=float)
        amps = np.asarray(
            firmware_lib.get_tone_amplitudes(self.r, self.r_fast, self.config),
            dtype=float)
        phases = np.asarray(
            firmware_lib.get_tone_phases(self.r, self.r_fast, self.config),
            dtype=float)
        metadata = firmware_lib.get_configured_tone_metadata(
            self.config, active_count=len(freqs))
        return self._set_tone_state_cache(freqs, amps, phases, metadata)

    def _tone_config_snapshot(self):
        defaults = self._tone_defaults()
        keys = (
            'frequencies', 'amplitudes', 'phases',
            'blind_frequencies', 'blind_amplitudes', 'blind_phases',
            'blind_spans',
        )
        return {key: copy.deepcopy(defaults.get(key, [])) for key in keys}

    def _set_tone_defaults_from_split(self, regular_freqs, regular_amps,
                                      regular_phases, blind_freqs,
                                      blind_amps=None, blind_phases=None,
                                      blind_spans=None):
        defaults = self._tone_defaults()
        defaults['frequencies'] = np.asarray(regular_freqs, dtype=float).tolist()
        defaults['amplitudes'] = np.asarray(regular_amps, dtype=float).tolist()
        defaults['phases'] = np.asarray(regular_phases, dtype=float).tolist()
        defaults['blind_frequencies'] = np.asarray(blind_freqs, dtype=float).tolist()
        defaults['blind_amplitudes'] = (
            [] if blind_amps is None else np.asarray(blind_amps, dtype=float).tolist()
        )
        defaults['blind_phases'] = (
            [] if blind_phases is None else np.asarray(blind_phases, dtype=float).tolist()
        )
        defaults['blind_spans'] = (
            [] if blind_spans is None else np.asarray(blind_spans, dtype=float).tolist()
        )

    def get_blind_tones(self, reference_plane='detector'):
        """Return the current blind-tone state and indices.

        ``reference_plane`` ('dac', 'rf_output', 'adc_input', or 'detector')
        sets the plane any reported blind-tone powers are referred to.
        """
        freqs, amps, phases, metadata = self._live_tone_state()
        blind_indices = metadata['blind_indices']
        powers = None
        if blind_indices:
            try:
                powers_all = firmware_lib.get_tone_powers(
                    self.r, self.r_fast, self.config, reference_plane=reference_plane,
                    rf_peripherals=self.rf_peripherals)
                powers = np.asarray(powers_all, dtype=float)[blind_indices].tolist()
            except Exception as e:
                print(f'Warning: could not read blind tone powers: {e}')

        plan = self._tone_plan()
        spans = plan['blind_spans']
        if len(spans) != len(blind_indices):
            spans = np.array([], dtype=float)
        blind_freqs = freqs[blind_indices].tolist() if blind_indices else []
        blind_phases = phases[blind_indices].tolist() if blind_indices else []

        return {
            'indices': blind_indices,
            'frequencies': blind_freqs,
            'frequencies_hz': blind_freqs,
            'amplitudes': amps[blind_indices].tolist() if blind_indices else [],
            'phases': blind_phases,
            'phases_rad': blind_phases,
            'spans': spans.tolist(),
            'powers_dbm': powers,
            'powers_reference_plane': reference_plane,
            'regular_indices': metadata['regular_indices'],
            'tone_types': metadata['tone_types'],
            'all_frequencies': freqs.tolist(),
            'metadata': metadata,
            'config_defaults': self._tone_config_snapshot(),
        }

    def set_blind_tones(self, frequencies, amplitudes=None, phases=None,
                        spans=None, powers_dbm=None,
                        reference_plane='detector',
                        optimise_dynamic_range=False,
                        rx_policy='protect',
                        autosync=False, mrst=False):
        """Append blind tones to the active comb and apply to firmware.

        ``frequencies`` are the blind-tone frequencies (Hz); ``amplitudes``,
        ``phases``, ``spans`` and ``powers_dbm`` are optional per-tone arrays
        (server defaults used when omitted).  ``reference_plane`` is the plane
        ``powers_dbm`` is given at, ``optimise_dynamic_range`` re-optimises DAC
        utilisation on apply, and ``rx_policy`` is the RX-path policy (as in the
        client's ``set_tone_powers``).  Empty ``frequencies`` removes blind tones.
        """
        blind_freqs = np.atleast_1d(frequencies).astype(float)
        if len(blind_freqs) == 0:
            return self.remove_blind_tones(autosync=autosync, mrst=mrst)

        freqs, amps, current_phases, metadata = self._live_tone_state()
        regular_indices = metadata['regular_indices']
        regular_freqs = freqs[regular_indices]
        regular_amps = amps[regular_indices]
        regular_phases = current_phases[regular_indices]

        old_plan = self._tone_plan()
        old_blind_amps = old_plan['amplitudes']
        old_blind_phases = old_plan['phases']
        if (old_blind_amps is not None
                and len(old_blind_amps) == old_plan['num_tones']
                and old_plan['num_blind_tones'] == len(blind_freqs)):
            old_blind_amps = np.asarray(old_blind_amps)[old_plan['blind_indices']]
        else:
            old_blind_amps = None
        if (old_blind_phases is not None
                and len(old_blind_phases) == old_plan['num_tones']
                and old_plan['num_blind_tones'] == len(blind_freqs)):
            old_blind_phases = np.asarray(old_blind_phases)[old_plan['blind_indices']]
        else:
            old_blind_phases = None

        blind_amps = self._normalise_interactive_values(
            amplitudes, len(blind_freqs), 'amplitudes',
            default_values=old_blind_amps, default_value=1.0)
        blind_phases = self._normalise_interactive_values(
            phases, len(blind_freqs), 'phases',
            default_values=old_blind_phases, default_value=0.0)
        blind_spans = self._normalise_interactive_values(
            spans, len(blind_freqs), 'spans', default_value=None)
        if blind_spans is None:
            blind_spans = np.array([], dtype=float)

        current_regular_powers = None
        if powers_dbm is not None:
            current_powers = firmware_lib.get_tone_powers(
                self.r, self.r_fast, self.config, reference_plane=reference_plane,
                rf_peripherals=self.rf_peripherals)
            current_powers = np.asarray(current_powers, dtype=float)
            current_regular_powers = current_powers[regular_indices]

        self._set_tone_defaults_from_split(
            regular_freqs, regular_amps, regular_phases,
            blind_freqs, blind_amps=blind_amps, blind_phases=blind_phases,
            blind_spans=blind_spans)

        combined_freqs = np.concatenate([regular_freqs, blind_freqs])
        combined_amps = np.concatenate([regular_amps, blind_amps])
        combined_phases = np.concatenate([regular_phases, blind_phases])
        tone_settings = firmware_lib.set_tone_frequencies_fast(
            self.r, self.r_fast, self.config, combined_freqs,
            tone_amplitudes=combined_amps, tone_phases=combined_phases,
            autosync=autosync, mrst=mrst)
        self._set_tone_state_cache(tone_settings['tone_frequencies'], combined_amps, combined_phases)
        self._invalidate_modulation('blind tones changed')
        self._set_active_tone_indices_from_settings(tone_settings)

        if powers_dbm is not None:
            blind_powers = self._normalise_interactive_values(
                powers_dbm, len(blind_freqs), 'powers_dbm')
            target_powers = np.concatenate([
                current_regular_powers, blind_powers])
            firmware_lib.set_tone_powers(
                self.r, self.r_fast, self.config, target_powers,
                reference_plane=reference_plane,
                optimise_dynamic_range=optimise_dynamic_range,
                rf_peripherals=self.rf_peripherals,
                rx_policy=rx_policy,
                autosync=autosync, mrst=mrst)
            # Capture the amplitude result after calibrated power setting.
            final_amps = firmware_lib.get_tone_amplitudes(self.r, self.r_fast, self.config)
            defaults = self._tone_defaults()
            defaults['amplitudes'] = np.asarray(
                final_amps[:len(regular_freqs)], dtype=float).tolist()
            defaults['blind_amplitudes'] = np.asarray(
                final_amps[len(regular_freqs):], dtype=float).tolist()
            self._set_tone_state_cache(combined_freqs, final_amps, combined_phases)

        return self.get_blind_tones(reference_plane=reference_plane)

    def remove_blind_tones(self, autosync=False, mrst=False):
        freqs, amps, phases, metadata = self._live_tone_state()
        regular_indices = metadata['regular_indices']
        regular_freqs = freqs[regular_indices]
        regular_amps = amps[regular_indices]
        regular_phases = phases[regular_indices]
        self._set_tone_defaults_from_split(
            regular_freqs, regular_amps, regular_phases,
            [], blind_amps=[], blind_phases=[], blind_spans=[])
        if len(regular_freqs) > 0:
            tone_settings = firmware_lib.set_tone_frequencies_fast(
                self.r, self.r_fast, self.config, regular_freqs,
                tone_amplitudes=regular_amps,
                tone_phases=regular_phases,
                autosync=autosync, mrst=mrst)
            self._set_tone_state_cache(tone_settings['tone_frequencies'], regular_amps, regular_phases)
        else:
            tone_settings = firmware_lib.set_tone_frequencies_fast(
                self.r, self.r_fast, self.config, [],
                tone_amplitudes=[], tone_phases=[], autosync=autosync, mrst=mrst)
            self._set_tone_state_cache([], [], [])
        self._invalidate_modulation('blind tones removed')
        self._set_active_tone_indices_from_settings(tone_settings)
        return self.get_blind_tones()

    def _expand_frequencies_for_blind(self, frequencies):
        """Append configured blind centers when a user supplies regular tones."""
        freqs = np.atleast_1d(frequencies).astype(float)
        plan = self._tone_plan()
        n_regular = plan['num_regular_tones']
        n_blind = plan['num_blind_tones']
        if n_blind == 0:
            return freqs.tolist()
        if len(freqs) == n_regular:
            return np.concatenate([freqs, plan['blind_frequencies']]).tolist()
        if len(freqs) == n_regular + n_blind:
            freqs = freqs.copy()
            freqs[plan['blind_indices']] = plan['blind_frequencies']
            return freqs.tolist()
        return freqs.tolist()

    def _expand_values_for_blind(self, values, getter, getter_kwargs=None,
                                 plan_values_key=None, default_value=None):
        """Append blind per-tone values when only regular values are supplied."""
        vals = np.atleast_1d(values).astype(float)
        plan = self._tone_plan()
        n_regular = plan['num_regular_tones']
        n_blind = plan['num_blind_tones']
        total = n_regular + n_blind
        if n_blind == 0 or len(vals) != n_regular or len(vals) == total:
            return vals.tolist()

        getter_kwargs = getter_kwargs or {}
        blind_values = None
        try:
            current = np.atleast_1d(getter(self.r, self.r_fast, self.config, **getter_kwargs))
            if len(current) == total:
                blind_values = current[plan['blind_indices']]
        except Exception as e:
            print(f'Warning: could not read current blind tone values: {e}')

        if blind_values is None and plan_values_key is not None:
            plan_values = plan.get(plan_values_key)
            if plan_values is not None and len(plan_values) == total:
                blind_values = np.asarray(plan_values)[plan['blind_indices']]

        if blind_values is None:
            if default_value is None:
                return vals.tolist()
            blind_values = np.full(n_blind, default_value, dtype=float)

        return np.concatenate([vals, blind_values]).tolist()

    def _expand_sweep_request_for_blind(self, centers, spans):
        """Append configured blind sweep centers/spans to regular tone sweeps."""
        centers = np.atleast_1d(centers).astype(float)
        spans = np.atleast_1d(spans).astype(float)
        plan = self._tone_plan()
        n_regular = plan['num_regular_tones']
        n_blind = plan['num_blind_tones']
        total = n_regular + n_blind

        if n_blind == 0:
            if len(spans) == 1:
                spans = np.full(len(centers), spans[0])
            return centers, spans

        if len(centers) not in (n_regular, total):
            if len(spans) == 1:
                spans = np.full(len(centers), spans[0])
            return centers, spans

        if len(spans) == 1:
            spans = np.full(len(centers), spans[0])

        if len(centers) == n_regular:
            blind_spans = plan['blind_spans']
            if len(blind_spans) != n_blind:
                fallback_span = float(np.median(spans)) if len(spans) else 0.0
                blind_spans = np.full(n_blind, fallback_span, dtype=float)
            centers = np.concatenate([centers, plan['blind_frequencies']])
            spans = np.concatenate([spans, blind_spans])
        else:
            centers = centers.copy()
            centers[plan['blind_indices']] = plan['blind_frequencies']
            if len(spans) != total:
                spans = np.full(total, float(np.median(spans)), dtype=float)

        return centers, spans

    def update_active_tone_indices(self):
        """
        Refresh active_tone_indices from the firmware.

        Called after tone frequencies are set so that prepare_frame sends
        only active tones in user order.
        """
        try:
            details = firmware_lib.get_tone_frequencies(
                self.r, self.r_fast, self.config, detailed_output=True)[1]
            self.active_tone_indices = np.asarray(
                details['rx']['tone_indices'])
        except Exception as e:
            print(f"Warning: could not update active tone indices: {e}")
            self.active_tone_indices = None

    def _set_active_tone_indices_from_settings(self, tone_settings):
        """Refresh active_tone_indices from a fast-prepared settings bundle."""
        if isinstance(tone_settings, dict) and 'tone_indices' in tone_settings:
            self.active_tone_indices = np.asarray(tone_settings['tone_indices'])
            return True
        return False

    def prepare_frame(self, fast_read_params, mod_point=0, settling=False, revision=0,
                      fw_modulation=False, fw_n_settle=0,
                      sw_buf_point_map=None, sw_n_settle=0, buffer_revisions=None):
        """
        Prepare a frame for sending to a client.

        Reads accumulated data at the active tone indices (user order)
        so that clients receive only active tones without needing to
        reindex.

        ``fast_read_params`` is the precomputed fast-read parameter bundle
        (firmware addresses/sizes) used to read the accumulator efficiently.

        Both software and firmware-slot frequency modulation pack the
        otherwise-unused ``flag5`` word (``frame[-5]``) with a per-sample
        modulation tag when ``mod_point > 0``:
        bits 0..15 = active modulation point (1..N; 0 = modulation off),
        bit 16 = settling/transient marker, bits 17..31 = config revision.
        Both engines tag from the accumulator ``buffer_id`` register (read on the
        devmem fast path, same call as the IQ): firmware-slot uses the live LO
        slot; software modulation passes ``sw_buf_point_map`` (the scheduler's
        ping-pong-buffer -> point map) and the live buffer identifies the point.
        Because v7.11 latches a buffer switch on the accumulation edge, this
        read-back is the true point of the accumulation just read (one behind the
        scheduler's *commanded* flip), which removes the one-sample tag/data lag.
        The two schemes share the one tag word and so are mutually exclusive.
        Decode it as **unsigned** on the client. When not modulating the word
        keeps its legacy ``stream_flags[5]`` boolean meaning.

        ``buffer_revisions`` (firmware-slot only): the revision each ping-pong
        LO buffer holds; the frame is tagged with its buffer's instead of
        ``revision``.
        """
        num_headers = 10
        t_enter = time.perf_counter()
        tone_indices = self.active_tone_indices     # a property: read it once

        # The stream loop may read an accumulation that landed while it was
        # busy (firmware_lib.acc_due_s) -- but not across a retune
        # or a new modulation revision: the first frame after one of those
        # must still be an accumulation made after it.
        if fast_read_params is not None and fast_read_params.get('catch_up'):
            key = fast_read_params.get('catch_up_key')
            if key is None or key[0] is not tone_indices or key[1] != revision:
                fast_read_params['acc_last_read'] = None
                fast_read_params['catch_up_key'] = (tone_indices, revision)

        read_tag = fw_modulation or (sw_buf_point_map is not None)
        if read_tag:
            cnt,data,err,tt,buf_id,slot_id = firmware_lib.read_accumulated_data_fast(
                fast_read_params, tone_indices=tone_indices, get_buf_id=True)
            if fw_modulation:
                tag_index = int(slot_id)                        # live LO slot
                n_settle = int(fw_n_settle)
                if buffer_revisions is not None:
                    # The revision of the LO buffer this accumulation used
                    # (see _fw_buffer_revisions), not the one published last.
                    revision = int(buffer_revisions[int(buf_id) & 1])
            else:
                tag_index = sw_buf_point_map.get(int(buf_id))   # live ping-pong buffer -> point
                n_settle = int(sw_n_settle)
            if tag_index is None:
                mod_point = 0
                settling = False
            else:
                # Report the point (1-based) in the shared tag field.
                mod_point = int(tag_index) + 1
                # Flag the leading n_settle accumulations after each switch, edge-
                # detected from the tag change so it self-corrects across dropped
                # samples. (The PSB 8-tap filter smears each switch over ~8
                # pre-accumulation spectra -- << 1 accumulation at acc_len~1000 --
                # so n_settle counts accumulations and is normally 0 or 1, not 8.)
                if tag_index != self._mod_dwell_tag:
                    self._mod_dwell_tag = tag_index
                    self._mod_dwell_pos = 0
                else:
                    self._mod_dwell_pos += 1
                settling = self._mod_dwell_pos < n_settle
        else:
            cnt,data,err,tt = firmware_lib.read_accumulated_data_fast(
                fast_read_params, tone_indices=tone_indices)
        t_read = time.perf_counter()

        n_data = len(data)
        # The frame is the '<i4' I/Q words followed by ten header words, which
        # are all unsigned 32-bit (counters, halves of the 64-bit telescope
        # time, the packed modulation tag, flags) and are packed as such --
        # casting them into int32 is refused by NumPy 2 once acc_cnt passes
        # 2**31. Header word k from the end is frame[-k]:
        #   -10 server request, -9 set freqs, -8 set amps, -7 set phases,
        #   -6 cal freeze, -5 flag5 / modulation tag, -4 tt msb, -3 tt lsb,
        #   -2 acc_cnt, -1 packet error.
        # One join copies the words straight out of the read buffer (``data``
        # is a view of it on the usual contiguous comb). Filling a cached numpy
        # frame instead -- copy in, ten scalar stores, tobytes, prepend the
        # prefix -- cost ~4x as much. The length prefix is cached per tone count.
        if self._frame_cache is None or self._frame_cache[0] != n_data:
            self._frame_cache = (n_data, struct.pack('>I', (n_data + num_headers) * 4))
        data_len = self._frame_cache[1]
        flags = self.stream_flags
        if mod_point > 0:
            flag5 = (int(mod_point) & 0xFFFF) | (int(bool(settling)) << 16) | ((int(revision) & 0x7FFF) << 17)
            # keep FLAG_SET_FREQS high during the transient window for older consumers
            set_freqs = flags[FLAG_SET_FREQS].is_set() or bool(settling)
        else:
            flag5 = flags[5].is_set()
            set_freqs = flags[FLAG_SET_FREQS].is_set()
        header = _FRAME_HEADER.pack(
            flags[FLAG_SERVER_REQUEST].is_set(), set_freqs,
            flags[FLAG_SET_AMPS].is_set(), flags[FLAG_SET_PHASES].is_set(),
            flags[FLAG_CAL_FREEZE].is_set(), flag5,
            (tt >> 32) & 0xFFFFFFFF, tt & 0xFFFFFFFF,
            cnt & 0xFFFFFFFF,                   # free-running, wraps at 2**32
            bool(err))

        # A fresh bytes per frame: burst mode retains the payload without
        # copying, so a shared output buffer would alias frames already queued.
        payload = b''.join((data_len, data, header))

        # Tone tracking averages each accumulation here, where `data` is still
        # hot from the read. Handing raw frames to a consumer on another core
        # instead costs BOTH pipelines dearly: the four A53s share a 1 MB L2,
        # and streaming the frames through it evicts what the stream loops
        # need (doc/v712-notes.md, "What tracking actually costs").
        if self.tracking is not None and self.tracking.enabled:
            self.tracking.tap(data, mod_point, settling, revision)

        # Loop timing: where this frame's time went, and whether accumulations
        # were missed since the last one. 'outside' is everything between the
        # previous frame and this call -- sending, yielding, other event-loop work.
        t_exit = time.perf_counter()
        t_seen = (fast_read_params or {}).get('t_acc_seen', t_enter)
        last = self._loop_timing_last
        if last is None:
            outside, missed = 0.0, 0
        else:
            outside, missed = t_enter - last[0], (int(cnt) - last[1] - 1) & 0xFFFFFFFF
        self.loop_timing[self._loop_timing_n % len(self.loop_timing)] = (
            t_seen - t_enter, t_read - t_seen, t_exit - t_read, outside, missed, int(err))
        if missed or err:
            self._record_loss()
        self._loop_timing_n += 1
        self._loop_timing_last = (t_exit, int(cnt))

        return payload,cnt,err
    

    async def get_samples(self, writer, num_samples, burst=False, sparse_read=None, warmup=None):
        """
        Get a fixed number of samples over the request channel.

        Plain mode (modulation disarmed) is unchanged: a short warm-up to avoid
        initial latency, then ``num_samples`` untagged frames. Modulated mode
        (``e_modulation_enabled`` set) drives the **same shared stepping engine**
        as :meth:`stream_data`, so the returned frames carry the per-sample
        modulation tag exactly as a continuous stream would.

        Parameters
        ----------
        writer : asyncio.StreamWriter
            Request-channel writer the framed samples are sent to.
        num_samples : int
            Number of accumulator samples to return.
        burst : bool, optional
            Single-burst transfer. Incompatible with modulation (rejected).
        sparse_read : bool or None, optional
            ``None`` (default) lets the reader decide whether to read only the
            active channels or the whole accumulator, whichever is cheaper.
            ``False`` forces the full-buffer read, ``True`` forces the partial
            one. Only worth setting to diagnose a suspected read problem.
        warmup : int or None, optional
            Accumulations read and discarded before the first returned sample
            (above 100 Hz, not in burst mode). ``None`` keeps the default of 50.
        """
        try:
            self._reset_loop_timing()
            pending_op = None
            if self._pending_modulation is not None:
                pending_op = self._pending_modulation.get('op')
            modulating = (
                self.e_modulation_enabled.is_set()
                and (self.modulation_params is not None
                     or pending_op in ('enable', 'update', 'recenter'))
            )
            fw_modulating = self.e_fw_modulation_enabled.is_set()

            if (modulating or fw_modulating) and self.e_stream_enabled.is_set():
                t0 = time.time()
                while self.e_stream_enabled.is_set():
                    if time.time() - t0 > 2.0:
                        raise ValueError('continuous streaming is active; disable_stream before a '
                                         'modulated get_samples capture')
                    await asyncio.sleep(0.01)

            if modulating and self._modulation_owner == 'stream':
                t0 = time.time()
                while self._modulation_owner == 'stream':
                    if time.time() - t0 > 2.0:
                        raise TimeoutError(
                            'timed out waiting for continuous modulation stream to stop')
                    await asyncio.sleep(0.01)

            if (self._pending_modulation is not None
                    and self._pending_modulation.get('op') in ('disable', 'rest')):
                self._apply_pending_modulation_command()
            elif (self.e_modulation_enabled.is_set()
                    and self._pending_modulation is not None
                    and self._pending_modulation.get('op') in ('enable', 'update', 'recenter')):
                # A finite capture is a frame producer, so it must apply a
                # pending arm/update before deciding whether to emit tagged
                # modulation frames.
                self._apply_pending_modulation_command()

            modulating = self.e_modulation_enabled.is_set() and self.modulation_params is not None
            if modulating:
                # Single hardware-write owner: refuse to step while the continuous
                # streamer is running, and refuse burst (it cannot interleave steps).
                if burst:
                    raise ValueError('burst=True is not supported while modulation is armed')
                self._modulation_owner = 'samples'

            fast_read_params = firmware_lib.get_fast_read_params(self.r_fast)
            fast_read_params['sparse_read'] = sparse_read
            # Read an accumulation that landed while this loop was held up rather
            # than wait past it (firmware_lib.acc_due_s), as the stream loop does.
            # The first read is still a fresh one: these params are new per call.
            # Not for the sw engine: its scheduler reads the accumulations one by one.
            fast_read_params['catch_up'] = not modulating
            rate = firmware_lib.get_sample_rate(self.r_fast)

            if modulating:
                # This coroutine owns the hardware now: apply any queued command,
                # then (re-)arm so buffers/maps are in a known state, poised at point 1.
                self._apply_pending_modulation_command()
                sched = self.modulation_sched
                if sched is None:
                    raise ValueError('modulation armed but no scheduler available')
                sched.arm()

                # Warm-up: prime the comb/pipeline by stepping whole cycles and
                # discarding their frames. Every frame is tagged from the firmware
                # buffer_id (see prepare_frame), so the returned stream is labelled
                # by the point each accumulation truly came from -- the first
                # returned sample carries the last warm-up point (v7.11 switches on
                # the accumulation edge), which group_cycles drops as an incomplete
                # leading cycle. Rounded up to whole cycles.
                if rate > 100:
                    cycle = max(1, sched.N * sched.samples_per_point)
                    warm_cycles = max(1, (50 + cycle - 1) // cycle)
                    for _ in range(warm_cycles):
                        for _v in range(sched.N):
                            for _s in range(sched.samples_per_point):
                                self.prepare_frame(
                                    fast_read_params, sw_buf_point_map=sched._buf_holds,
                                    sw_n_settle=sched.n_settle, revision=sched.revision)
                                sched.after_sample()
                            sched.advance()

                # Capture: step through points; the tag comes from the buffer the
                # accumulator actually used (prepare_frame). The buffer_id read-back
                # lags the commanded flip by one accumulation, so the stream begins
                # mid-cycle -- hold off emitting until the first sample that STARTS a
                # point-1 run (mod_dwell_tag index 0, position 0), so the returned
                # stream's sample 0 is point 1 of a clean cycle and every returned
                # cycle is uniform. Bounded so a pathological stream never spins.
                emitted = 0
                aligned = False
                skip_budget = 2 * sched.N * sched.samples_per_point + 2
                while emitted < num_samples:
                    for s in range(sched.samples_per_point):
                        if emitted >= num_samples:
                            break
                        payload, cnt, err = self.prepare_frame(
                            fast_read_params, sw_buf_point_map=sched._buf_holds,
                            sw_n_settle=sched.n_settle, revision=sched.revision)
                        if not aligned:
                            if (self._mod_dwell_tag == 0 and self._mod_dwell_pos == 0) \
                                    or skip_budget <= 0:
                                aligned = True
                            else:
                                skip_budget -= 1
                                sched.after_sample()
                                continue
                        writer.write(payload)
                        sched.after_sample()
                        emitted += 1
                    if emitted < num_samples:
                        # No advance after the final dwell: it would queue a
                        # preload nothing will ever service.
                        sched.advance()
                    await asyncio.sleep(0)
                await writer.drain()
            elif fw_modulating:
                # Firmware-slot capture: the firmware is already switching the
                # slots, so we just read num_samples accumulations and tag each
                # with its live slot. Warm up a little to skip initial latency.
                if burst:
                    raise ValueError(
                        'burst=True is not supported while firmware-slot modulation is enabled')
                rev = (self.fw_modulation_state['applied_revision']
                       if self.fw_modulation_state else 0)
                n_settle = int(self.fw_modulation_cfg.get('n_settle', 0)) if self.fw_modulation_cfg else 0
                n_slots = int(self.fw_modulation_state['n_slots']) if self.fw_modulation_state else 1
                if rate > 100:
                    for _ in range(50 if warmup is None else int(warmup)):
                        self.prepare_frame(fast_read_params, fw_modulation=True,
                                           revision=rev, fw_n_settle=n_settle)
                # Align: begin emitting at the first accumulation that STARTS a
                # slot-0 dwell (point 1), so sample 0 is the first point of a cycle.
                emitted = 0
                skip_budget = 2 * n_slots * max(1, n_settle + 1) + 2 * n_slots + 2
                aligned = False
                while emitted < num_samples:
                    payload, cnt, err = self.prepare_frame(
                        fast_read_params, fw_modulation=True, revision=rev, fw_n_settle=n_settle,
                        buffer_revisions=self._fw_buffer_revisions())
                    if not aligned:
                        if (self._mod_dwell_tag == 0 and self._mod_dwell_pos == 0) \
                                or skip_budget <= 0:
                            aligned = True
                        else:
                            skip_budget -= 1
                            continue
                    writer.write(payload)
                    if self._yield_due(len(payload)):
                        await writer.drain()
                    emitted += 1
                await writer.drain()
            else:
                # Plain path (unchanged): warm up a bit to avoid initial delays.
                if (rate > 100) and not burst:
                    for j in range(50 if warmup is None else int(warmup)):
                        payload, cnt, err = self.prepare_frame(fast_read_params)
                        continue
                for _ in range(num_samples):
                    payload, cnt, err = self.prepare_frame(fast_read_params)
                    writer.write(payload)
                    if self._yield_due(len(payload)):
                        await writer.drain()
                await writer.drain()
        except asyncio.CancelledError:
            pass
        except Exception as e:
            print(f"Error getting samples: {e}")
            print(traceback.format_exc())
        finally:
            if self._modulation_owner == 'samples':
                self._modulation_owner = None
            self.tasks.remove(asyncio.current_task())
            writer.close()
            await writer.wait_closed()

    async def get_accumulator_snapshots(self, writer, tone_index, num_snapshots):
        """
        Acquire num_snapshots pre-accumulation snapshots for a single tone
        using the standard CASPER snapshot API and stream them to the client.

        This is slower than the manual devmem path but keeps the snapshot
        control/read sequence inside the firmware library implementation.
        """
        try:
            details = firmware_lib.get_tone_frequencies(
                self.r, self.r_fast, self.config, detailed_output=True)[1]
            firmware_indices = details['rx']['tone_indices']
            if tone_index >= len(firmware_indices):
                raise ValueError(f'Tone index {tone_index} out of range '
                                 f'(only {len(firmware_indices)} tones active)')

            fw_chan = firmware_indices[tone_index]
            acc = self.r.accumulators[0]
            acc.set_snapshot_chan(fw_chan)

            for _ in range(num_snapshots):
                data = np.asarray(acc.get_new_snapshot(), dtype=np.complex128)
                data_bytes = data.tobytes()
                data_len = struct.pack('>I', len(data_bytes))
                writer.write(data_len + data_bytes)
                await writer.drain()
        except asyncio.CancelledError:
            pass
        except Exception as e:
            print(f"Error getting accumulator snapshots: {e}")
            print(traceback.format_exc())
        finally:
            self.tasks.remove(asyncio.current_task())
            writer.close()
            await writer.wait_closed()

    async def batch_accumulator_snapshots(self, writer, tone_indices, num_snapshots):
        """
        Acquire num_snapshots pre-accumulation snapshots for multiple tones
        and stream to client.

        Resolves tone-to-firmware-channel mapping once, then iterates over
        tones and snapshots using the fast devmem path.

        Wire format: for each tone, num_snapshots frames of (4-byte big-endian
        length prefix + raw complex128 data).
        """
        try:
            details = firmware_lib.get_tone_frequencies(self.r, self.r_fast, self.config, detailed_output=True)[1]
            firmware_indices = details['rx']['tone_indices']

            for tone_index in tone_indices:
                if tone_index >= len(firmware_indices):
                    raise ValueError(f'Tone index {tone_index} out of range '
                                     f'(only {len(firmware_indices)} tones active)')
                fw_chan = firmware_indices[tone_index]
                for _ in range(num_snapshots):
                    data = np.asarray(firmware_lib._read_accumulator_snapshot_fast(self.r_fast, fw_chan), dtype=np.complex128)
                    data_bytes = data.tobytes()
                    data_len = struct.pack('>I', len(data_bytes))
                    writer.write(data_len + data_bytes)
                    await writer.drain()
        except asyncio.CancelledError:
            pass
        except Exception as e:
            print(f"Error getting batch accumulator snapshots: {e}")
            print(traceback.format_exc())
        finally:
            self.tasks.remove(asyncio.current_task())
            writer.close()
            await writer.wait_closed()

    async def batch_adc_snapshots(self, writer, num_snapshots):
        """
        Acquire num_snapshots raw ADC snapshots via the fast devmem path and
        stream them to the client.

        Wire format: per snapshot, one frame of (8-byte big-endian timestamp +
        4-byte big-endian data length + raw complex128 ADC samples). The
        timestamp is the v7.11 telescope time of the snapshot's first sample
        (FPGA ticks since UNIX epoch).
        """
        try:
            for _ in range(num_snapshots):
                snap, tt = firmware_lib.get_adc_snapshot_fast(self.r_fast, with_tt=True)
                data_bytes = snap.tobytes()
                writer.write(struct.pack('>QI', tt & 0xFFFFFFFFFFFFFFFF, len(data_bytes)) + data_bytes)
                await writer.drain()
        except asyncio.CancelledError:
            pass
        except Exception as e:
            print(f"Error getting batch ADC snapshots: {e}")
            print(traceback.format_exc())
        finally:
            self.tasks.remove(asyncio.current_task())
            writer.close()
            await writer.wait_closed()

    async def batch_dac_snapshots(self, writer, num_snapshots):
        """
        Acquire num_snapshots raw DAC snapshots via the fast devmem path and
        stream them to the client.

        Wire format: per snapshot, one frame of (8-byte big-endian timestamp +
        4-byte big-endian dac0 length + 4-byte big-endian dac1 length + raw
        complex128 dac0 samples + raw complex128 dac1 samples). The timestamp is
        the v7.11 telescope time of the snapshot's first sample (FPGA ticks
        since UNIX epoch).
        """
        try:
            for _ in range(num_snapshots):
                dac0, dac1, tt = firmware_lib.get_dac_snapshot_fast(self.r_fast, with_tt=True)
                b0 = dac0.tobytes()
                b1 = dac1.tobytes()
                writer.write(struct.pack('>QII', tt & 0xFFFFFFFFFFFFFFFF, len(b0), len(b1)) + b0 + b1)
                await writer.drain()
        except asyncio.CancelledError:
            pass
        except Exception as e:
            print(f"Error getting batch DAC snapshots: {e}")
            print(traceback.format_exc())
        finally:
            self.tasks.remove(asyncio.current_task())
            writer.close()
            await writer.wait_closed()

    def _prepare_modulation(self, center, offsets, mod_indices,
                            samples_per_point, n_settle, armed=None,
                            autosync=False, setup_sync=True, mrst=False, setup_mrst=False,
                            compensate_rx_ticks=0, buffer_reuse_delay_accs=3,
                            compensate_filterbank=None):
        """
        Build a modulation bundle + observability state from a centre comb and
        per-point probe offsets. Pure computation (hardware *reads* only, no
        writes) so it is safe to run in a thread executor off the streaming hot
        path.

        Parameters
        ----------
        center : array-like or None
            Per-tone centre RF frequencies (Hz), user-facing order. ``None``
            uses the current live comb.
        offsets : array-like
            Probe offsets (Hz): shape ``(n_points,)`` (broadcast across the
            modulated tones) or ``(n_points, len(mod_indices))`` (per tone).
        mod_indices : array-like or None
            User-facing indices of tones to modulate. ``None`` = all regular
            (resonator) tones. Including a blind tone raises ``ValueError``.
        samples_per_point : int
            Dwell: accumulations emitted per point per cycle.
        n_settle : int
            Number of leading samples per point flagged as settling.
        armed : dict or None
            Existing armed bins/maps to reuse for a live update (ride the same
            fixed maps). ``None`` arms fresh bins from ``center``.
        autosync : bool, optional
            Whether modulation buffer flips should pulse firmware sync.
        setup_sync : bool, optional
            Whether to pulse one firmware sync when arming fresh channel maps /
            buffers before per-point stepping starts.
        mrst : bool, optional
            Whether the per-step (``autosync``) sync also pulses master-reset.
        setup_mrst : bool, optional
            Whether the arm-time (``setup_sync``) sync also pulses master-reset.

        Returns
        -------
        (bundle, state, cfg) : tuple of dict
            ``bundle`` from :func:`firmware_lib.prepare_modulation_settings_fast`;
            ``state`` the ``get_info('modulation')`` payload (static parts);
            ``cfg`` the resolved configuration (center/offsets/mod_indices/dwell).
        """
        freqs, amps, phases, metadata = self._live_tone_state(center=center)
        n_tones = len(freqs)
        regular = list(metadata.get('regular_indices', list(range(n_tones))))
        blind = set(int(b) for b in metadata.get('blind_indices', []))

        center = np.asarray(freqs if center is None else center, dtype=float)
        if len(center) != n_tones:
            raise ValueError(f'center length ({len(center)}) must match active tone count ({n_tones})')

        # mod_indices default to the resonator tones; blind tones must never modulate.
        if mod_indices is None:
            mod_indices = [int(i) for i in regular]
        else:
            mod_indices = [int(i) for i in np.atleast_1d(mod_indices)]
            bad = sorted(i for i in mod_indices if i in blind)
            if bad:
                raise ValueError(
                    f'cannot modulate blind tones (indices {bad}); blind tones must stay fixed')

        # Expand offsets to full per-tone columns (0 for tones we do not modulate).
        # A 1D array of length n_points means "one offset per point, broadcast
        # across the modulated tones" -> reshape to (n_points, 1) (NOT (1, n_points)).
        offsets = np.asarray(offsets, dtype=float)
        if offsets.ndim == 1:
            offsets = offsets[:, None]
        center, offsets, grid_hz = self._snap_modulation_comb(center, offsets)
        num_points = offsets.shape[0]
        point_offsets = np.zeros((num_points, n_tones), dtype=float)
        if offsets.shape[1] == 1:
            point_offsets[:, mod_indices] = offsets            # one offset per point, all modulated tones
        elif offsets.shape[1] == len(mod_indices):
            point_offsets[:, mod_indices] = offsets            # per-tone offsets
        else:
            raise ValueError(
                f'offsets has {offsets.shape[1]} columns; expected 1 or '
                f'len(mod_indices)={len(mod_indices)}')

        bundle = firmware_lib.prepare_modulation_settings_fast(
            self.r_fast, self.config, center, point_offsets,
            tone_amplitudes=amps, tone_phases=phases, armed=armed,
            compensate_rx_ticks=compensate_rx_ticks,
            compensate_filterbank=compensate_filterbank,
            group_delay_s=self._filterbank_group_delay(center))

        cfg = {'center': center, 'offsets': offsets, 'mod_indices': mod_indices,
               'grid_hz': grid_hz,
               'samples_per_point': int(samples_per_point), 'n_settle': int(n_settle),
               'autosync': bool(autosync), 'setup_sync': bool(setup_sync),
               'mrst': bool(mrst), 'setup_mrst': bool(setup_mrst),
               'compensate_rx_ticks': int(compensate_rx_ticks),
               'buffer_reuse_delay_accs': int(buffer_reuse_delay_accs),
               'compensate_filterbank': compensate_filterbank}
        state = self._build_modulation_state(bundle, cfg)
        return bundle, state, cfg

    def _resnap_comb_to_acc_grid(self):
        """
        Re-apply the parked comb after acc_len, and so the tone grid, changed.

        Leaves the tones alone when snapping is off, when no comb is known, or
        while modulation runs (its comb is re-snapped when next armed).
        """
        if self._tone_state_cache is None or not firmware_lib.snap_tones_enabled(self.config):
            return
        if self.e_modulation_enabled.is_set() or self.e_fw_modulation_enabled.is_set():
            _server_log('warning: acc_len changed while modulating; the comb stays on the '
                        'old tone grid until modulation is re-armed', source='tones')
            return
        freqs, amps, phases, metadata = self._live_tone_state()
        if len(freqs) == 0:
            return
        # No wait for an accumulation: the acc_len change can stall the
        # accumulator until the master-reset sync that follows this, and the
        # wait never returned (krm4-mcr, 1024 -> 1000, 2026-11-02).
        tone_settings = firmware_lib.set_tone_frequencies_fast(
            self.r, self.r_fast, self.config, freqs,
            tone_amplitudes=amps, tone_phases=phases, wait=False)
        self._set_tone_state_cache(tone_settings['tone_frequencies'], amps, phases, metadata)
        self._set_active_tone_indices_from_settings(tone_settings)

    def _snap_modulation_comb(self, center, offsets):
        """
        Put a modulation comb on the accumulation-rate tone grid, as the tone
        preparers do for a parked comb (doc/tone_frequency_snapping.md).

        The centres are snapped and the offsets rounded to whole grid steps, so
        every point/slot comb repeats every accumulation. A non-zero offset is
        never rounded to zero: it keeps one step, with a warning, so a probe
        cannot silently vanish. The returned values are what the modulation cfg
        stores, so demodulation, tracking and the tone cache all see the
        frequencies actually written. Returns ``(center, offsets, grid_hz)``;
        ``grid_hz`` is None when snapping is off (the tracker then moves freely).
        """
        if not firmware_lib.snap_tones_enabled(self.config):
            return center, offsets, None
        grid_hz = firmware_lib.acc_grid_hz(self.r_fast)
        if not grid_hz:
            return center, offsets, None
        center = firmware_lib.snap_to_acc_grid(self.r_fast, self.config, center, grid_hz=grid_hz)
        steps = np.round(offsets / grid_hz)
        raised = (steps == 0) & (offsets != 0)
        if raised.any():
            steps[raised] = np.sign(offsets[raised])
            _server_log(f'warning: {int(raised.sum())} modulation offset(s) under half the '
                        f'{grid_hz:.2f} Hz tone grid were raised to one grid step',
                        source='modulation')
        return center, steps * grid_hz, grid_hz

    def _filterbank_group_delay(self, tone_frequencies_hz):
        """
        Per-tone group delay for the filterbank compensation phase term.

        Resolved from the ``filterbank_group_delay_override_ns`` testing knob
        when present, else the standard path-delay calibration
        (``rf_frontend.path_group_delay_ns``: scalar or calibration file in
        the server's calibrations directory). A broken/missing calibration
        file degrades to amplitude-only compensation with a warning rather
        than blocking modulation.
        """
        try:
            return firmware_lib.resolve_filterbank_group_delay(
                self.config, tone_frequencies_hz,
                cal_dir=self.user_calibrations_dir)
        except Exception as e:
            _server_log('warning: could not resolve path group delay for '
                        f'filterbank compensation ({e}); using amplitude-only '
                        'compensation', source='modulation')
            return 0.0

    def _build_modulation_state(self, bundle, cfg):
        """
        Assemble the ``get_info('modulation')`` payload (sw engine) from a prepared
        ``bundle`` and resolved ``cfg``. Per-tone entries are in user-facing
        order (matching the stream's I/Q columns); ``firmware_index`` is an
        annotation only. ``enabled`` / revision fields are filled by the frame
        producer when the command is actually applied.

        Parameters
        ----------
        bundle : dict
            Output of :func:`firmware_lib.prepare_modulation_settings_fast`.
        cfg : dict
            Resolved config
            (center/offsets/mod_indices/samples_per_point/n_settle/autosync/setup_sync).
        """
        mod_indices = cfg['mod_indices']
        occupancy = bundle['occupancy']
        drift = bundle['drift_bins']
        center = np.asarray(cfg['center'], dtype=float)
        n_tones = int(bundle['num_tones'])
        num_points = int(bundle['num_points'])

        # Annotate the internal firmware/VACC index for reference (never used as
        # API). The modulation bundle already owns these indices; do not perform
        # a slow live chanmap read while preparing request-side observability.
        firmware_idx = bundle['tone_indices']

        # Full per-tone offset matrix for reporting.
        off = np.atleast_2d(np.asarray(cfg['offsets'], dtype=float))
        point_offsets = np.zeros((num_points, n_tones), dtype=float)
        point_offsets[:, mod_indices] = off if off.shape[1] != 1 else off

        readout_corr = bundle.get('compensation', {}).get('readout_gain_correction')
        tones = []
        for i in range(n_tones):
            tone = {
                'index': i,
                'firmware_index': int(firmware_idx[i]) if i < len(firmware_idx) else None,
                'center_hz': float(center[i]),
                'armed_fft_bin': int(bundle['armed_tx_bins'][i]),
                'offsets_hz': point_offsets[:, i].tolist(),
                'drift_bins': drift[:, i].tolist(),
                'occupancy': [str(o) for o in occupancy[:, i]],
            }
            if readout_corr is not None:
                # Software readout flattening (RX scale word inert in fabric):
                # per-point linear factors applied by modulation.group_cycles.
                tone['readout_correction'] = readout_corr[:, i].tolist()
            tones.append(tone)
        beyond = sorted({i for i in range(n_tones) if 'beyond' in set(occupancy[:, i])})
        beyond_half = sorted({
            i for i in range(n_tones)
            if {'second', 'beyond'} & set(occupancy[:, i])
        })
        warnings_list = self._modulation_warning_messages(beyond_half, beyond)
        tx_clip_db = float(bundle.get('compensation', {}).get('tx_clip_db', 0.0))
        if tx_clip_db > 0.01:
            warnings_list.append(
                'filterbank compensation: the drive-restoring TX boost clipped '
                f'at full scale (up to {tx_clip_db:.2f} dB short); lower the '
                'base tone amplitudes (~1 dB headroom covers offsets to the '
                '1 dB rolloff point)')

        try:
            sample_rate = float(firmware_lib.get_sample_rate(self.r_fast))
        except Exception:
            sample_rate = float('nan')
        cycle_rate = sample_rate / (num_points * cfg['samples_per_point']) if num_points else float('nan')

        return {
            'enabled': False,
            'desired_revision': 0,
            'applied_revision': 0,
            'revision_history': {},
            'num_points': num_points,
            'samples_per_point': int(cfg['samples_per_point']),
            'n_settle': int(cfg['n_settle']),
            'buffer_reuse_delay_accs': int(cfg.get('buffer_reuse_delay_accs', 3)),
            'autosync': bool(cfg.get('autosync', False)),
            'mrst': bool(cfg.get('mrst', False)),
            'mod_indices': list(mod_indices),
            'sample_rate_hz': sample_rate,
            'cycle_rate_hz': cycle_rate,
            'needs_recenter': bool(bundle['needs_recenter']),
            'any_beyond_half_bin': bool(beyond_half),
            'tones_beyond_half_bin': beyond_half,
            'tones_beyond_coverage': beyond,
            'warnings': warnings_list,
            'tones': tones,
        }

    @staticmethod
    def _modulation_warning_messages(tones_beyond_half_bin, tones_beyond_coverage=None):
        tones_beyond_half_bin = [int(i) for i in (tones_beyond_half_bin or [])]
        tones_beyond_coverage = [int(i) for i in (tones_beyond_coverage or [])]
        if not tones_beyond_half_bin:
            return []
        msg = (
            'modulation point(s) for tone(s) '
            f'{tones_beyond_half_bin} are more than half an FFT bin from their '
            'armed bin; channel maps remain fixed, so those points ride the '
            'overlapping channel response (occupancy "second").'
        )
        if tones_beyond_coverage:
            msg += (
                ' Tone(s) '
                f'{tones_beyond_coverage} are more than one FFT bin away and '
                'will wrap to the other end of the bin unless you use '
                'recenter_modulation() or smaller offsets.'
            )
        return [msg]

    def _next_modulation_revision(self, cfg):
        """
        Bump and return the modulation configuration revision, recording the
        config in the revision history (used to reconstruct which centre/offsets
        applied to frames offline).

        ``cfg`` is the resolved configuration dict being applied.
        """
        self._modulation_revision = (self._modulation_revision + 1) & 0x7FFF
        rev = self._modulation_revision
        self._modulation_revision_history[rev] = {
            'center': np.asarray(cfg['center'], dtype=float).tolist(),
            'offsets': np.asarray(cfg['offsets'], dtype=float).tolist(),
            'mod_indices': list(cfg['mod_indices']),
            'buffer_reuse_delay_accs': int(cfg.get('buffer_reuse_delay_accs', 3)),
            'autosync': bool(cfg.get('autosync', False)),
            'mrst': bool(cfg.get('mrst', False)),
            'ts': time.time(),
        }
        return rev

    def _next_modulation_command_epoch(self):
        """Bump the request epoch used to discard stale prepared commands."""
        self._modulation_command_epoch += 1
        return self._modulation_command_epoch

    def _check_modulation_command_epoch(self, epoch):
        if epoch != self._modulation_command_epoch:
            raise RuntimeError('modulation command superseded by a newer request')

    async def _update_modulation_to_inflection(self, engine=None):
        """Take one server-side correction step toward the operating point,
        with the tracker's detuning estimator (Mobius by default)."""
        state = self._info_modulation()
        if not state.get('enabled'):
            raise ValueError('modulation must be enabled for an automatic update')
        actual_engine = state.get('engine')
        if engine is not None and engine != actual_engine:
            raise ValueError(f'active modulation engine is {actual_engine!r}, '
                             f'not {engine!r}')
        if not self.e_stream_enabled.is_set():
            raise ValueError('a live stream is required for an automatic update')
        cfg = (self.fw_modulation_cfg if actual_engine == 'fw'
               else self.modulation_cfg)
        indices = [int(t) for t in cfg['mod_indices']]
        if not indices or int(state.get('num_points', 0)) < 3:
            raise ValueError('automatic update needs at least three modulation '
                             'points on selected tones')
        from souk_readout_tools.resonator import detuning_from_derivatives
        calibrations, source, rx_gain = await self.to_thread(
            self._tracking_calibrations, indices)

        temporary = self.tracking is None
        if temporary:
            params = dict(self.TRACKING_DEFAULTS)
            params.update(poll_interval_s=0.75, iq_average_s=0.75,
                          dry_run=True, lo_auto_commit=False,
                          bin_auto_commit=False)
            params['linewidth_hz'] = [
                (calibrations[t].fr / calibrations[t].Ql if t in calibrations
                 else float('nan')) for t in indices]
            runtime = tone_tracking.TrackingRuntime(
                self, params, calibrations, calibration_source=source,
                rx_gain=rx_gain)
            runtime.start()
            self.tracking = runtime
        else:
            runtime = self.tracking
            if runtime.engine != actual_engine:
                raise ValueError('tracking is running on a different modulation engine')
            if (runtime.num_points != int(state['num_points'])
                    or runtime.mod_indices != indices):
                raise ValueError('tracking modulation layout is stale; re-enable '
                                 'tracking after changing points or tone selection')
            # A centre update can change RX flattening even if the offsets
            # stay fixed. Refresh the estimator's metadata from applied state.
            runtime.offsets = runtime._full_offsets(cfg)
            runtime.readout_correction = (
                tone_tracking.modulation.readout_correction_factors(
                    {'modulation': state}, runtime.n_tones))
        try:
            runtime.phase_calibrations = calibrations
            runtime.last_phase_estimate = None
            runtime.phase_estimate_requested = True
            deadline = time.monotonic() + max(
                8.0, 2.5 * float(runtime.params['poll_interval_s']))
            while runtime.last_phase_estimate is None:
                if time.monotonic() >= deadline:
                    raise TimeoutError('no complete live I/Q window reached the '
                                       'server estimator; no update was applied')
                await asyncio.sleep(0.1)
            phase = runtime.last_phase_estimate
            if 'error' in phase:
                raise RuntimeError('calibrated phase estimate failed: '
                                   + phase['error'])
            revision = int(state.get('applied_revision', 0))
            if phase['revision'] != revision or int(
                    self._info_modulation().get('applied_revision', -1)) != revision:
                raise RuntimeError('modulation changed during the estimate; '
                                   'no update was applied')
            centers = phase['centers']
            corrections = {}
            shifts = {}
            skipped = {}
            for j, tone in enumerate(phase['indices']):
                cal = calibrations[tone]
                lw = float(cal.fr / cal.Ql)
                slope = float(phase['slope'][j])
                curvature = float(phase['curvature'][j])
                if not (np.isfinite(lw) and lw > 0 and np.isfinite(slope)
                        and np.isfinite(curvature)):
                    skipped[tone] = 'invalid fitted linewidth or phase derivative'
                    continue
                if abs(centers[tone] - cal.fr) > 5 * lw:
                    skipped[tone] = 'centre is over five fitted linewidths from calibration'
                    continue
                # The tracker's own unlock rule: the slope against the fit's
                # on-resonance 4 / linewidth.
                if abs(slope) < runtime.params.get('unlock_slope_ratio', 0.25) * 4.0 / lw:
                    skipped[tone] = 'phase slope is too weak for a reliable correction'
                    continue
                # Resonance minus centre: move the centre that way.
                if runtime.detuning_estimator == 'mobius':
                    detuning = float(phase['mobius_detuning_hz'][j])
                else:
                    detuning = float(detuning_from_derivatives(slope, curvature) * lw)
                if not np.isfinite(detuning):
                    skipped[tone] = 'no finite detuning estimate'
                    continue
                shift = float(np.clip(detuning, -0.5 * lw, 0.5 * lw))
                if abs(shift) >= 0.01 * lw:
                    corrections[tone] = float(centers[tone] + shift)
                    shifts[tone] = shift
            for tone in indices:
                if tone not in calibrations:
                    skipped[tone] = 'not in the pushed calibration'
            if not corrections:
                return {'changed': False, 'phase_inflection_shifts_hz': {},
                        'skipped_tones': skipped}
            result = await self._commit_tracking_update(
                actual_engine, 'lo', corrections, {})
            if 'reclassified_to_bin' in result:
                raise ValueError('phase correction would exceed fixed-bin '
                                 'coverage; recenter modulation explicitly')
            result['changed'] = True
            result['phase_inflection_shifts_hz'] = shifts
            result['skipped_tones'] = skipped
            return result
        finally:
            runtime.phase_estimate_requested = False
            if temporary:
                runtime.stop()
                if self.tracking is runtime:
                    self.tracking = None

    # ----- FFM tone tracking (doc/tone_tracking.md) --------------------------

    TRACKING_DEFAULTS = {
        'linewidth_hz': None,             # falls back to enable_modulation's
        'threshold_linewidths': 0.05,     # deadband on the FILTERED detuning
        'confirm_windows': 3,             # consecutive windows over threshold
        'gain': 1.0,                      # new_center = center + gain*center_detuning
        'max_step_linewidths': 0.5,       # per-decision step clamp
        # An over-threshold reading must also beat this many times its own
        # scatter before anything is staged. Catches a tone -- or a whole
        # pipeline -- reading noise before the unlock tests trip.
        'min_detuning_snr': 1.0,
        'enable_mask': None,              # tones allowed corrections (None=all)
        'filter': 'boxcar',               # 'boxcar' | 'ewma'
        'filter_window': 10,              # boxcar length (cycles)
        'filter_tau_s': 1.0,              # EWMA time constant (s)
        'poll_interval_s': 5.0,           # how often the estimator runs
        # Coherent I/Q averaging, done in the stream task as each accumulation
        # is read (see tracking.TrackingRuntime.tap). 'boxcar' sums over
        # iq_average_s then resets (33.1 us/frame at 1000 tones); 'ewma' keeps
        # a running average of that memory, readable any time (51.9 us/frame).
        # frame_stride=2 halves either, for a sqrt(2) noise penalty.
        'iq_filter': 'boxcar',            # 'boxcar' | 'ewma'
        'iq_average_s': None,             # averaging length (None = poll_interval_s)
        'frame_stride': 1,                # average one accumulation in N
        'filter_blocks_per_batch': 4,     # interleaved averages, for the scatter
        # Diagnostic: compare this many tones against demodulate('accurate')
        # each window. 0 = off. It loops over tones in Python (1064 ms for
        # 1000 tones, 34 ms for 32), and that GIL hold costs accumulations.
        'estimator_compare_tones': 0,
        # Health snapshot is O(n_tones) Python (75 ms at 1000 tones), so it is
        # rebuilt only when read, or this often at most.
        'snapshot_max_age_s': 60.0,
        'dry_run': True,                  # estimate/decide/announce, no apply
        'lo_auto_commit': True,           # seamless LO-word updates
        'lo_min_commit_interval_s': 5.0,
        'bin_auto_commit': False,         # bin/map re-arms: staged, on demand
        'bin_min_commit_interval_s': 30.0,
        'commit_threshold_count': None,   # commit when >= M tones staged
        'commit_interval_s': None,        # commit every T s if staged
        # Lost-resonance (lock-health) detection: 'unlocked' when the phase
        # slope falls below this fraction of the fit's on-resonance slope
        # 4 / linewidth (0.25 is ~0.9 linewidths off), when too many cycles
        # are invalid (NaN), or when the filtered reading itself is past
        # unlock_detuning_linewidths -- the centred estimate does not
        # compress, so a large reading means far off. None disables that.
        'unlock_slope_ratio': 0.25,
        'unlock_invalid_fraction': 0.5,
        'unlock_detuning_linewidths': 1.0,
        # 'mobius' (the calibration's exact inversion: right in scale for
        # driven resonators; works unmodulated, on a zero-offset modulation;
        # leans on the fitted rotation) or 'curvature' (three-point,
        # rotation-free, needs three distinct offsets; reads ~2x on driven
        # tones, where a gain-1 loop jumps from side to side).
        'detuning_estimator': 'mobius',
        # Guard, off by default: freeze a tone whose reading changed by less
        # than 0.5x or more than 1.5x its own move after two commits running
        # (its calibration no longer describes it: it would walk or swing).
        'freeze_unresponsive': False,
    }

    async def _commit_tracking_update(self, engine, klass, corrections,
                                      staged_detunings):
        """Apply one class's staged tracking corrections on ``engine``.

        Both engines follow the same shape: prepare in the executor (pure
        computation, hardware reads only), verify the prepared bundle
        (``needs_recenter`` re-check -- a ``'lo'`` commit that turns out to
        need a bin/map change applies nothing and hands the tones back for
        reclassification), then apply.

        ``engine='fw'`` (the default modulation engine): mirrors a client
        ``update_fw_modulation`` / ``recenter_fw_modulation`` -- ``'lo'``
        loads the new slot combs into the inactive mixer ping-pong buffer
        and flips (seamless, ``_update_fw_modulation``); ``'bin'`` reloads
        fresh maps (``_apply_fw_modulation``). The firmware owns slot
        switching, so applies run in the executor like the fw client
        handlers do.

        ``engine='sw'``: exactly the client ``update_modulation`` ownership
        discipline -- epoch, prepare, epoch check, then a queued
        ``_pending_modulation`` the frame producer applies at a cycle
        boundary (``'lo'`` = seamless ``install_bundle`` swap, ``'bin'`` =
        recenter re-arm).
        """
        announce = {
            'tracking_class': klass,
            'triggering_center_detunings_linewidths': {
                str(t): staged_detunings.get(int(t)) for t in corrections},
        }
        if engine == 'fw':
            return await self._commit_fw_tracking_update(
                klass, corrections, announce)
        c = self.modulation_cfg
        if c is None or self.modulation_params is None:
            raise RuntimeError('modulation not armed')
        center = np.asarray(c['center'], dtype=float).copy()
        for tone, new_center in corrections.items():
            center[int(tone)] = float(new_center)
        armed = self.modulation_params['armed'] if klass == 'lo' else None
        epoch = self._next_modulation_command_epoch()
        bundle, state, cfg = await self.to_thread(
            self._prepare_modulation, center, c['offsets'], c['mod_indices'],
            c['samples_per_point'], c['n_settle'],
            armed=armed,
            autosync=c.get('autosync', False),
            setup_sync=c.get('setup_sync', True),
            mrst=c.get('mrst', False),
            setup_mrst=c.get('setup_mrst', False),
            compensate_rx_ticks=c.get('compensate_rx_ticks', 0),
            buffer_reuse_delay_accs=c.get('buffer_reuse_delay_accs', 3),
            compensate_filterbank=c.get('compensate_filterbank'))
        self._check_modulation_command_epoch(epoch)
        if klass == 'lo' and bundle['needs_recenter']:
            # Classification miss: this shift needs a bin/map change.
            return {'class': 'lo', 'reclassified_to_bin': corrections}
        cfg['linewidth_hz'] = c.get('linewidth_hz')
        rev = self._next_modulation_revision(cfg)
        state['enabled'] = True
        state['desired_revision'] = rev
        state['revision_history'] = dict(self._modulation_revision_history)
        op = 'update' if klass == 'lo' else 'recenter'
        self._pending_modulation = {
            'op': op, 'bundle': bundle, 'state': state, 'cfg': cfg,
            'revision': rev, 'source': 'tracking', 'announce': announce}
        return {'class': klass, 'revision': rev,
                'tones': sorted(int(t) for t in corrections)}

    async def _commit_fw_tracking_update(self, klass, corrections, announce):
        """fw-engine half of :meth:`_commit_tracking_update`."""
        c = self.fw_modulation_cfg
        if c is None or self.fw_modulation_params is None:
            raise RuntimeError('firmware-slot modulation not armed')
        center = np.asarray(c['center'], dtype=float).copy()
        for tone, new_center in corrections.items():
            center[int(tone)] = float(new_center)
        armed = self.fw_modulation_params.get('armed') if klass == 'lo' \
            else None
        t0 = time.perf_counter()
        bundle, state, cfg = await self.to_thread(
            self._prepare_fw_modulation, center, c['slot_offsets'],
            c['mod_indices'], c['n_dwell'], mode=c['mode'],
            n_settle=c['n_settle'],
            compensate_rx_ticks=c.get('compensate_rx_ticks', 0),
            armed=armed,
            compensate_filterbank=c.get('compensate_filterbank'))
        if klass == 'lo' and bundle['needs_recenter']:
            return {'class': 'lo', 'reclassified_to_bin': corrections}
        cfg['linewidth_hz'] = c.get('linewidth_hz')
        rev = self._next_fw_modulation_revision(cfg)
        previous_center = np.asarray(c['center'], dtype=float)
        t1 = time.perf_counter()
        if klass == 'lo':
            await self.to_thread(self._update_fw_modulation, bundle, cfg, rev)
        else:
            await self.to_thread(self._apply_fw_modulation, bundle, cfg)
        t2 = time.perf_counter()
        self.fw_modulation_params = bundle
        self.fw_modulation_cfg = cfg
        state['enabled'] = self.e_fw_modulation_enabled.is_set()
        state['applied_revision'] = rev
        state['revision_history'] = dict(self._fw_modulation_revision_history)
        if cfg['mode'] == 'manual' and self.fw_modulation_state is not None:
            state['slot'] = self.fw_modulation_state.get('slot', 0)
        self.fw_modulation_state = state
        self._announce_tone_update(
            'update' if klass == 'lo' else 'recenter',
            {'cfg': cfg, 'state': state, 'revision': rev, 'engine': 'fw',
             'source': 'tracking', 'announce': announce},
            previous_center)
        t3 = time.perf_counter()
        return {'class': klass, 'revision': rev,
                'tones': sorted(int(t) for t in corrections),
                'timing_ms': {'prepare': round(1e3 * (t1 - t0), 1),
                              'apply': round(1e3 * (t2 - t1), 1),
                              'announce': round(1e3 * (t3 - t2), 1)}}

    def _announce_tracking_dry_run(self, klass, corrections, controller):
        """Announce a dry-run tracking decision in-band (nothing applied)."""
        try:
            payload = {
                'type': 'TONE_UPDATE', 'ts': time.time(),
                'op': 'tracking_dry_run', 'kind': klass, 'source': 'tracking',
                'dry_run': True,
                'centers_hz': {str(t): float(v)
                               for t, v in corrections.items()},
                'triggering_center_detunings_linewidths': {
                    str(t): controller.staged_detunings.get(int(t))
                    for t in corrections},
            }
            self._write_typed_update_frame(tone_tracking.pack_typed_frame(
                tone_tracking.FRAME_TYPE_TONE_UPDATE, payload))
        except Exception as e:
            print(f"Error announcing tracking dry run: {e}")

    def _info_tracking(self):
        """Return the ``get_info('tracking')`` payload (pure read)."""
        if self.tracking is None:
            return {'enabled': False}
        return self.tracking.status()

    def _info_control_shadow(self):
        """The fast path's RAM copy of the LO control registers against the
        firmware (``firmware_lib.check_control_shadow``). Stale words mean
        something else wrote the control buffers, and the next fast write to
        those tones will undo it; ``ensure_ready`` re-reads the copy."""
        if self.r_fast is None:
            return {'available': False}
        try:
            report = firmware_lib.check_control_shadow(self.r_fast)
        except Exception as e:          # e.g. a half-built interface
            return {'available': False, 'error': str(e)}
        if report['stale']:
            _server_log(f"control-register copy is stale: {report['stale_words']} words "
                        f"differ from the firmware", source='info')
        return report

    def _record_loss(self):
        """Copy the loop-timing rows of this frame and the LOSS_RECORD_FRAMES - 1
        before it into ``loss_records``: wall-clock time, frame number, then the
        rows oldest first (NaN before the capture's first frame)."""
        ring, n = self.loop_timing, self._loop_timing_n
        k = min(LOSS_RECORD_FRAMES, n + 1)
        rec = self.loss_records[self._loss_records_n % len(self.loss_records)]
        rec[:] = np.nan
        rec[0], rec[1] = time.time(), n
        rec[2 + 6 * (LOSS_RECORD_FRAMES - k):] = ring[np.arange(n - k + 1, n + 1) % len(ring)].ravel()
        self._loss_records_n += 1

    def _reset_loop_timing(self):
        self._loop_timing_n = 0
        self._loop_timing_last = None
        self._loss_records_n = 0
        if self.stream_process is not None:
            self.stream_process.send('reset_loop_timing')

    def _info_loop_timing(self):
        """Per-frame timing of the frame producers since the current capture began.

        Components, in us (percentiles p50 / p90 / p99 / p99.9 / max):

        - ``wait``: blocking wait for the next accumulation.
        - ``read``: accumulator read plus the counter, TT and buffer-id reads.
        - ``frame``: building the payload.
        - ``outside``: time between frames outside ``prepare_frame`` -- sending,
          yielding, and any other event-loop work.
        - ``busy``: read + frame + the following ``outside``: from seeing an
          accumulation to waiting for the next. Above one period, the next
          accumulation is lost.

        ``gap_frames`` repeats the components for only the frames that arrived
        after lost accumulations, which shows where the time that cost them went.

        ``events`` lists the first 32 gaps of 4+ or torn reads and the first 8 smaller gaps, with the raw row of
        the frame before and of the frame itself, ``[wait, read, frame, outside]``
        in us then ``missed, torn``. A read lasting the whole gap on the torn frame
        means the bus held the CPU off; a huge ``missed`` means the counter
        stepped backwards.

        ``losses`` keeps every frame that followed lost accumulations or had a
        torn read (the last 256; ``losses_recorded`` counts them all), which the
        ring above loses within a minute: the board's ``wall_time``, the
        ``frame`` number, and ``rows`` for it and the 15 frames before it, laid
        out as in ``events``.
        """
        sp = self.stream_process
        # With a stream process, its frames: the ring is in the shared block.
        ring = sp.loop_timing if sp is not None else self.loop_timing
        n = sp.frames_recorded() if sp is not None else self._loop_timing_n
        size = len(ring)
        # oldest row first; after a wrap, frame numbers continue from n - size
        rows = ring[:n] if n <= size else np.roll(ring, -(n % size), axis=0)
        first_frame = max(n - size, 0)
        try:
            period_us = 1e6 / float(firmware_lib.get_sample_rate(self.r_fast))
        except Exception:
            period_us = None
        out = {'frames': int(len(rows)), 'period_us': period_us,
               'missed_accumulations': int(rows[:, 4].sum()) if len(rows) else 0,
               'frames_after_gap': int((rows[:, 4] > 0).sum()) if len(rows) else 0,
               'torn_reads': int(rows[:, 5].sum()) if len(rows) else 0}
        if sp is not None:
            out['stream_process'] = sp.status()
        # large gaps and torn reads first, so frequent 1-sample overruns cannot
        # crowd out the rare events
        if len(rows):
            big = np.flatnonzero((rows[:, 4] >= 4) | (rows[:, 5] > 0))[:32]
            small = np.flatnonzero((rows[:, 4] > 0) & (rows[:, 4] < 4) & (rows[:, 5] == 0))[:8]
            ev = np.sort(np.concatenate([big, small]))
        else:
            ev = []
        out['events'] = [{'frame': int(k) + first_frame,
                          'rows': [[round(float(1e6 * v), 1) for v in rows[j, :4]] + [int(rows[j, 4]), int(rows[j, 5])]
                                   for j in range(max(k - 1, 0), k + 1)]}
                         for k in ev]
        recs = sp.loss_records if sp is not None else self.loss_records
        n_rec = sp.losses_recorded() if sp is not None else self._loss_records_n
        recs = recs[:n_rec] if n_rec <= len(recs) else np.roll(recs, -(n_rec % len(recs)), axis=0)
        out['losses_recorded'] = int(n_rec)
        out['losses'] = [{'wall_time': float(r[0]), 'frame': int(r[1]),
                          'rows': [[round(float(1e6 * v), 1) for v in row[:4]] + [int(row[4]), int(row[5])]
                                   for row in r[2:].reshape(-1, 6) if not np.isnan(row[0])]}
                         for r in recs]
        if len(rows) < 2:
            return out

        def pct(x):
            x = 1e6 * np.asarray(x)
            return {k: float(v) for k, v in zip(('p50', 'p90', 'p99', 'p999', 'max'),
                                                (*np.percentile(x, (50, 90, 99, 99.9)), x.max()))}
        names = ('wait', 'read', 'frame', 'outside')
        for i, n in enumerate(names):
            out[n] = pct(rows[1:, i] if n == 'outside' else rows[:, i])
        busy = rows[:-1, 1] + rows[:-1, 2] + rows[1:, 3]
        out['busy'] = pct(busy)
        gap = np.flatnonzero(rows[:, 4] > 0)
        gap = gap[gap > 0]
        if gap.size:
            out['gap_frames'] = {n: pct(rows[gap, i]) for i, n in enumerate(names)}
            out['gap_frames']['busy_before'] = pct(busy[gap - 1])
        return out

    # ----- firmware-slot frequency modulation (v7.11) -----------------------
    # The slot analog of the software-modulation engine above. Software
    # modulation steps one comb across N points from software, swapping the two
    # ping-pong buffers each accumulation. Firmware-slot modulation instead loads
    # up to n_slots full combs (centre + per-slot offset) into the mixer's LO
    # slots and lets the firmware switch between them -- either automatically
    # (round-robin every dwell accumulations) or under manual software control.
    # There is no per-sample hot-loop stepping: once loaded and enabled the
    # firmware runs on its own and each accumulation is tagged with its live slot
    # (read back in prepare_frame). Reuses prepare_modulation_settings_fast, whose
    # "points" are reinterpreted as LO slots.

    def _prepare_fw_modulation(self, center, slot_offsets, mod_indices, n_dwell,
                               mode='auto', n_settle=0, compensate_rx_ticks=0,
                               armed=None, compensate_filterbank=None):
        """
        Build a firmware-slot modulation bundle + observability state. The slot
        analog of :meth:`_prepare_modulation`. Pure computation (hardware reads
        only), safe to run in a thread off the streaming hot path.

        Parameters
        ----------
        center : array-like or None
            Per-tone centre RF frequencies (Hz), user order. ``None`` = live comb.
        slot_offsets : array-like
            Per-slot probe offsets (Hz): shape ``(n_slots,)`` (broadcast across
            the modulated tones) or ``(n_slots, len(mod_indices))`` (per tone).
            ``n_slots`` must be 1..``mixer.n_slots``; slot ``i`` holds the comb at
            ``centre + slot_offsets[i]``.
        mod_indices : array-like or None
            User-facing indices of tones to modulate. ``None`` = all regular
            (resonator) tones. Including a blind tone raises ``ValueError``.
        n_dwell : int
            Accumulations per slot before the firmware advances (auto mode).
        mode : {'auto', 'manual'}
            'auto' = firmware round-robins the slots every ``n_dwell``
            accumulations; 'manual' = software selects the live slot.
        n_settle : int
            Leading accumulations after each slot switch flagged as settling
            (transient), so consumers can drop the switch edge. The PSB 8-tap
            filter smears each switch over ~8 *pre-accumulation spectra* -- far
            less than one accumulation at a typical ``acc_len`` (~1000) -- so
            ``n_settle`` (counted in accumulations) is normally 0 or 1, not ~8.
            Must be ``0 <= n_settle < n_dwell``.
        """
        if mode not in ('auto', 'manual'):
            raise ValueError(f"mode must be 'auto' or 'manual', not {mode!r}")
        n_dwell = int(n_dwell)
        n_settle = int(n_settle)
        if n_dwell < 1:
            raise ValueError('n_dwell must be >= 1')
        if not 0 <= n_settle < n_dwell:
            raise ValueError(f'n_settle must satisfy 0 <= n_settle < n_dwell ({n_dwell}), got {n_settle}')
        freqs, amps, phases, metadata = self._live_tone_state(center=center)
        n_tones = len(freqs)
        regular = list(metadata.get('regular_indices', list(range(n_tones))))
        blind = set(int(b) for b in metadata.get('blind_indices', []))

        center = np.asarray(freqs if center is None else center, dtype=float)
        if len(center) != n_tones:
            raise ValueError(f'center length ({len(center)}) must match active tone count ({n_tones})')

        if mod_indices is None:
            mod_indices = [int(i) for i in regular]
        else:
            mod_indices = [int(i) for i in np.atleast_1d(mod_indices)]
            bad = sorted(i for i in mod_indices if i in blind)
            if bad:
                raise ValueError(
                    f'cannot modulate blind tones (indices {bad}); blind tones must stay fixed')

        # Each row of slot_offsets is one LO slot; expand to full per-tone columns
        # (0 for tones we do not modulate), exactly like _prepare_modulation's
        # per-point expansion.
        slot_offsets = np.asarray(slot_offsets, dtype=float)
        if slot_offsets.ndim == 1:
            slot_offsets = slot_offsets[:, None]
        center, slot_offsets, grid_hz = self._snap_modulation_comb(center, slot_offsets)
        n_slots = slot_offsets.shape[0]
        max_slots = int(self.r_fast.mixer.n_slots)
        if not 1 <= n_slots <= max_slots:
            raise ValueError(f'need 1..{max_slots} slot-offset rows, got {n_slots}')
        # Auto mode round-robins ALL slots (the firmware has no active-slot count),
        # so every slot must be loaded or the unwritten ones emit stale combs.
        # Manual mode only visits slots you select, so fewer is fine.
        if mode == 'auto' and n_slots != max_slots:
            raise ValueError(
                f'auto mode round-robins all {max_slots} LO slots, so it needs exactly '
                f'{max_slots} offset rows (repeat a value to reuse a frequency, e.g. '
                f'[f1, f2, f3, f2]); got {n_slots}. Use mode="manual" to load fewer slots.')
        slot_point_offsets = np.zeros((n_slots, n_tones), dtype=float)
        if slot_offsets.shape[1] == 1:
            slot_point_offsets[:, mod_indices] = slot_offsets
        elif slot_offsets.shape[1] == len(mod_indices):
            slot_point_offsets[:, mod_indices] = slot_offsets
        else:
            raise ValueError(
                f'slot_offsets has {slot_offsets.shape[1]} columns; expected 1 or '
                f'len(mod_indices)={len(mod_indices)}')

        # ``armed`` (a live seamless update) reuses the existing armed bins/maps so
        # the update rides the same channel routing; ``None`` snaps fresh bins.
        bundle = firmware_lib.prepare_modulation_settings_fast(
            self.r_fast, self.config, center, slot_point_offsets,
            tone_amplitudes=amps, tone_phases=phases, armed=armed,
            compensate_rx_ticks=compensate_rx_ticks,
            compensate_filterbank=compensate_filterbank,
            group_delay_s=self._filterbank_group_delay(center))

        cfg = {'center': center, 'slot_offsets': slot_offsets, 'mod_indices': mod_indices,
               'grid_hz': grid_hz,
               'n_dwell': int(n_dwell), 'n_settle': int(n_settle), 'mode': str(mode),
               'compensate_rx_ticks': int(compensate_rx_ticks),
               'compensate_filterbank': compensate_filterbank}
        state = self._build_fw_modulation_state(bundle, cfg)
        return bundle, state, cfg

    def _build_fw_modulation_state(self, bundle, cfg):
        """
        Assemble the ``get_info('modulation')`` payload (fw engine) from a prepared
        ``bundle`` and resolved ``cfg``. Per-tone entries are in user-facing
        order (matching the stream's I/Q columns). ``enabled``/``applied_revision``
        are filled by the enable handler when the command actually lands.
        """
        mod_indices = cfg['mod_indices']
        occupancy = bundle['occupancy']
        center = np.asarray(cfg['center'], dtype=float)
        n_tones = int(bundle['num_tones'])
        n_slots = int(bundle['num_points'])
        firmware_idx = bundle['tone_indices']

        # Full per-slot, per-tone offset matrix for reporting.
        off = np.atleast_2d(np.asarray(cfg['slot_offsets'], dtype=float))
        slot_offsets = np.zeros((n_slots, n_tones), dtype=float)
        slot_offsets[:, mod_indices] = off

        readout_corr = bundle.get('compensation', {}).get('readout_gain_correction')
        tones = []
        for i in range(n_tones):
            tone = {
                'index': i,
                'firmware_index': int(firmware_idx[i]) if i < len(firmware_idx) else None,
                'center_hz': float(center[i]),
                'slot_offsets_hz': slot_offsets[:, i].tolist(),
                # 'offsets_hz' alias so this state is drop-in usable as the
                # tone_modulation_state argument of modulation.group_cycles: a
                # firmware slot is grouped exactly like a software-mod point.
                'offsets_hz': slot_offsets[:, i].tolist(),
                'occupancy': [str(o) for o in occupancy[:, i]],
            }
            if readout_corr is not None:
                # Software readout flattening (RX scale word inert in fabric):
                # per-slot linear factors applied by modulation.group_cycles.
                tone['readout_correction'] = readout_corr[:, i].tolist()
            tones.append(tone)
        beyond = sorted({i for i in range(n_tones) if 'beyond' in set(occupancy[:, i])})
        beyond_half = sorted({
            i for i in range(n_tones)
            if {'second', 'beyond'} & set(occupancy[:, i])
        })
        warnings_list = self._modulation_warning_messages(beyond_half, beyond)
        tx_clip_db = float(bundle.get('compensation', {}).get('tx_clip_db', 0.0))
        if tx_clip_db > 0.01:
            warnings_list.append(
                'filterbank compensation: the drive-restoring TX boost clipped '
                f'at full scale (up to {tx_clip_db:.2f} dB short); lower the '
                'base tone amplitudes (~1 dB headroom covers offsets to the '
                '1 dB rolloff point)')

        try:
            sample_rate = float(firmware_lib.get_sample_rate(self.r_fast))
        except Exception:
            sample_rate = float('nan')
        n_dwell = int(cfg['n_dwell'])
        # One full pass over the slots (auto mode) takes n_slots * n_dwell accs.
        cycle_rate = sample_rate / (n_slots * n_dwell) if (n_slots and n_dwell) else float('nan')

        return {
            'enabled': False,
            'mode': str(cfg['mode']),
            # Live LO slot: manual mode holds slot 0 until set_fw_modulation_slot
            # moves it; None in auto mode (the slot round-robins, so the live
            # value is read per-accumulation from the frame tag).
            'slot': 0 if cfg['mode'] == 'manual' else None,
            'applied_revision': 0,
            'n_slots': n_slots,
            'n_dwell': n_dwell,
            # Aliases mirroring the software-mod state keys so a firmware-slot
            # capture can be grouped/demodulated with the same modulation.py
            # helpers (a slot plays the role of a point; the dwell is n_dwell;
            # n_settle leading accumulations of each dwell are flagged settling).
            'num_points': n_slots,
            'samples_per_point': n_dwell,
            'n_settle': int(cfg.get('n_settle', 0)),
            'sample_rate_hz': sample_rate,
            'cycle_rate_hz': cycle_rate,
            'mod_indices': list(mod_indices),
            'needs_recenter': bool(bundle['needs_recenter']),
            'any_beyond_half_bin': bool(beyond_half),
            'tones_beyond_half_bin': beyond_half,
            'tones_beyond_coverage': beyond,
            'warnings': warnings_list,
            'tones': tones,
        }

    def _next_fw_modulation_revision(self, cfg):
        """
        Bump and return the firmware-slot modulation revision (frame[-5] bits
        17..31), recording the config in the revision history so captured frames
        can be attributed offline to the centre/slot-offsets that produced them.
        The firmware analog of :meth:`_next_modulation_revision`: an update or
        recenter mid-capture mints a new revision, and holding the map here lets a
        consumer reconstruct which slot combs applied to each tagged frame.

        ``cfg`` is the resolved configuration dict being applied.
        """
        self._fw_modulation_revision = (self._fw_modulation_revision + 1) & 0x7FFF
        rev = self._fw_modulation_revision
        self._fw_modulation_revision_history[rev] = {
            'center': np.asarray(cfg['center'], dtype=float).tolist(),
            'slot_offsets': np.asarray(cfg['slot_offsets'], dtype=float).tolist(),
            'mod_indices': list(cfg['mod_indices']),
            'n_dwell': int(cfg['n_dwell']),
            'n_settle': int(cfg['n_settle']),
            'mode': str(cfg['mode']),
            'compensate_rx_ticks': int(cfg.get('compensate_rx_ticks', 0)),
            'ts': time.time(),
        }
        return rev

    def _apply_fw_modulation(self, bundle, cfg):
        """
        Load the slot combs and (re)start switching. Performs hardware writes, so
        the caller runs it in a thread. Auto mode hands the slots to the firmware
        (dwell + round-robin + sync); manual mode selects slot 0 and leaves the
        caller to drive further switches via ``set_fw_modulation_slot``.
        """
        firmware_lib.load_fw_modulation(self.r_fast, bundle)
        self._fw_buffer_revision_held = None     # both buffers: the applied revision
        self.active_tone_indices = np.asarray(bundle['tone_indices'])
        # Restart the settling tracker so the first switch after (re)arming is
        # detected cleanly.
        self._mod_dwell_tag = -1
        self._mod_dwell_pos = 0
        if cfg['mode'] == 'auto':
            firmware_lib.enable_fw_modulation(self.r_fast, cfg['n_dwell'])
        else:
            firmware_lib.set_fw_modulation_slot(self.r_fast, 0)

    def _update_fw_modulation(self, bundle, cfg, revision=None):
        """
        Seamless live update (hardware writes; run in a thread). Loads the new slot
        combs into the inactive ping-pong buffer and flips to them in one step --
        no sync, the running slot cycle swaps combs glitch-free. Rides the same
        armed channel maps (bundle prepared with ``armed``). Applies a changed
        dwell in auto mode.

        ``revision`` is the update's: recorded against the inactive buffer and
        published *before* the flip, so the frames tag it from the first
        accumulation made with the new combs. (Published after, as it used to
        be, the last cycle before the tag change was measured at the new
        frequencies: ~3 kHz off on the 2026-09-29 overnight run.)
        """
        if revision is not None:
            inactive = firmware_lib.get_next_buffer_idx(self.r_fast)
            held = list(self._fw_buffer_revisions())
            held[inactive] = int(revision)
            self._fw_buffer_revision_held = held
            self._publish_stream_state()
        firmware_lib.modify_fw_modulation(self.r_fast, bundle)
        self.active_tone_indices = np.asarray(bundle['tone_indices'])
        if cfg['mode'] == 'auto':
            self.r_fast.mixer.set_dwell_accs(int(cfg['n_dwell']))

    def _rest_fw_modulation(self):
        """
        Stop firmware-slot switching and rewrite the centre comb so the pipeline
        resumes a clean single-LO state at centre. Hardware writes; run in a
        thread. Safe to call when nothing is loaded (just returns to slot 0).
        """
        firmware_lib.disable_fw_modulation(self.r_fast)
        if self.fw_modulation_cfg is None:
            return
        center = np.asarray(self.fw_modulation_cfg['center'], dtype=float)
        amps = self._tone_value_fallback(len(center), 'amplitudes', 1.0)
        phases = self._tone_value_fallback(len(center), 'phases', 0.0)
        tone_indices = None
        if self.fw_modulation_params is not None:
            tone_indices = self.fw_modulation_params.get('tone_indices')
        tone_settings = firmware_lib.set_tone_frequencies_fast(
            self.r, self.r_fast, self.config, center,
            tone_indices=tone_indices, tone_amplitudes=amps, tone_phases=phases)
        self._set_tone_state_cache(tone_settings['tone_frequencies'], amps, phases)
        self._set_active_tone_indices_from_settings(tone_settings)

    def _invalidate_fw_modulation(self, reason=''):
        """
        Stop firmware-slot switching and drop the resident bundle. Called when an
        ordinary tone / amplitude / phase change makes the loaded slot combs stale
        (mirrors :meth:`_invalidate_modulation` for the software engine). Performs
        a hardware write to return the mixer to slot 0.
        """
        if not (self.fw_modulation_params is not None
                or self.e_fw_modulation_enabled.is_set()):
            return
        print(f'Firmware-slot modulation invalidated{": " + reason if reason else ""}; '
              "re-arm with enable_modulation(engine='fw').")
        try:
            firmware_lib.disable_fw_modulation(self.r_fast)
        except Exception as e:
            print(f'Error stopping firmware-slot modulation during invalidation: {e}')
        self.e_fw_modulation_enabled.clear()
        self.fw_modulation_params = None
        self.fw_modulation_cfg = None
        self.fw_modulation_state = None

    def _invalidate_modulation(self, reason=''):
        """
        Drop any armed/resident modulation bundle and disarm. Called when an
        ordinary tone / amplitude / phase / blind-tone change makes a staged
        bundle stale (its centre/offsets/maps no longer match the comb), so the
        user must reconfigure via ``enable_modulation``.

        ``reason`` is a short human-readable note for the server log.
        """
        if (self.modulation_params is not None or self.e_modulation_enabled.is_set()
                or self._pending_modulation is not None):
            print(f'Modulation invalidated{": " + reason if reason else ""}; re-arm with enable_modulation.')
        self._next_modulation_command_epoch()
        self.e_modulation_enabled.clear()
        self.modulation_params = None
        self.modulation_cfg = None
        self.modulation_state = None
        self.modulation_sched = None
        self._pending_modulation = None
        # The same comb change also staled any loaded firmware-slot combs; the two
        # schemes are mutually exclusive so this is a no-op unless fw-slot
        # modulation happened to be the active one.
        self._invalidate_fw_modulation(reason)

    def _modulation_frequency_owner_reason(self):
        """Return why modulation currently owns/could write tone frequencies."""
        if self._pending_modulation is not None:
            op = self._pending_modulation.get('op', 'unknown')
            return f'pending modulation command ({op})'
        if self._modulation_owner is not None:
            return f'modulation frame producer active ({self._modulation_owner})'
        if self.e_modulation_enabled.is_set():
            return 'modulation enabled'
        if self.e_fw_modulation_enabled.is_set():
            return 'firmware-slot modulation enabled'
        return None

    def _refuse_while_streaming(self, operation):
        """A sweep retunes every tone and reads the accumulator itself, so the
        stream's frames would be garbage meanwhile -- and with the stream loop
        in its own process the two really do run at once, contending for the
        bus and slowing the sweep. Refuse rather than let them overlap."""
        if self.e_stream_enabled.is_set():
            raise RuntimeError(f'{operation} cannot run while a stream is enabled; '
                               f'call disable_stream first')

    def _begin_exclusive_frequency_operation(self, operation):
        """
        Ensure ``operation`` can own tone-frequency writes exclusively.

        Sweep/retune and fast modulation both mutate channel maps/control
        buffers. Running them together corrupts both products, so reject active
        modulation and invalidate only paused resident modulation configs.
        """
        reason = self._modulation_frequency_owner_reason()
        if reason is not None:
            raise RuntimeError(
                f'{operation} cannot run while fast frequency modulation is active '
                f'({reason}); call disable_modulation and wait for it to finish '
                f'before starting {operation}')
        if (self.modulation_params is not None or self.modulation_cfg is not None
                or self.modulation_state is not None or self.modulation_sched is not None
                or self.fw_modulation_params is not None
                or self.fw_modulation_cfg is not None
                or self.fw_modulation_state is not None):
            self._invalidate_modulation(f'{operation} started')

    def _write_to_stream_clients(self, payload):
        """
        Write one framed ``payload`` to every connected stream client, dropping
        any client whose socket has failed.

        ``payload`` is the length-prefixed frame from :meth:`prepare_frame`.
        Shared by the plain and modulated branches of :meth:`stream_data` so both
        behave identically toward clients. (Drain is deferred to the caller.)
        """
        for client in list(self.stream_clients):
            try:
                client.write(payload)
            except ConnectionResetError:
                print(f"Stream client disconnected {getattr(client, 'addr', '?')} (ConnectionResetError)")
                self.stream_clients.remove(client)
            except Exception as e:
                print(f"Error streaming data to client: {e}")
                print(traceback.format_exc())
                self.stream_clients.remove(client)

    def _yield_due(self, frame_bytes):
        """
        True when the frame producer should drain and yield, counting the frame
        just written and resetting the counters whenever it says yes.

        Trips on whichever of the frame, byte or wall-time bound comes first
        (see ``STREAM_YIELD_MAX_FRAMES``).
        """
        self._frames_since_yield += 1
        due = (self._frames_since_yield >= STREAM_YIELD_MAX_FRAMES
               # drain before one more frame would cross the mark, not after
               or (self._frames_since_yield + 1) * frame_bytes > STREAM_YIELD_MAX_BYTES
               or time.monotonic() - self._last_yield >= STREAM_YIELD_MAX_SECONDS)
        if due:
            self._frames_since_yield = 0
            self._last_yield = time.monotonic()
        return due

    async def _drain_stream_clients(self):
        """
        Drain every connected stream client, dropping any whose socket has
        failed, then hand control back to the event loop.

        This is the frame producer's only yield point, so it is also where new
        commands and connections get serviced.

        A client whose socket is keeping up has nothing buffered here (the
        kernel's 1 MiB send buffer takes the frames), so there is nothing to
        wait for. One that is backed up is waited for, but only for
        ``STREAM_DRAIN_TIMEOUT_S``, and then dropped: a peer that has vanished
        without closing -- the board dropping its IP address, a host that died
        -- never drains, and on 2026-09-22 two such connections froze the frame
        loop, and every other client with it, until TCP gave up on them.
        """
        for client in list(self.stream_clients):
            try:
                if client.transport.get_write_buffer_size():
                    await asyncio.wait_for(client.drain(), STREAM_DRAIN_TIMEOUT_S)
            except (ConnectionError, asyncio.TimeoutError) as e:
                print(f"Stream client dropped {getattr(client, 'addr', '?')} "
                      f"({type(e).__name__}: not reading)")
                if client in self.stream_clients:
                    self.stream_clients.remove(client)
                client.transport.abort()
        await asyncio.sleep(0)

    def _apply_pending_modulation_command(self):
        """
        Apply a queued modulation command at a cycle boundary. The frame producer
        (``stream_data`` or ``get_samples``) is the **sole owner** of modulation
        hardware writes, so all arming / buffer / chanmap / sync writes happen
        here rather than in the request handler — avoiding races with an in-flight
        cycle. Latest-wins: only the most recent pending command is applied.

        Recognised ``op`` values on ``self._pending_modulation``:
        ``'enable'`` / ``'recenter'`` — (re)arm with a fresh scheduler (applies
        the channel maps); ``'update'`` — swap new per-point words into the
        running scheduler in place (maps unchanged, seamless); ``'rest'`` —
        rest the tones at their centres but keep modulation armed for the next
        frame producer; ``'disable'`` — rest and clear the armed flag.
        """
        cmd = self._pending_modulation
        if cmd is None:
            return
        self._pending_modulation = None
        op = cmd['op']
        previous_center = (None if self.modulation_cfg is None
                           else np.asarray(self.modulation_cfg['center'],
                                           dtype=float))
        try:
            if op in ('disable', 'rest'):
                if op == 'disable':
                    self.e_modulation_enabled.clear()
                # Rest the tones at their centre frequencies (re-snaps to nearest bins).
                if self.modulation_cfg is not None:
                    autosync = bool(self.modulation_cfg.get('autosync', False))  # v7.10: no per-step sync by default
                    mrst = bool(self.modulation_cfg.get('mrst', False))
                    compensate_rx_ticks = int(self.modulation_cfg.get('compensate_rx_ticks', 0))
                    center = np.asarray(self.modulation_cfg['center'], dtype=float)
                    amps = self._tone_value_fallback(len(center), 'amplitudes', 1.0)
                    phases = self._tone_value_fallback(len(center), 'phases', 0.0)
                    tone_indices = None
                    if self.modulation_params is not None:
                        tone_indices = self.modulation_params.get('tone_indices')
                    tone_settings = firmware_lib.set_tone_frequencies_fast(
                        self.r, self.r_fast, self.config,
                        center, tone_indices=tone_indices, autosync=autosync, mrst=mrst,
                        tone_amplitudes=amps, tone_phases=phases,
                        compensate_rx_ticks=compensate_rx_ticks)
                    self._set_tone_state_cache(tone_settings['tone_frequencies'], amps, phases)
                    self._set_active_tone_indices_from_settings(tone_settings)
                if self.modulation_state is not None:
                    self.modulation_state['enabled'] = self.e_modulation_enabled.is_set()
                self._modulation_owner = None
                # Announce the state change in-band (no revision bump for
                # disable/rest, but subscribed clients still learn of it).
                self._announce_tone_update(op)
                return

            self.modulation_params = cmd['bundle']
            self.modulation_cfg = cmd['cfg']
            self.modulation_state = cmd['state']
            center = np.asarray(cmd['cfg']['center'], dtype=float)
            self._set_tone_state_cache(
                center,
                self._tone_value_fallback(len(center), 'amplitudes', 1.0),
                self._tone_value_fallback(len(center), 'phases', 0.0))
            spp = int(cmd['cfg']['samples_per_point'])
            n_settle = int(cmd['cfg']['n_settle'])
            autosync = bool(cmd['cfg'].get('autosync', False))
            setup_sync = bool(cmd['cfg'].get('setup_sync', True))
            mrst = bool(cmd['cfg'].get('mrst', False))
            setup_mrst = bool(cmd['cfg'].get('setup_mrst', False))
            buffer_reuse_delay_accs = int(cmd['cfg'].get('buffer_reuse_delay_accs', 3))
            if op == 'update' and self.modulation_sched is not None:
                # Same channel maps: swap words in place, no re-arm, no map write.
                self.modulation_sched.install_bundle(
                    cmd['bundle'], cmd['revision'], spp, n_settle,
                    autosync=autosync, mrst=mrst,
                    buffer_reuse_delay_accs=buffer_reuse_delay_accs)
            else:
                # enable / recenter: build a fresh scheduler and arm (applies maps).
                self.modulation_sched = ModulationScheduler(
                    self.r_fast, cmd['bundle'], spp, n_settle, cmd['revision'],
                    autosync=autosync, setup_sync=setup_sync, mrst=mrst,
                    setup_mrst=setup_mrst,
                    buffer_reuse_delay_accs=buffer_reuse_delay_accs)
                self.modulation_sched.arm()
                self.active_tone_indices = np.asarray(cmd['bundle']['tone_indices'])
            # Restart the settling edge-tracker so the first switch after (re)arming
            # is detected cleanly (buffer_id tagging self-syncs regardless).
            self._mod_dwell_tag = -1
            self._mod_dwell_pos = 0
            # Record which revision actually landed (vs the desired one in state).
            self.modulation_state['applied_revision'] = cmd['revision']
            # Announce every applied revision in-band (client or tracking
            # origin alike) -- this is the single place revisions land.
            self._announce_tone_update(op, cmd, previous_center)
        except Exception as e:
            print(f"Error applying modulation command ({op}): {e}")
            print(traceback.format_exc())

    async def stream_data(self):
        """
        Continuous streamer coroutine: while ``e_stream_enabled`` is set it sends
        accumulated frames to all connected stream clients. When
        ``e_modulation_enabled`` is also set it steps the modulation points and
        tags each frame; otherwise it sends plain (point-0, untagged) frames.
        This single coroutine is "one streamer to rule them all" — normal
        streaming is just the modulation-off case.
        """
        # Torn reads are not printed here (~0.5 ms per line, longer than a frame):
        # each frame carries packet_error, and get_info('loop_timing') counts them.
        fast_read_params = firmware_lib.get_fast_read_params(self.r_fast)
        fast_read_params['sparse_read'] = getattr(self, 'stream_sparse_read', None)
        while True:
            try:
                if not self.e_stream_enabled.is_set():
                    # ``disable_stream`` can stop the frame producer while a
                    # modulation cycle is active. Apply the queued rest-at-centre
                    # command once the cycle has yielded back to the top of this
                    # loop, but do not apply queued enable/update commands while
                    # idle: arming modulation should not touch hardware until a
                    # frame producer starts.
                    if (self._pending_modulation is not None
                            and self._pending_modulation.get('op') in ('disable', 'rest')):
                        self._apply_pending_modulation_command()
                    await asyncio.sleep(0.1)  # idle
                    continue

                # Apply any queued enable/update/disable/recenter at the boundary.
                self._apply_pending_modulation_command()

                if self.e_modulation_enabled.is_set() and self.modulation_sched is not None:
                    self._modulation_owner = 'stream'
                    # No late reads here: the scheduler writes the next point's
                    # buffer after each accumulation and counts on reading them
                    # one by one.
                    fast_read_params['catch_up'] = False
                    sched = self.modulation_sched
                    # One full cycle through the N points. Each frame is tagged
                    # from the firmware buffer_id (the point the accumulator
                    # actually used), so the tag tracks the data across the
                    # edge-aligned v7.11 buffer switch with no one-sample lag.
                    for _ in range(sched.N):
                        for s in range(sched.samples_per_point):
                            payload, cnt, err = self.prepare_frame(
                                fast_read_params, sw_buf_point_map=sched._buf_holds,
                                sw_n_settle=sched.n_settle, revision=sched.revision)
                            self._write_to_stream_clients(payload)
                            sched.after_sample()
                        sched.advance()
                        await asyncio.sleep(0)  # stay responsive to new commands
                    # drain once per cycle to bound buffering
                    for client in list(self.stream_clients):
                        try:
                            await client.drain()
                        except Exception:
                            pass
                elif self.e_fw_modulation_enabled.is_set():
                    # Firmware-slot modulation: the firmware switches the slots on
                    # its own, so there is no per-sample stepping here -- just read
                    # each accumulation and tag it with its live slot (frame[-5]).
                    self._modulation_owner = None
                    fast_read_params['catch_up'] = True
                    rev = (self.fw_modulation_state['applied_revision']
                           if self.fw_modulation_state else 0)
                    n_settle = int(self.fw_modulation_cfg.get('n_settle', 0)) if self.fw_modulation_cfg else 0
                    payload, cnt, err = self.prepare_frame(
                        fast_read_params, fw_modulation=True, revision=rev, fw_n_settle=n_settle,
                        buffer_revisions=self._fw_buffer_revisions())
                    self._write_to_stream_clients(payload)
                    if self._yield_due(len(payload)):
                        await self._drain_stream_clients()
                else:
                    self._modulation_owner = None
                    # Read an accumulation that landed while this loop was busy
                    # rather than wait past it (firmware_lib.acc_due_s).
                    fast_read_params['catch_up'] = True
                    payload, cnt, err = self.prepare_frame(fast_read_params)
                    self._write_to_stream_clients(payload)
                    if self._yield_due(len(payload)):
                        await self._drain_stream_clients()
            except asyncio.CancelledError:
                break
            except Exception as e:
                print(f"Error streaming data: {e}")
                print(traceback.format_exc())


    async def triggered_stream(self):
        """
        This coroutine runs as an asynchronous task and will stream data to all connected clients through the stream channel when a trigger is received on GPIO.
        Triggered treaming is enabled by setting self.triggered_stream_enabled to True.
        The GPIO port is specified in the configuration file.
        """
        # err_count=0
        fast_read_params = firmware_lib.get_fast_read_params(self.r_fast)
        fast_read_params['sparse_read'] = getattr(self, 'stream_sparse_read', None)
        while True:
            try:
                if self.e_triggered_stream_enabled.is_set():
                    triggered = await self.to_thread(firmware_lib.wait_for_gpio_pulse,self.r, self.trigger_source_pin,self.fake_trigger_event)
                    
                    if triggered:

                        # cnt,data,err = firmware_lib.read_accumulated_data_fast(self.r_fast,fast_read_params)
                        payload, cnt, err =  self.prepare_frame(fast_read_params)

                        # #data_bytes = data.tobytes()
                        # if err:
                        #     err_count+=1
                        #     print('Packet count error:',cnt)

                        for client in self.stream_clients:
                            try:
                                client.write(payload)
                                await client.drain()
                            except ConnectionResetError:
                                print(f"Stream client disconnected {client.addr} (ConnectionResetError)")
                                self.stream_clients.remove(client)
                            except Exception as e:
                                print(f"Error sending triggered data to client: {e}")
                                print(traceback.format_exc())
                                self.stream_clients.remove(client)
                    
                    await asyncio.sleep(0)  
                else:
                    # Sleep until triggered streaming is enabled. A 0.1 s poll
                    # here woke the event loop every ~106 ms, which at 2400 Hz
                    # cost the frame producer an accumulation each time.
                    await self.e_triggered_stream_enabled.wait()
            except asyncio.CancelledError:
                break
            except Exception as e:
                print(f"Error waiting for trigger: {e}")
                print(traceback.format_exc())
                await asyncio.sleep(0.1)

    async def sweep(self, centers, spans, points, samples_per_point, direction,
                    refresh_adc_cal=True, adc_cal_settle_time=2.0,
                    autosync=False, setup_sync=True, mrst=False, setup_mrst=False,
                    compensate_rx_ticks=0, settle_accumulations=4,
                    chanmap_settle_accumulations=4, compensate_filterbank=None,
                    snap=None):
        """
        A coroutine that performs a frequency sweep and stores the results in self.latest_sweep_data.

        ADC calibration is always frozen before sweeping and left frozen
        afterwards. By default the calibration is refreshed first (unfreeze,
        settle, freeze) so it adapts to the current tone configuration. Set
        refresh_adc_cal=False to skip the refresh and sweep immediately with the
        existing frozen calibration.

        Args:
            refresh_adc_cal (bool): If True (default), refresh ADC calibration
                before sweeping (unfreeze, settle, freeze). If False, ensure
                the calibration is frozen (settling first if not already
                frozen) but skip the full refresh.
            adc_cal_settle_time (float): Seconds to wait for ADC calibration to settle.
                Default 2.0.
            settle_accumulations (int): Number of accumulations to discard after
                each sweep point buffer switch before recording samples. Default
                2 preserves the previous behavior.
            chanmap_settle_accumulations (int): Number of accumulations to wait
                after a PSB/PFB channel-map update and before switching the
                mixer control buffer. Default 0 preserves previous behavior.
            snap (bool or None): Put every point on the accumulation-rate
                grid (firmware_lib.sweep_frequencies). None follows the
                ``snap_sweeps_to_acc_grid`` config switch (default off).
        """

        sweep_tone_amplitudes = None
        sweep_tone_phases = None
        init_psb_scale = None

        try:

            self._begin_exclusive_frequency_operation('sweep')
            self.latest_sweep_data_valid = False
            self.sweep_progress = 0.0

            centers, spans = self._expand_sweep_request_for_blind(centers, spans)
            assert len(centers) == len(spans)
            num_points=int(points)
            samples_per_point=int(samples_per_point)
            settle_accumulations=int(settle_accumulations)
            if settle_accumulations < 0:
                raise ValueError('settle_accumulations must be >= 0')
            chanmap_settle_accumulations=int(chanmap_settle_accumulations)
            if chanmap_settle_accumulations < 0:
                raise ValueError('chanmap_settle_accumulations must be >= 0')
            assert direction in ('up','down')

            # after the sweep, the tones should be set back to their original frequencies.
            # unless the number of tones has changed, or the tones were not within the span of the sweep.
            # in which case they should be set to the center frequencies.
            initial_freqs, sweep_tone_amplitudes, sweep_tone_phases, _ = (
                self._live_tone_state())
            if len(initial_freqs)!=len(centers):
                initial_freqs = centers
            for i in range(len(centers)):
                if initial_freqs[i]<centers[i]-spans[i]/2. or initial_freqs[i]>centers[i]+spans[i]/2.:
                    initial_freqs[i] = centers[i]
            metadata = firmware_lib.get_configured_tone_metadata(
                self.config, active_count=len(centers))
            if metadata['blind_indices']:
                plan = self._tone_plan()
                initial_freqs[metadata['blind_indices']] = plan['blind_frequencies']

            if sweep_tone_amplitudes is not None and len(sweep_tone_amplitudes) != len(centers):
                sweep_tone_amplitudes = None
            if sweep_tone_phases is not None and len(sweep_tone_phases) != len(centers):
                sweep_tone_phases = None

            print('Preparing sweep')
            num_tones = len(centers) 
            channels = np.arange(num_tones,dtype=int)
            sweepfreqs, sweep_grid_hz = firmware_lib.sweep_frequencies(
                self.r_fast, self.config, centers, spans, num_points, direction, snap=snap)
            sweepfreqs = np.ascontiguousarray(sweepfreqs.T)   # (num_points, num_tones)

            print('Setting initial tone frequencies')
            tone_settings = firmware_lib.set_tone_frequencies_fast(
                self.r,self.r_fast,self.config,centers,autosync=autosync, mrst=mrst,
                tone_amplitudes=sweep_tone_amplitudes,
                tone_phases=sweep_tone_phases,
                compensate_rx_ticks=compensate_rx_ticks)
            self._set_tone_state_cache(tone_settings['tone_frequencies'], sweep_tone_amplitudes, sweep_tone_phases)
            self._set_active_tone_indices_from_settings(tone_settings)

            print('Preparing faster sweep settings')
            fast_read_params = firmware_lib.get_fast_read_params(self.r_fast) 
            # fast_write_params = []
            # for p in range(num_points):
            #     fast_write_params.append(firmware_lib.prepare_tone_frequency_settings_fast(self.r, self.config, sweepfreqs[p]))
            fast_sweep_params = firmware_lib.prepare_sweep_settings_fast(
                self.r_fast, self.config, sweepfreqs,
                tone_amplitudes=sweep_tone_amplitudes,
                tone_phases=sweep_tone_phases,
                compensate_rx_ticks=compensate_rx_ticks,
                # Path group delay for the filterbank image-phase term (same
                # calibration the modulation preparer uses).
                group_delay_s=self._filterbank_group_delay(centers),
                # Per-request on/off override; None follows the server config.
                compensate_filterbank=compensate_filterbank)

            # If tone amplitudes were globally scaled down to protect the VACC,
            # raise psb_scale by the inverse to keep absolute output power.
            amplitude_scale_factor = fast_sweep_params.get('amplitude_scale_factor', 1.0)
            if amplitude_scale_factor and amplitude_scale_factor < 1.0:
                psb_scale_min = 1.0 / 256
                psb_scale_max = 255.0
                init_psb_scale = self.r.psbscale.get_scale()
                desired_scale = init_psb_scale / amplitude_scale_factor
                new_scale = float(np.clip(desired_scale, psb_scale_min, psb_scale_max))
                self.r.psbscale.set_scale(new_scale)
                if new_scale < desired_scale:
                    shortfall_db = 20 * np.log10(new_scale / desired_scale)
                    print(f'Warning: psb_scale clipped to {new_scale:.4f} '
                          f'(wanted {desired_scale:.4f} to fully compensate '
                          f'amplitude scaling of {amplitude_scale_factor:.4f}); '
                          f'sweep absolute power reduced by {-shortfall_db:.2f} dB')
                else:
                    print(f'psb_scale raised {init_psb_scale:.4f} -> {new_scale:.4f} '
                          f'to compensate for amplitude scaling of {amplitude_scale_factor:.4f}')

            # Get tone_indices array - shape (num_points, num_tones)
            # These may change at each sweep point as tones cross FFT bin boundaries
            tone_indices_arr = fast_sweep_params.get('tone_indices')

            # Phase offsets are constant across the sweep: when LO slots are
            # stable, write them once into both control buffers so per-point
            # writes stay frequency-only and both buffers share the same phase
            # reference.
            if fast_sweep_params.get('phase_offsets') is not None:
                firmware_lib.write_phase_offsets_both_buffers_fast(
                    self.r_fast, fast_sweep_params['phase_offsets'],
                    tone_indices=fast_sweep_params.get('phase_offset_tone_indices'))



            # ADC calibration: always frozen before sweep, left frozen after
            # Note: uses inline set_cal_freeze rather than firmware_lib.refresh_adc_cal()
            # because we need async sleep to avoid blocking the event loop.
            if refresh_adc_cal:
                # Full refresh: unfreeze, settle, freeze
                print('Refreshing ADC calibration...')
                firmware_lib.set_cal_freeze(self.r, self.config, False)
                self.stream_flags[FLAG_CAL_FREEZE].clear()
                print(f'Waiting {adc_cal_settle_time}s for ADC calibration to settle...')
                await asyncio.sleep(adc_cal_settle_time)
                print('Freezing ADC calibration')
                firmware_lib.set_cal_freeze(self.r, self.config, True)
                self.stream_flags[FLAG_CAL_FREEZE].set()
            else:
                # Ensure frozen, settling first if needed
                if not firmware_lib.get_cal_freeze(self.r, self.config):
                    print(f'Waiting {adc_cal_settle_time}s for ADC calibration to settle...')
                    await asyncio.sleep(adc_cal_settle_time)
                    print('Freezing ADC calibration')
                    firmware_lib.set_cal_freeze(self.r, self.config, True)
                    self.stream_flags[FLAG_CAL_FREEZE].set()



            # One-time sync at sweep start establishes the TX/RX phase reference.
            # Independent of the per-step ``autosync``: with setup_sync=True,
            # autosync=False the LO is aligned once here and then rides continuous
            # accumulation across the per-step buffer flips with no per-step sync.
            if setup_sync:
                firmware_lib.force_sync_fast(self.r_fast, mrst=setup_mrst)

            print('Starting sweep')
            acc_counts = np.zeros((samples_per_point,num_points),dtype=int)
            sweep_data = np.zeros((samples_per_point,num_points,num_tones),dtype=complex)
            acc_errs = np.zeros((samples_per_point,num_points),dtype=bool)
            sweep_tt = np.zeros(num_points,dtype=np.uint64)

            for _ in range(settle_accumulations):
                firmware_lib._wait_for_acc(self.r_fast,0,0.0001)


            for p in range(num_points):
                # print('sweeping: setting tone frequencies',sweepfreqs[p])
                
                # #slowest method
                # firmware_lib.set_tone_frequencies(self.r,
                #                     self.config,
                #                     sweepfreqs[p],
                #                     autosync=True)
                
                # #fast method (fast_write_mixer)
                # firmware_lib.set_tone_frequencies_fast(self.r,
                #                     self.r_fast,
                #                     self.config,
                #                     sweepfreqs[p],
                #                     autosync=True)
                
                # #faster method (fast_write_mixer and skip unnecessary chanmap updates)
                # firmware_lib.apply_tone_frequency_settings_fast(self.r,
                #                                                 self.r_fast,
                #                                                 fast_write_params[p],
                #                                                 autosync=True)


                # even faster method (fast_write_mixer, skip unnecessary chanmap updates and vectorised preparation of tone frequency settings)      
                firmware_lib.apply_sweep_step_fast(self.r,
                                                   self.r_fast,
                                                   fast_sweep_params,
                                                   p,
                                                   autosync=autosync, mrst=mrst,
                                                   chanmap_settle_accumulations=chanmap_settle_accumulations)
                
                # Settle a little extra on the first point:
                if p == 0:
                    await asyncio.sleep(0.01)
                    for _ in range(4):
                        firmware_lib._wait_for_acc(self.r_fast,0,0.0001)


                # Discard a programmable number of accumulations after each
                # buffer flip so the measured samples start on settled data.
                for _ in range(settle_accumulations):
                    firmware_lib._wait_for_acc(self.r_fast,0,0.0001)

                
                # print('sweeping: getting_samples')
                # Get tone_indices for this sweep point - may change as tones cross FFT bins
                tone_indices_p = tone_indices_arr[p] if tone_indices_arr is not None else np.arange(num_tones)
                for s in range(samples_per_point):
                    cnt,data,err,tt = firmware_lib.read_accumulated_data_fast(
                                                            fast_read_params,
                                                            tone_indices=tone_indices_p)
                    acc_counts[s,p] = cnt
                    sweep_data[s,p] = data[::2]+1j*data[1::2]
                    acc_errs[s,p] = err
                    if s == 0:
                        sweep_tt[p] = tt
                # time.sleep(0.001)

                self.sweep_progress = float(p/(num_points-1))
                await asyncio.sleep(0.0001)

            # print('reset initial freqs:',initial_freqs)
            tone_settings = firmware_lib.set_tone_frequencies_fast(
                self.r, self.r_fast, self.config, initial_freqs,
                autosync=autosync, mrst=mrst,
                tone_amplitudes=sweep_tone_amplitudes,
                tone_phases=sweep_tone_phases,
                compensate_rx_ticks=compensate_rx_ticks)
            self._set_tone_state_cache(tone_settings['tone_frequencies'], sweep_tone_amplitudes, sweep_tone_phases)
            self._set_active_tone_indices_from_settings(tone_settings)

            if init_psb_scale is not None:
                self.r.psbscale.set_scale(init_psb_scale)
                init_psb_scale = None

            sweep_responses = np.mean(sweep_data.real,axis=0) + 1j*np.mean(sweep_data.imag,axis=0)
            sweep_stds = np.std(sweep_data.real,axis=0) + 1j*np.std(sweep_data.imag,axis=0)
            sweep_sems = np.std(sweep_data.real,axis=0)/np.sqrt(samples_per_point) + 1j*np.std(sweep_data.imag,axis=0)/np.sqrt(samples_per_point)

            # Snapshot the system info once, now, with tones restored to their driven
            # state. get_info('all') re-polls slow hardware (tones ~2.7s over RFDC MMIO,
            # lna ~2.5s over I2C), so doing it here -- rather than on every get_sweep_data
            # call -- keeps fetches instant and gives info that reflects the sweep itself.
            self.latest_sweep_results = {
                'sweep_frequencies': sweepfreqs,
                'sweep_responses': sweep_responses,
                'sweep_stds': sweep_stds,
                'sweep_sems': sweep_sems,
                'centers': np.asarray(centers, dtype=float).tolist(),
                'spans': np.asarray(spans, dtype=float).tolist(),
                'samples_per_point': samples_per_point,
                'settle_accumulations': settle_accumulations,
                'chanmap_settle_accumulations': chanmap_settle_accumulations,
                'samples_per_second': firmware_lib.get_sample_rate(self.r_fast),
                'direction': direction,
                'acc_grid_hz': sweep_grid_hz,
                'accumulation_counts': acc_counts,
                'accumulation_errors': acc_errs,
                'telescope_time': sweep_tt,
                # Per-(point, tone) software readout-flattening factors from the
                # filterbank compensation (None when it is off); shipped with
                # get_sweep_data and applied by the client's parse_sweep_data.
                'readout_correction': fast_sweep_params.get('readout_correction'),
                'info': self.get_info('all')
                }
            self.latest_sweep_data = {
                'sweep_data': sweep_data
                }
            # results = firmware_lib.perform_sweep(self.r,self.r_fast, self.config, center, span, points, samples_per_point, direction)
            #self.latest_sweep_data['f'] = results['sweep_frequencies']
            #self.latest_sweep_data['z'] = results['sweep_responses']
            #self.latest_sweep_data['e'] = results['sweep_stds']
            self.latest_sweep_data_valid = True
            self.sweep_state = {'state': 'success', 'message': 'Sweep complete'}
            return True

        except asyncio.CancelledError:
            print('ayncio sweep cancelled')
            tone_settings = firmware_lib.set_tone_frequencies_fast(
                self.r, self.r_fast, self.config, initial_freqs,
                autosync=autosync, mrst=mrst,
                tone_amplitudes=sweep_tone_amplitudes,
                tone_phases=sweep_tone_phases,
                compensate_rx_ticks=compensate_rx_ticks)
            self._set_tone_state_cache(tone_settings['tone_frequencies'], sweep_tone_amplitudes, sweep_tone_phases)
            self._set_active_tone_indices_from_settings(tone_settings)
            if init_psb_scale is not None:
                self.r.psbscale.set_scale(init_psb_scale)
                init_psb_scale = None
            self.latest_sweep_results = {
                'sweep_frequencies': sweepfreqs,
                'sweep_responses': sweep_responses,
                'sweep_stds': sweep_stds,
                'sweep_sems': sweep_sems,
                'centers': np.asarray(centers, dtype=float).tolist(),
                'spans': np.asarray(spans, dtype=float).tolist(),
                'samples_per_point': samples_per_point,
                'settle_accumulations': settle_accumulations,
                'chanmap_settle_accumulations': chanmap_settle_accumulations,
                'samples_per_second': firmware_lib.get_sample_rate(self.r_fast),
                'accumulation_counts': acc_counts,
                'accumulation_errors': acc_errs,
                'telescope_time': sweep_tt
                }

            self.sweep_state = {'state': 'cancelled', 'message': 'Sweep cancelled'}
            return False
        except Exception as e:
            self.sweep_progress = float(1.0)
            self.sweep_state = {'state': 'error', 'message': f'Error performing sweep: {e}'}
            print(f"Error performing sweep: {e}")
            print(traceback.format_exc())
            return False
        finally:
            if init_psb_scale is not None:
                try:
                    self.r.psbscale.set_scale(init_psb_scale)
                except Exception as e:
                    print(f'Warning: could not restore psb_scale={init_psb_scale}: {e}')

    async def retune(self, center, span, points, samples_per_point, direction,
                     method, freq_offsets=None, refresh_adc_cal=True,
                     adc_cal_settle_time=2.0, autosync=False, setup_sync=True, mrst=False, setup_mrst=False,
                     compensate_rx_ticks=0, settle_accumulations=4,
                     chanmap_settle_accumulations=4, compensate_filterbank=None,
                     snap=None):
        """
        A coroutine that performs a frequency sweep, finds the resonance peaks using the specified method, and sets the tones to the peak frequencies.

        Args:
            refresh_adc_cal (bool): If True (default), refresh ADC calibration
                before sweeping. If False, skip refresh but still ensure frozen.
            adc_cal_settle_time (float): Seconds to wait for ADC calibration to settle.
                Default 2.0.
            settle_accumulations (int): Number of accumulations to discard after
                each sweep point buffer switch before recording samples.
            chanmap_settle_accumulations (int): Number of accumulations to wait
                after a PSB/PFB channel-map update and before switching the
                mixer control buffer.
            snap (bool or None): Forwarded to :meth:`sweep`.
        """

        center, span = self._expand_sweep_request_for_blind(center, span)
        assert len(center) == len(span)
        num_points=int(points)
        samples_per_point=int(samples_per_point)
        assert direction in ('up','down')


        #handle freq_offsets, if None, all zeros, if scalar, make array of that value, if array, ensure correct length
        if freq_offsets is None:
            freq_offsets = np.zeros_like(center)
        elif np.isscalar(freq_offsets):
            freq_offsets = np.full_like(center, freq_offsets)
        else:
            freq_offsets = np.atleast_1d(freq_offsets).astype(float)
            plan = self._tone_plan()
            if (plan['num_blind_tones'] > 0
                    and len(freq_offsets) == plan['num_regular_tones']
                    and len(center) == plan['num_tones']):
                freq_offsets = np.concatenate([
                    freq_offsets,
                    np.zeros(plan['num_blind_tones'], dtype=float)])
        if freq_offsets.shape != center.shape:
            raise ValueError("freq_offsets must be None, a scalar, or have the same shape as centers")
        if np.any(np.abs(freq_offsets) > span/2):
            print("Warning: some freq_offsets are larger than half the span, which may cause tones to be set outside the sweep range")

        try:
            if method not in ('max_gradient','min_mag','max_dphidf'):
                raise ValueError(f'Invalid retune method "{method}", must be "max_gradient", "min_mag", or "max_dphidf"')

            sweep_ok = await self.sweep(
                center, span, points, samples_per_point, direction,
                refresh_adc_cal=refresh_adc_cal,
                adc_cal_settle_time=adc_cal_settle_time,
                autosync=autosync, setup_sync=setup_sync, mrst=mrst, setup_mrst=setup_mrst,
                compensate_rx_ticks=compensate_rx_ticks,
                settle_accumulations=settle_accumulations,
                chanmap_settle_accumulations=chanmap_settle_accumulations,
                compensate_filterbank=compensate_filterbank, snap=snap)
            if not sweep_ok:
                if self.sweep_state.get('state') not in ('cancelled', 'error'):
                    self.sweep_progress = float(1.0)
                    self.sweep_state = {'state': 'error', 'message': 'Error performing retune: sweep failed'}
                return False

            # sweep_f = self.latest_sweep_data['f']
            # sweep_z = self.latest_sweep_data['z']
            # sweep_e = self.latest_sweep_data['e']

            sweep_f = self.latest_sweep_results['sweep_frequencies']
            sweep_z = self.latest_sweep_results['sweep_responses']
            sweep_e = self.latest_sweep_results['sweep_sems']

            metadata = firmware_lib.get_configured_tone_metadata(
                self.config, active_count=len(center))
            regular_indices = metadata['regular_indices']
            blind_indices = metadata['blind_indices']
            plan = self._tone_plan()
            retune_freqs = np.array(center, dtype=float)

            if method == 'max_gradient':
                for t in regular_indices:
                    freqs = sweep_f[:,t]
                    grads = np.abs(np.gradient(sweep_z[:,t]))
                    max_grad = np.argmax(grads)
                    retune_freqs[t] = freqs[max_grad] + freq_offsets[t]
            elif method == 'min_mag':
                for t in regular_indices:
                    freqs = sweep_f[:,t]
                    mags = np.abs(sweep_z[:,t])
                    min_mag = np.argmin(mags)
                    retune_freqs[t] = freqs[min_mag] + freq_offsets[t]
            elif method == 'max_dphidf':
                for t in regular_indices:
                    freqs = sweep_f[:,t]
                    phase = np.unwrap(np.angle(sweep_z[:,t]))
                    dphidf = np.abs(np.gradient(phase, freqs))
                    max_slope = np.argmax(dphidf)
                    retune_freqs[t] = freqs[max_slope] + freq_offsets[t]

            if blind_indices:
                retune_freqs[blind_indices] = plan['blind_frequencies']

            print('Retune freqs = found freqs + freq offsets = ',retune_freqs)

            amps = self._tone_value_fallback(len(retune_freqs), 'amplitudes', 1.0)
            phases = self._tone_value_fallback(len(retune_freqs), 'phases', 0.0)
            tone_settings = firmware_lib.set_tone_frequencies_fast(
                self.r,self.r_fast,self.config,retune_freqs,
                tone_amplitudes=amps, tone_phases=phases,
                autosync=autosync, mrst=mrst,
                compensate_rx_ticks=compensate_rx_ticks)
            self._set_tone_state_cache(tone_settings['tone_frequencies'], amps, phases)
            self._set_active_tone_indices_from_settings(tone_settings)
            self.sweep_progress = 1.0
            self.sweep_state = {'state': 'success', 'message': 'Retune complete'}
            # print('New frequencies:',firmware_lib.get_tone_frequencies(self.r,self.config))

            # results = firmware_lib.perform_retune(self.r,self.r_fast, self.config, center, span, points, samples_per_point, direction, method)
            # self.latest_sweep_data['f'] = results['sweep_frequencies']
            # self.latest_sweep_data['z'] = results['sweep_responses']
            # self.latest_sweep_data['e'] = results['sweep_stds']
            # self.latest_sweep_data_valid = True
            return True

        except asyncio.CancelledError:
            self.sweep_state = {'state': 'cancelled', 'message': 'Retune cancelled'}
            return False
        except Exception as e:
            self.sweep_progress = float(1.0)
            self.sweep_state = {'state': 'error', 'message': f'Error performing retune: {e}'}
            print(f"Error performing retune: {e}")
            print(traceback.format_exc())
            return False

    async def to_thread(self, func, /, *args, **kwargs):
        """
        Run a synchronous function in a separate thread.
        In later python versions, this can be replaced with asyncio.to_thread.
        """
        loop = asyncio.get_running_loop()
        ctx = contextvars.copy_context()
        func_call = functools.partial(ctx.run, func, *args, **kwargs)
        return await loop.run_in_executor(None, func_call)

    def _isolate_frame_thread(self):
        """Pin this (event-loop) thread to SOUK_STREAM_CPUS and every other
        thread of the process to SOUK_WORKER_CPUS. No-op unless both are set.

        With a stream process the frame loop is not in this process at all, so
        every thread here goes to SOUK_WORKER_CPUS (the stream process pins
        itself to SOUK_STREAM_CPUS)."""
        stream, workers = _cpus_from_env('SOUK_STREAM_CPUS'), _cpus_from_env('SOUK_WORKER_CPUS')
        if self.stream_process is not None:
            stream = workers
        if not (stream and workers):
            return
        me = threading.get_native_id()
        for tid in os.listdir('/proc/self/task'):
            try:
                os.sched_setaffinity(int(tid), stream if int(tid) == me else workers)
            except (ProcessLookupError, OSError):
                pass                           # thread exited meanwhile

    async def async_main(self):
        """
        Main function that starts the request server, stream server, and tasks for streaming and triggered streaming.
        """
        asyncio.get_running_loop().set_default_executor(
            concurrent.futures.ThreadPoolExecutor(initializer=_pin_worker_thread))
        from souk_readout_tools.server import stream_process as sp_mod
        if sp_mod.wanted(self.config):
            # The stream port, and every frame, belong to the stream process.
            await self._start_stream_process()
            # The monitors run in this (request) process in both modes; this branch
            # used to return without starting them (found 2026-10-08).
            self.adc_overvoltage_task = asyncio.create_task(self._adc_overvoltage_monitor())
            self.acc_tt_task = asyncio.create_task(self._acc_tt_monitor())  # WORKAROUND
            request_server = await asyncio.start_server(self.handle_request_client, self.server_address, self.request_server_port)
            _server_log(
                f'request server listening on '
                f'{_format_socket_name(request_server.sockets[0].getsockname())}; '
                f'stream port {self.stream_server_port} served by the stream process',
                source='network',
            )
            async with request_server:
                await request_server.serve_forever()
            return
        self._isolate_frame_thread()
        request_server = await asyncio.start_server(self.handle_request_client, self.server_address, self.request_server_port)
        stream_server = await asyncio.start_server(self.handle_stream_client, self.server_address, self.stream_server_port)
        
        _server_log(
            f'request server listening on '
            f'{_format_socket_name(request_server.sockets[0].getsockname())}',
            source='network',
        )
        _server_log(
            f'stream server listening on '
            f'{_format_socket_name(stream_server.sockets[0].getsockname())}',
            source='network',
        )
        
        self.stream_task = asyncio.create_task(self.stream_data())
        self.triggered_stream_task = asyncio.create_task(self.triggered_stream())
        self.adc_overvoltage_task = asyncio.create_task(self._adc_overvoltage_monitor())
        self.acc_tt_task = asyncio.create_task(self._acc_tt_monitor())  # WORKAROUND
        
        async with request_server, stream_server:
            await asyncio.gather(
                request_server.serve_forever(),
                stream_server.serve_forever()
            )

import time
import argparse
import ctypes


def main():

    parser = argparse.ArgumentParser(description="SOUK MKID readout server (RFSoC)")
    parser.add_argument(
        "config",
        nargs="?",
        default=None,
        help="Path to config YAML (or .lnk). If omitted, uses default_config.lnk for the specified pipeline.",
    )
    parser.add_argument(
        "-p", "--pipeline",
        type=int,
        default=None,
        choices=[0, 1],
        help="Pipeline ID (0 or 1). If omitted, extracted from config file or defaults to 0.",
    )
    args = parser.parse_args()

    # Defer heavy imports until after argument parsing for fast --help.
    global calibration, firmware_lib, RFPeripheralController, LNABiasController
    from souk_readout_tools import calibration
    from souk_readout_tools import firmware_lib
    from souk_readout_tools.server.rf_peripherals import RFPeripheralController
    from souk_readout_tools.server.lna_controller import LNABiasController
    # The filterbank-compensation prototype imports scipy.signal on first use,
    # ~8.5 s on the board; build it here rather than in the first
    # set_tone_frequencies after a restart.
    firmware_lib._filterbank_prototype()

    readout_server = ReadoutServer(config_file=args.config, pipeline_id=args.pipeline)
    asyncio.run(readout_server.async_main())

if __name__=="__main__":
    main()
