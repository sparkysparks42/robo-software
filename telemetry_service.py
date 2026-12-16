# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

import os
import socket
import threading
import time
import urllib.parse
import urllib.request
from pathlib import Path
from queue import Empty, Full, Queue

from robot_logging import get_logger

logger = get_logger("telemetry_service")

# The robot's private settings; robot.service loads the same file into the environment, which wins.
ENV_PATH = Path(__file__).resolve().parent / 'local' / 'robot.env'


class TelemetryService:
    def __init__(
        self,
        env_path=ENV_PATH,
        max_queue_size=1000,
        batch_size=100,
        flush_interval_sec=2.0,
        max_backoff_sec=30.0,
        debug=False,
    ):
        self.env_path = Path(env_path)
        self.max_queue_size = int(max_queue_size)
        self.batch_size = int(batch_size)
        self.flush_interval_sec = float(flush_interval_sec)
        self.max_backoff_sec = float(max_backoff_sec)
        self.debug = bool(debug)
        self.host = socket.gethostname()
        self.queue = Queue(maxsize=self.max_queue_size)
        self._stop_event = threading.Event()
        self._thread = None
        self._enabled = False
        self._config_error = None
        self._backoff_sec = 1.0
        self._dropped_points = 0
        self._sent_points = 0
        self._failed_flushes = 0
        self._last_error = None
        self._last_success_monotonic = None
        self._cfg = self._load_config()

    def _load_env_file(self):
        values = {}
        if not self.env_path.exists():
            return values
        for raw in self.env_path.read_text(encoding='utf-8').splitlines():
            line = raw.strip()
            if not line or line.startswith('#') or '=' not in line:
                continue
            k, v = line.split('=', 1)
            values[k.strip()] = v.strip()
        return values

    def _load_config(self):
        file_values = self._load_env_file()
        cfg = {
            'url': os.getenv('INFLUX_URL', file_values.get('INFLUX_URL', '')).rstrip('/'),
            'org': os.getenv('INFLUX_ORG', file_values.get('INFLUX_ORG', '')),
            'bucket': os.getenv('INFLUX_BUCKET', file_values.get('INFLUX_BUCKET', '')),
            'token': os.getenv('INFLUX_TOKEN', file_values.get('INFLUX_TOKEN', '')),
        }
        missing = [k for k, v in cfg.items() if not v]
        if missing:
            self._config_error = 'missing config: ' + ', '.join(missing)
            self._enabled = False
        else:
            self._config_error = None
            self._enabled = True
        return cfg

    def start(self):
        if not self._enabled:
            logger.warning('telemetry disabled: %s', self._config_error)
            return False
        if self._thread and self._thread.is_alive():
            return True
        self._stop_event.clear()
        self._thread = threading.Thread(target=self._run, name='telemetry-service', daemon=True)
        self._thread.start()
        logger.info('telemetry service started')
        return True

    def stop(self, timeout=5.0):
        self._stop_event.set()
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=timeout)

    def stats(self):
        return {
            'enabled': self._enabled,
            'queue_size': self.queue.qsize(),
            'dropped_points': self._dropped_points,
            'sent_points': self._sent_points,
            'failed_flushes': self._failed_flushes,
            'last_error': self._last_error,
            'last_success_age_sec': None if self._last_success_monotonic is None else round(time.monotonic() - self._last_success_monotonic, 2),
        }

    def publish(self, measurement, fields, tags=None, timestamp_ns=None):
        if not self._enabled:
            return False
        try:
            if timestamp_ns is None:
                timestamp_ns = time.time_ns()
            line = self._build_line(measurement, fields, tags=tags, timestamp_ns=timestamp_ns)
        except Exception as err:
            self._last_error = f'build_line error: {err}'
            if self.debug:
                logger.error('%s', self._last_error)
            return False
        try:
            self.queue.put_nowait(line)
            return True
        except Full:
            self._dropped_points += 1
            self._last_error = 'queue full: dropped telemetry point'
            if self.debug or (self._dropped_points % 25) == 1:
                logger.warning('telemetry drop count=%s', self._dropped_points)
            return False

    def _esc(self, value):
        return str(value).replace(' ', '\\ ').replace(',', '\\,').replace('=', '\\=')

    def _build_line(self, measurement, fields, tags=None, timestamp_ns=None):
        tags = dict(tags or {})
        tags.setdefault('host', self.host)
        measurement_part = self._esc(measurement)
        tag_part = ''.join(f',%s=%s' % (self._esc(k), self._esc(v)) for k, v in sorted(tags.items()))
        field_items = []
        for key, value in fields.items():
            key_esc = self._esc(key)
            if isinstance(value, bool):
                field_val = 'true' if value else 'false'
            elif isinstance(value, int) and not isinstance(value, bool):
                field_val = f'{value}i'
            elif isinstance(value, float):
                field_val = repr(value)
            elif value is None:
                continue
            else:
                sval = str(value).replace('"', '\\"')
                field_val = f'"{sval}"'
            field_items.append(f'{key_esc}={field_val}')
        if not field_items:
            raise ValueError('fields must not be empty')
        line = f'{measurement_part}{tag_part} ' + ','.join(field_items)
        if timestamp_ns is not None:
            line += f' {int(timestamp_ns)}'
        return line

    def _write_lines(self, lines, timeout=10):
        url = (
            f"{self._cfg['url']}/api/v2/write?"
            + urllib.parse.urlencode({'org': self._cfg['org'], 'bucket': self._cfg['bucket'], 'precision': 'ns'})
        )
        body = ('\n'.join(lines) + '\n').encode('utf-8')
        req = urllib.request.Request(
            url,
            data=body,
            method='POST',
            headers={
                'Authorization': f"Token {self._cfg['token']}",
                'Content-Type': 'text/plain; charset=utf-8',
                'Accept': 'application/json',
            },
        )
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            return resp.status, resp.read().decode('utf-8', errors='replace')

    def _flush(self, lines):
        if not lines:
            return
        status, _body = self._write_lines(lines)
        self._sent_points += len(lines)
        self._last_success_monotonic = time.monotonic()
        self._last_error = None
        self._backoff_sec = 1.0
        if self.debug:
            logger.telemetry('telemetry flush ok status=%s count=%s', status, len(lines))

    def _retry_delay_sec(self):
        return min(self._backoff_sec, self.max_backoff_sec)

    def _increase_backoff(self):
        self._backoff_sec = min(self.max_backoff_sec, self._backoff_sec * 2.0)

    def _run(self):
        pending = []
        last_flush_at = time.monotonic()
        while not self._stop_event.is_set():
            timeout = max(0.1, self.flush_interval_sec - (time.monotonic() - last_flush_at))
            try:
                line = self.queue.get(timeout=timeout)
                pending.append(line)
                while len(pending) < self.batch_size:
                    try:
                        pending.append(self.queue.get_nowait())
                    except Empty:
                        break
            except Empty:
                pass

            should_flush = pending and (
                len(pending) >= self.batch_size or
                (time.monotonic() - last_flush_at) >= self.flush_interval_sec
            )
            if not should_flush:
                continue

            try:
                self._flush(pending)
                pending = []
                last_flush_at = time.monotonic()
            except Exception as err:
                dropped_count = len(pending)
                self._failed_flushes += 1
                self._dropped_points += dropped_count
                self._last_error = str(err)
                logger.error(
                    'telemetry flush failed count=%s: %s; dropping batch count=%s',
                    self._failed_flushes,
                    err,
                    dropped_count,
                )
                pending = []
                self._stop_event.wait(self._retry_delay_sec())
                self._increase_backoff()
                last_flush_at = time.monotonic()

        if pending:
            try:
                self._flush(pending)
            except Exception as err:
                self._failed_flushes += 1
                self._dropped_points += len(pending)
                logger.error('telemetry final flush failed: %s; dropping batch count=%s', err, len(pending))
