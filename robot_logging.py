# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

from __future__ import annotations

import builtins
import logging
import sys
from dataclasses import dataclass
from pathlib import Path

TELEMETRY_LEVEL = 15
logging.addLevelName(TELEMETRY_LEVEL, "TELEMETRY")


@dataclass(frozen=True)
class LoggingSettings:
    errors: bool = True
    warnings: bool = True
    info: bool = True
    telemetry: bool = True
    debug: bool = False


class RoboLogger:
    def __init__(self, component: str):
        self.component = str(component)
        self._logger = logging.getLogger(f"robo.{self.component}")

    def _emit(self, category: str, level: int, enabled: bool, message: str, *args, exc_info=False):
        if not enabled:
            return
        extra = {"robot_category": category, "robot_component": self.component}
        self._logger.log(level, str(message), *args, extra=extra, exc_info=exc_info)

    def error(self, message: str, *args, exc_info=False):
        self._emit("error", logging.ERROR, _SETTINGS.errors, message, *args, exc_info=exc_info)

    def warning(self, message: str, *args, exc_info=False):
        self._emit("warning", logging.WARNING, _SETTINGS.warnings, message, *args, exc_info=exc_info)

    def info(self, message: str, *args, exc_info=False):
        self._emit("info", logging.INFO, _SETTINGS.info, message, *args, exc_info=exc_info)

    def debug(self, message: str, *args, exc_info=False):
        self._emit("debug", logging.DEBUG, _SETTINGS.debug, message, *args, exc_info=exc_info)

    def telemetry(self, message: str, *args, exc_info=False):
        self._emit("telemetry", TELEMETRY_LEVEL, _SETTINGS.telemetry, message, *args, exc_info=exc_info)


class _RobotFormatter(logging.Formatter):
    def format(self, record: logging.LogRecord) -> str:
        category = getattr(record, "robot_category", record.levelname.lower())
        component = getattr(record, "robot_component", record.name)
        record.robot_prefix = f"[{category.upper()}][{component}]"
        return super().format(record)


_CONFIGURED = False
_SETTINGS = LoggingSettings()
_ORIGINAL_PRINT = builtins.print
_PRINT_BRIDGE_INSTALLED = False


def configure_logging(settings: LoggingSettings | None = None):
    global _CONFIGURED, _SETTINGS
    _SETTINGS = settings or LoggingSettings()

    root = logging.getLogger()
    root.setLevel(logging.NOTSET)

    # Third-party loggers inherit root's NOTSET (= process everything) unless given their own
    # level, so a library's own DEBUG/INFO chatter reaches our handler exactly like our own
    # messages do. picamera2 logs one "Execute job" line per capture_array() call at DEBUG --
    # harmless at the old ~1 capture/behavior-loop rate, but genuine spam once the vision process
    # (stage 4, PROC_VISION_PROCESS) captures continuously at up to VISION_PUBLISH_HZ. Setting the
    # parent "picamera2" logger covers its children too (e.g. "picamera2.picamera2") since they
    # have no level of their own and walk up to find this one. WARNING still surfaces anything that
    # actually matters (camera init failures, etc.), just not the per-frame bookkeeping.
    logging.getLogger("picamera2").setLevel(logging.WARNING)

    formatter = _RobotFormatter(fmt="%(robot_prefix)s %(message)s")

    if not _CONFIGURED:
        handler = logging.StreamHandler(sys.stdout)
        handler.setFormatter(formatter)
        root.handlers.clear()
        root.addHandler(handler)
        _CONFIGURED = True
    else:
        for handler in root.handlers:
            handler.setFormatter(formatter)


def get_logger(component: str) -> RoboLogger:
    return RoboLogger(component)


def _component_from_frame(frame) -> str:
    module_name = frame.f_globals.get("__name__")
    if module_name and module_name not in {"__main__", "builtins"}:
        return str(module_name).replace(".", "/")
    file_path = frame.f_globals.get("__file__")
    if file_path:
        file_path = str(file_path)
        if "/robosrc/" in file_path:
            rel = file_path.split("/robosrc/", 1)[1]
            return str(Path(rel).with_suffix(""))
        return Path(file_path).stem
    return "print"


def _classify_print_message(message: str) -> str:
    low = message.strip().lower()
    if not low:
        return "info"
    warning_tokens = (" warning", "unavailable", " disabled", " skipped")
    if low.startswith("[warning]") or any(token in low for token in warning_tokens):
        return "warning"
    error_tokens = (" error", "error ", "failed", "exception", "traceback")
    if low.startswith("[error]") or any(token in low for token in error_tokens):
        return "error"
    telemetry_prefixes = (
        "imu ",
        "enc ",
        "proximity ",
        "metrics ",
        "event ",
        "mapping ",
        "vl53l5cx sample",
        "distance = ",
        "dist = ",
        "angle = ",
        "line result = ",
        "rows = ",
        "box deets = ",
        "prediction = ",
    )
    if low.startswith(telemetry_prefixes) or any(
        token in low
        for token in (
            " travel_cm=",
            " heading_delta_deg=",
            " distance_cm=",
            " left_ticks=",
            " right_ticks=",
            " avg_in=",
            " progress_in=",
        )
    ):
        return "telemetry"
    if low.startswith("[info]"):
        return "info"
    return "info"


def install_print_bridge():
    global _PRINT_BRIDGE_INSTALLED
    if _PRINT_BRIDGE_INSTALLED:
        return

    def bridged_print(*args, sep=" ", end="\n", file=None, flush=False):
        if file not in (None, sys.stdout, sys.stderr):
            return _ORIGINAL_PRINT(*args, sep=sep, end=end, file=file, flush=flush)
        message = sep.join(str(arg) for arg in args)
        if end and end != "\n":
            message += end.rstrip("\n")
        message = message.rstrip("\n")
        if not message:
            return
        try:
            frame = sys._getframe(1)
            component = _component_from_frame(frame)
            category = _classify_print_message(message)
            logger = get_logger(component)
            getattr(logger, category)("%s", message)
            if flush:
                for handler in logging.getLogger().handlers:
                    try:
                        handler.flush()
                    except Exception:
                        pass
        except Exception:
            _ORIGINAL_PRINT(*args, sep=sep, end=end, file=file, flush=flush)

    builtins.print = bridged_print
    _PRINT_BRIDGE_INSTALLED = True
