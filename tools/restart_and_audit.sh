#!/usr/bin/env bash
# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

set -euo pipefail

SERVICE=robot.service
WINDOW_SEC=${1:-120}
WATCH_SEC=${2:-45}

systemctl --user restart "$SERVICE"
sleep 3

START_TS=$(systemctl --user show "$SERVICE" -p ActiveEnterTimestamp --value || true)
if [[ -z "${START_TS}" ]]; then
  START_TS="${WINDOW_SEC} seconds ago"
fi

echo "=== status ==="
systemctl --user --no-pager --full status "$SERVICE" | sed -n 1,30p

echo "=== live log watch (${WATCH_SEC}s; started ${START_TS}) ==="
timeout "${WATCH_SEC}" journalctl --user -u "$SERVICE" --since "${START_TS}" -f --no-pager || true

echo "=== error scan (${WINDOW_SEC}s window) ==="
journalctl --user -u "$SERVICE" --since "${WINDOW_SEC} seconds ago" --no-pager \
  | egrep -i "traceback|exception|error|failed|nameerror|filenotfound|audio init failed" || true

echo "=== recent key runtime lines ==="
journalctl --user -u "$SERVICE" --since "${WINDOW_SEC} seconds ago" --no-pager \
  | egrep -i "audio init|audio thread|command received|state transition|metrics loop_hz" | tail -n 60 || true
