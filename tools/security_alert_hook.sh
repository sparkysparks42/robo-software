#!/usr/bin/env bash
# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

# Run detached by robot_support._security_emit_alert: IMAGE LABELS, with NTFY_SERVER and
# SECURITY_ALERT_NOTIFY (1/0) in the environment, plus NTFY_TOPIC/NTFY_TOKEN from robot.service.
set -euo pipefail
IMG_PATH="${1:-}"
NAMES="${2:-}"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
QUEUE_FILE="$REPO_ROOT/alerts/pending_alerts.jsonl"
mkdir -p "$(dirname "$QUEUE_FILE")"
if [[ -z "$IMG_PATH" || ! -f "$IMG_PATH" ]]; then
  exit 0
fi
NOTIFY="${SECURITY_ALERT_NOTIFY:-1}"
TS="$(date -Iseconds)"
printf '{"ts":"%s","image":"%s","names":"%s","notify":%s}\n' "$TS" "$IMG_PATH" "$NAMES" \
  "$([[ "$NOTIFY" == "1" ]] && echo true || echo false)" >> "$QUEUE_FILE"

if [[ "$NOTIFY" != "1" || -z "${NTFY_TOPIC:-}" || -z "${NTFY_SERVER:-}" ]]; then
  exit 0
fi
case "$NAMES" in
  *person*) WHAT="person" ;;
  *dog*) WHAT="dog" ;;
  faces=*) WHAT="face" ;;
  *) WHAT="alert" ;;
esac
ARGS=(--silent --show-error --fail --max-time 30 --upload-file "$IMG_PATH"
  -H "Filename: $(basename "$IMG_PATH")"
  -H "Title: $(hostname): $WHAT"
  -H "Message: $NAMES"
  -H "Tags: rotating_light")
if [[ -n "${NTFY_TOKEN:-}" ]]; then
  ARGS+=(-H "Authorization: Bearer $NTFY_TOKEN")
fi
if ! curl "${ARGS[@]}" "${NTFY_SERVER%/}/$NTFY_TOPIC" > /dev/null; then
  echo "security alert hook: ntfy send failed for $IMG_PATH" >&2
fi
