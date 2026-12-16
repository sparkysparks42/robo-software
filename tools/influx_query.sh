#!/usr/bin/env bash
# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

set -euo pipefail

INFLUX_URL="${INFLUX_URL:-http://127.0.0.1:8086}"
INFLUX_ORG="${INFLUX_ORG:-}"
INFLUX_BUCKET="${INFLUX_BUCKET:-robot-telemetry}"
INFLUX_TOKEN="${INFLUX_TOKEN:-}"
OUTPUT="${OUTPUT:-table}"

usage() {
  cat <<USAGE
Usage:
  $0 <name|flux-query> [window]

Named queries:
  imu | encoders | runtime | tof | measurements | health

Examples:
  $0 imu -5m
  $0 encoders -30m
  $0 runtime -1h
  $0 'from(bucket:"robot-telemetry") |> range(start: -10m) |> limit(n: 10)'

Environment:
  INFLUX_TOKEN   required
  INFLUX_URL     default: http://127.0.0.1:8086
  INFLUX_ORG     required
  INFLUX_BUCKET  default: robot-telemetry
  OUTPUT         table|csv (default: table)
USAGE
}

if [[ -z "${INFLUX_TOKEN}" || -z "${INFLUX_ORG}" ]]; then
  echo "ERROR: set INFLUX_TOKEN and INFLUX_ORG in your environment first" >&2
  exit 1
fi

if [[ $# -lt 1 ]]; then
  usage
  exit 1
fi

NAME="$1"
WINDOW="${2:--10m}"

build_query() {
  case "$NAME" in
    imu)
      echo "from(bucket:\"${INFLUX_BUCKET}\") |> range(start: ${WINDOW}) |> filter(fn: (r) => r._measurement == \"imu\") |> limit(n: 200)"
      ;;
    encoders)
      echo "from(bucket:\"${INFLUX_BUCKET}\") |> range(start: ${WINDOW}) |> filter(fn: (r) => r._measurement == \"encoders\") |> limit(n: 200)"
      ;;
    runtime)
      echo "from(bucket:\"${INFLUX_BUCKET}\") |> range(start: ${WINDOW}) |> filter(fn: (r) => r._measurement == \"robot_runtime\") |> limit(n: 200)"
      ;;
    tof)
      echo "from(bucket:\"${INFLUX_BUCKET}\") |> range(start: ${WINDOW}) |> filter(fn: (r) => r._measurement == \"tof_range\") |> limit(n: 200)"
      ;;
    measurements)
      echo "from(bucket:\"${INFLUX_BUCKET}\") |> range(start: ${WINDOW}) |> keep(columns: [\"_measurement\"]) |> distinct(column: \"_measurement\")"
      ;;
    health)
      echo "from(bucket:\"${INFLUX_BUCKET}\") |> range(start: ${WINDOW}) |> group(columns: [\"_measurement\", \"_field\"]) |> last()"
      ;;
    *)
      echo "$NAME"
      ;;
  esac
}

QUERY="$(build_query)"

JSON_PAYLOAD="$(python3 - "$QUERY" <<'PY'
import json, sys
print(json.dumps({"query": sys.argv[1]}))
PY
)"

CSV="$({
  printf '%s\n' "$JSON_PAYLOAD" | curl -fsS "${INFLUX_URL}/api/v2/query?org=${INFLUX_ORG}" \
    -H "Authorization: Token ${INFLUX_TOKEN}" \
    -H "Content-Type: application/json" \
    -H "Accept: application/csv" \
    --data-binary @-
} )"

if [[ "${OUTPUT}" == "csv" ]]; then
  printf '%s\n' "$CSV"
  exit 0
fi

printf '%s\n' "$CSV" | python3 - <<'PY'
import csv, io, sys
raw = sys.stdin.read().strip()
if not raw:
    print('(no rows)')
    raise SystemExit(0)
rows = list(csv.reader(io.StringIO(raw)))
if not rows:
    print('(no rows)')
    raise SystemExit(0)
headers = None
body = []
for r in rows:
    if not r:
        continue
    if r[0].startswith('#'):
        continue
    if headers is None:
        headers = r
    else:
        body.append(r)
if headers is None:
    print('(no rows)')
    raise SystemExit(0)
keep = [i for i, h in enumerate(headers) if h not in ('result', 'table', '_start', '_stop')]
headers = [headers[i] for i in keep]
body = [[r[i] if i < len(r) else '' for i in keep] for r in body]
if not body:
    print('(no rows)')
    raise SystemExit(0)
widths = [len(h) for h in headers]
for r in body:
    for i, cell in enumerate(r):
        widths[i] = min(max(widths[i], len(cell)), 48)
def clip(s, w):
    return s if len(s) <= w else s[:w-1] + '…'
print(' | '.join(clip(h, widths[i]).ljust(widths[i]) for i, h in enumerate(headers)))
print('-+-'.join('-' * widths[i] for i in range(len(headers))))
for r in body[:80]:
    print(' | '.join(clip(cell, widths[i]).ljust(widths[i]) for i, cell in enumerate(r)))
if len(body) > 80:
    print(f'... ({len(body)-80} more rows)')
PY
