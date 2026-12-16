#!/usr/bin/env bash
set -euo pipefail

PORT="${PORT:-8080}"
LAYOUT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)/config/lichtblick_layout.json"

if [[ ! -f "$LAYOUT" ]]; then
  echo "Layout file not found: $LAYOUT" >&2
  exit 1
fi

echo "Open http://localhost:${PORT} in your browser."
echo "  - If a previous blank layout appears, use a private window once or clear site data for localhost:${PORT}."
echo "  - Drag & drop any .mcap file from artifacts/bags/ onto the tab."

exec docker run --rm -p "${PORT}:8080" \
  -v "${LAYOUT}:/lichtblick/default-layout.json:ro" \
  -v "${LAYOUT}:/foxglove/default-layout.json:ro" \
  ghcr.io/lichtblick-suite/lichtblick:latest