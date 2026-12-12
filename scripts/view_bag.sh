#!/usr/bin/env bash
set -euo pipefail

echo "Open http://localhost:8080 in your browser:"
echo "  1. Layouts menu -> Import from file -> config/lichtblick_layout.json"
echo "  2. Drag & drop any .mcap file from artifacts/bags/"
exec docker run --rm -p 8080:8080 ghcr.io/lichtblick-suite/lichtblick:latest