#!/usr/bin/env bash
cd "$(dirname "$0")"
echo 'Open http://127.0.0.1:8765/label_tool.html in your browser (Ctrl+C to stop)'
python3 -m http.server 8765 --bind 127.0.0.1
