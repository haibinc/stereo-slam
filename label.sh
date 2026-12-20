#!/bin/bash
# label.sh <scan-name> - open a saved scan's 3D map to add or edit object labels.
# Labels are saved to scans/<scan-name>/labels.json and are drawn on the camera picture by localize.sh.
set -u
PROJ="$(cd "$(dirname "$0")" && pwd)"; NAME="${1:?usage: ./label.sh <scan-name>}"; DIR="$PROJ/scans/$NAME"
[ -s "$DIR/cloud.bin" ] || { echo "No scans/$NAME/cloud.bin. Scans here: $(ls "$PROJ/scans" 2>/dev/null | tr '\n' ' ')"; exit 1; }
cp "$PROJ/viewer/viewer.html" "$DIR/"
[ -s "$DIR/meta.json" ] || echo '{"state":"map","version":1}' > "$DIR/meta.json"
pkill -f "[v]iewer_server.py .* 8091" 2>/dev/null
[ -z "${NO_OPEN:-}" ] && (sleep 1; open "http://localhost:8091/viewer.html") &
exec python3 "$PROJ/viewer/viewer_server.py" "$DIR" 8091
