#!/usr/bin/env bash
set -euo pipefail
umask 077
cd "$(dirname "$(realpath "$0")")/runner"
exec 9>dispatch/launch.lock
flock -n 9 || { echo "Launch already in progress"; exit 1; }
sha256sum -c manifest.sha256 >/dev/null
(cd .. && sha256sum -c --quiet RELEASE.sha256)
unit="oce-lihe-$(printf %s "$PWD" | sha256sum | cut -c1-14)"
if test -s dispatch/BATCH_TERMINAL.json; then
  cat dispatch/BATCH_TERMINAL.json
  exit 0
fi
if systemctl --user is-active --quiet "$unit"; then
  echo "Batch already active"
  cat dispatch/pause.json 2>/dev/null || cat dispatch/background.json
  exit 0
fi
/usr/bin/python3 -B background.py health
systemd-run --user --unit="$unit" --collect -p "WorkingDirectory=$PWD" \
 -p Environment=PYTHONUNBUFFERED=1 -p "Environment=PATH=$HOME/.local/bin:/usr/local/bin:/usr/bin:/bin" -p RuntimeMaxSec=48h \
 /usr/bin/python3 -Bu "$PWD/background.py"
sleep 2
systemctl --user is-active "$unit"
cat dispatch/background.json
echo "Queue accepted. Only *.running.json confirms the first device receipt."
