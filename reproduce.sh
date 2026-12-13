#!/bin/bash
# Run both maps, then produce the metrics and a standalone viewer without replacing the baseline report.
set -eo pipefail
cd "$(dirname "$0")"
group="rerun-$(date +%Y%m%d-%H%M%S)"
bash batch.sh "$group"
docker run --rm --network none -e OPENBLAS_NUM_THREADS=1 -v "$PWD:/lab" -w /lab --entrypoint bash pnc-x500:runtime -ec '
 python3 score.py "$1"
 python3 audit.py "$1"
 REPORT_DIR="runs/$1" python3 report.py "$1"
' job "$group"
echo "Open runs/$group/index.html"
