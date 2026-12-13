#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
docker run --rm --network none -e OPENBLAS_NUM_THREADS=1 -v "$PWD:/lab" -w /lab --entrypoint bash pnc-x500:runtime -ec '
 python3 score.py "$@"
 python3 audit.py "$@"
 python3 report.py "$@"
' job "$@"
