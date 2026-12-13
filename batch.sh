#!/bin/bash
set -eu
cd "$(dirname "$0")"
group=${1:-test-$(date +%Y%m%d-%H%M%S)}
maps=${2:-"gates lsy"}
tags=${3:-"PID NMPC INDI GP-NMPC"}
[[ "$group" =~ ^[a-zA-Z0-9_-]+$ ]] || exit 1
mkdir -p runs
mkdir "runs/$group"
echo "runs/$group"
for map in $maps;do
 case "$map" in gates|lsy) ;; *) exit 2;; esac
 jobs=()
 for tag in $tags;do
  case "$tag" in PID|NMPC|INDI|GP-NMPC) ;; *) exit 2;; esac
  docker run --init -e X500_GZ_TIME="${X500_GZ_TIME:-1}" --rm --network none --shm-size 512m --name "x500-${group}-${map}-${tag}" -v "$PWD:/lab" -w /lab --entrypoint bash pnc-x500:runtime inside.sh "$map" "$tag" "$group" >"runs/$group/${map}_$tag.log" 2>&1 &
  jobs+=($!)
 done
 for j in "${jobs[@]}"; do wait "$j" || echo "Check flight logs";done
done
