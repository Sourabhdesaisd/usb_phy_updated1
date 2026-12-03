#!/bin/sh
# Require an Xcelium/UVM clean summary or a standalone unit-test pass marker.
set -eu
[ "$#" -eq 2 ] || { echo 'Usage: check_log.sh LOG UVM|MARKER' >&2; exit 2; }
log=$1
mode=$2
[ -f "$log" ] || { echo "Missing log: $log" >&2; exit 2; }
if grep -Eq '\*([EF]),' "$log"; then
  echo "Xcelium error or fatal in $log" >&2; exit 1
fi
if [ "$mode" = UVM ]; then
  awk '
    /^[[:space:]]*UVM_ERROR[[:space:]]*:[[:space:]]*[0-9]+[[:space:]]*$/ { e=$NF; es=1 }
    /^[[:space:]]*UVM_FATAL[[:space:]]*:[[:space:]]*[0-9]+[[:space:]]*$/ { f=$NF; fs=1 }
    END {
      if (!es || !fs) { print "Missing final UVM summary" > "/dev/stderr"; exit 2 }
      if (e != 0 || f != 0) { print "UVM errors or fatals reported" > "/dev/stderr"; exit 1 }
      print "UVM summary reports zero errors and fatals; review test scope."
    }' "$log"
else
  grep -Fq "$mode" "$log" || { echo "Missing pass marker: $mode" >&2; exit 1; }
  echo "Pass marker present: $mode"
fi
