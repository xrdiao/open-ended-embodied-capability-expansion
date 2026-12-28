#!/bin/bash
set -eu
umask 077
cd "$(dirname "$(realpath "$0")")"
test -s FROZEN
for n in P01 P02 P03; do
 sha256sum -c --quiet SHA256SUMS
 test ! -e runs/"$n"
 echo "$n $(date -u -Is) start"
 ./isolate.sh "$n" >"logs/$n.log" 2>&1
 echo "$n $(date -u -Is) end"
done
date -u -Is >logs/all-closed
