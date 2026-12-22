#!/bin/bash
# Usage:
#   bash start.command                 technical console (connect from the page)
#   bash start.command --demo          show page for an audience
#   bash start.command --demo radxa@192.168.1.50   connect first, then show page
#   bash start.command radxa@192.168.1.50          connect first, technical console
cd -- "$(dirname -- "$0")" || exit 1
demo=0; target=""
for arg in "$@"; do
  case "$arg" in
    --demo) demo=1 ;;
    *) target="$arg" ;;
  esac
done
args=(--feetech --open)
if [ "$demo" = 1 ]; then args+=(--demo); fi
if [ -n "$target" ]; then args+=(--ssh "$target"); else args+=(--dashboard); fi
exec python3 console.py "${args[@]}"
