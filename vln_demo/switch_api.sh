#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
DIRECTORY="$ROOT/.api_profiles"
case "${1:-status}" in
  old|legacy) PROFILE=legacy ;;
  plus|legacy-plus) PROFILE=legacy-plus ;;
  new|openai-ultrafast) PROFILE=openai-ultrafast ;;
  medium-fast|openai-medium-fast) PROFILE=openai-medium-fast ;;
  deepseek|deepseek-flash) PROFILE=deepseek-flash ;;
  ultrafast|lmu-com-ultrafast) PROFILE=lmu-com-ultrafast ;;
  fable|fable-max|lmu-fable-max) PROFILE=lmu-fable-max ;;
  fast|lmu-fast) PROFILE=lmu-fast ;;
  max-fast|lmu|lmu-max-fast) PROFILE=lmu-max-fast ;;
  expensive|max-fast-expensive|lmu-max-fast-expensive) PROFILE=lmu-max-fast-expensive ;;
  status)
    if [[ -f "$DIRECTORY/active" ]]; then
      cat "$DIRECTORY/active"
    else
      echo "legacy (.env)"
    fi
    exit 0
    ;;
  *) echo "Usage: bash switch_api.sh [old|plus|new|medium-fast|deepseek|ultrafast|fable|fast|max-fast|expensive|status]" >&2; exit 2 ;;
esac
if [[ ! -s "$DIRECTORY/$PROFILE.env" ]]; then
  echo "Local API profile is not configured: $PROFILE" >&2
  exit 1
fi
umask 077
TEMPORARY="$(mktemp "$DIRECTORY/.active.XXXXXX")"
trap 'rm -f -- "$TEMPORARY"' EXIT
printf '%s\n' "$PROFILE" > "$TEMPORARY"
mv -f -- "$TEMPORARY" "$DIRECTORY/active"
echo "API profile selected for the next Astra start: $PROFILE"
if [[ "$PROFILE" == "lmu-max-fast-expensive" ]]; then
  echo "API profile label: 更贵"
fi
