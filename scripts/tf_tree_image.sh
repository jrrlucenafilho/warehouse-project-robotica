#!/usr/bin/env bash
# Generate the TF tree as an image (PNG + PDF), like the classic
# `ros2 run tf2_tools view_frames` output.
#
# Usage:
#   ./scripts/tf_tree_image.sh              # tf_tree_frames.png + .pdf
#   ./scripts/tf_tree_image.sh --open       # also opens the PNG
#   ./scripts/tf_tree_image.sh --wait=8     # listen longer
#   ./scripts/tf_tree_image.sh --output=/tmp/tf
set -eo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS="$ROOT"
if [ "$(basename "$(dirname "$ROOT")")" = "src" ]; then
  WS="$(dirname "$(dirname "$ROOT")")"
fi

if [ ! -f "$WS/install/setup.bash" ]; then
  echo "Ambiente nao compilado. Rode ./scripts/build.sh primeiro." >&2
  exit 1
fi

OUT="${OUT:-$WS/tf_tree_frames}"
WAIT="${WAIT:-5}"
OPEN=0
for arg in "$@"; do
  case "$arg" in
    --open) OPEN=1 ;;
    --wait=*) WAIT="${arg#*=}" ;;
    --output=*) OUT="${arg#*=}" ;;
    *) echo "Argumento desconhecido: $arg" >&2; exit 2 ;;
  esac
done

cd "$WS"
# ROS setup scripts reference variables that may be unset (COLCON_TRACE).
set +u
# shellcheck disable=SC1090
source "$WS/install/setup.bash"

ros2 run tf2_tools view_frames -t "$WAIT" -o "$OUT"

if [ ! -f "$OUT.pdf" ]; then
  echo "O PDF da arvore de TF nao foi gerado." >&2
  exit 1
fi

if command -v pdftoppm >/dev/null 2>&1; then
  pdftoppm -png -r 170 -singlefile "$OUT.pdf" "$OUT"
fi

echo ""
echo "PDF:   $OUT.pdf"
[ -f "$OUT.png" ] && echo "Imagem: $OUT.png"

if [ "$OPEN" = "1" ] && [ -f "$OUT.png" ]; then
  (xdg-open "$OUT.png" >/dev/null 2>&1 &) || true
fi
