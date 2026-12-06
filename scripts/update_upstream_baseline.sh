#!/usr/bin/env bash
# Regenerate docs/checksums_original.sha256 from the teacher's upstream repo.
#
# Usage:
#   ./scripts/update_upstream_baseline.sh
#   ./scripts/update_upstream_baseline.sh --ref=main
#   UPSTREAM_URL=git@github.com:davihdsantos/warehouse_task_challenge.git \
#     ./scripts/update_upstream_baseline.sh
#
# The baseline records the upstream repository, commit and package version, so
# verify_challenge_unmodified.sh can prove the challenge package (the exam) is
# byte-identical to what the teacher published.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BASELINE="$ROOT/docs/checksums_original.sha256"
UPSTREAM_URL="${UPSTREAM_URL:-https://github.com/davihdsantos/warehouse_task_challenge.git}"
UPSTREAM_REF="${UPSTREAM_REF:-main}"
TEAM_CONFIG="config/challenge.yaml"

for arg in "$@"; do
  case "$arg" in
    --ref=*) UPSTREAM_REF="${arg#*=}" ;;
    --url=*) UPSTREAM_URL="${arg#*=}" ;;
    -h|--help) sed -n '2,13p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
    *) echo "Argumento desconhecido: $arg" >&2; exit 2 ;;
  esac
done

TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT

echo "Clonando $UPSTREAM_URL ($UPSTREAM_REF)..."
git clone --quiet --depth 1 --branch "$UPSTREAM_REF" "$UPSTREAM_URL" "$TMP/upstream"

UP="$TMP/upstream"
COMMIT="$(git -C "$UP" rev-parse --short=7 HEAD)"
VERSION="$(sed -n 's:.*<version>\([^<]*\)</version>.*:\1:p' "$UP/package.xml" | head -n1)"
TODAY="$(date +%Y-%m-%d)"

# Every upstream file except Python caches and the team configuration file.
( cd "$UP" && find . -type f \
    ! -path './.git/*' ! -path '*/__pycache__/*' ! -name '*.pyc' \
    ! -path "./$TEAM_CONFIG" -print \
  | sed 's|^\./||' | sort > "$TMP/files" )

[ -s "$TMP/files" ] || { echo "Nenhum arquivo encontrado no upstream." >&2; exit 1; }

{
  echo "# Upstream: $UPSTREAM_URL"
  echo "# Branch: $UPSTREAM_REF"
  echo "# Commit: $COMMIT"
  echo "# Version: $VERSION"
  echo "# Generated: $TODAY"
  echo "# Excluded: $TEAM_CONFIG (configuracao da equipe, validada por verify_challenge_unmodified.sh)"
  ( cd "$UP" && xargs -d '\n' sha256sum -- < "$TMP/files" )
} > "$BASELINE"

COUNT="$(wc -l < "$TMP/files")"
echo "Baseline atualizado: $BASELINE"
echo "  upstream: $UPSTREAM_URL ($UPSTREAM_REF)"
echo "  commit:   $COMMIT"
echo "  versao:   $VERSION"
echo "  arquivos: $COUNT (+ $TEAM_CONFIG excluido)"
