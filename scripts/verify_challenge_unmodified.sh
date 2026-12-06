#!/usr/bin/env bash
# Verify that the challenge package (the exam) matches the teacher's upstream.
#
# Usage:
#   ./scripts/verify_challenge_unmodified.sh              # offline: pinned upstream baseline
#   ./scripts/verify_challenge_unmodified.sh --upstream   # live: clone upstream and compare
#   ./scripts/verify_challenge_unmodified.sh --upstream=/path/to/clone
#
# config/challenge.yaml is the team configuration file (the teacher instructs
# teams to edit it), so it is excluded from the byte comparison.  With
# --upstream it is still validated: only the documented keys may differ.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PKG="$ROOT/src/warehouse_task_challenge"
BASELINE="$ROOT/docs/checksums_original.sha256"
UPSTREAM_URL="${UPSTREAM_URL:-https://github.com/davihdsantos/warehouse_task_challenge.git}"
UPSTREAM_REF="${UPSTREAM_REF:-main}"
TEAM_CONFIG="config/challenge.yaml"

UPSTREAM_ARG=""
for arg in "$@"; do
  case "$arg" in
    --upstream) UPSTREAM_ARG="__default__" ;;
    --upstream=*) UPSTREAM_ARG="${arg#*=}" ;;
    -h|--help) sed -n '2,13p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
    *) echo "Argumento desconhecido: $arg" >&2; exit 2 ;;
  esac
done

if [ ! -f "$PKG/package.xml" ]; then
  echo "Pacote do desafio nao encontrado em $PKG" >&2
  exit 1
fi

pkg_version() {
  sed -n 's:.*<version>\([^<]*\)</version>.*:\1:p' "$1" | head -n1
}

PKG_VERSION="$(pkg_version "$PKG/package.xml")"
BASE_URL=""
BASE_REF=""
BASE_COMMIT=""
BASE_VERSION=""

if [ -f "$BASELINE" ]; then
  BASE_URL="$(sed -n 's/^# Upstream: *//p' "$BASELINE" | head -n1)"
  BASE_REF="$(sed -n 's/^# Branch: *//p' "$BASELINE" | head -n1)"
  BASE_COMMIT="$(sed -n 's/^# Commit: *//p' "$BASELINE" | head -n1)"
  BASE_VERSION="$(sed -n 's/^# Version: *//p' "$BASELINE" | head -n1)"
fi

# ---------------------------------------------------------------------------
# Offline mode: compare the package with the pinned upstream baseline.
# ---------------------------------------------------------------------------
if [ -z "$UPSTREAM_ARG" ]; then
  if [ ! -f "$BASELINE" ]; then
    echo "Baseline ausente: $BASELINE" >&2
    echo "Rode ./scripts/update_upstream_baseline.sh para gerar o baseline." >&2
    exit 1
  fi

  if [ -n "$BASE_VERSION" ] && [ "$BASE_VERSION" != "$PKG_VERSION" ]; then
    cat >&2 <<EOF
O pacote do desafio nao corresponde ao baseline.
  baseline: versao $BASE_VERSION (${BASE_URL:-upstream} ${BASE_COMMIT:-?})
  pacote:   versao $PKG_VERSION

A versao do professor mudou. Gere o baseline novo com:
  ./scripts/update_upstream_baseline.sh
EOF
    exit 2
  fi

  ( cd "$PKG" && sha256sum -c "$BASELINE" )
  echo "OK: pacote do desafio identico ao upstream ${BASE_URL:-?} @ ${BASE_COMMIT:-?} (v$PKG_VERSION)."
  echo "    $TEAM_CONFIG: excluido do checksum (configuracao da equipe)."
  exit 0
fi

# ---------------------------------------------------------------------------
# Live mode: compare directly with a clone of the teacher's repository.
# ---------------------------------------------------------------------------
TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT

if [ "$UPSTREAM_ARG" = "__default__" ]; then
  echo "Clonando $UPSTREAM_URL ($UPSTREAM_REF)..."
  git clone --quiet --depth 1 --branch "$UPSTREAM_REF" "$UPSTREAM_URL" "$TMP/upstream"
  UP="$TMP/upstream"
else
  UP="$(cd "$UPSTREAM_ARG" && pwd)"
  if [ ! -f "$UP/package.xml" ]; then
    echo "Upstream invalido (sem package.xml): $UP" >&2
    exit 1
  fi
fi

UP_VERSION="$(pkg_version "$UP/package.xml")"
UP_COMMIT="$(git -C "$UP" rev-parse --short=7 HEAD 2>/dev/null || echo '?')"

if [ "$UP_VERSION" != "$PKG_VERSION" ]; then
  cat >&2 <<EOF
Versoes diferentes:
  upstream: $UP_VERSION (commit $UP_COMMIT)
  pacote:   $PKG_VERSION

O professor publicou uma versao nova. Atualize o pacote e o baseline:
  ./scripts/update_upstream_baseline.sh
EOF
  exit 2
fi

list_files() {
  ( cd "$1" && find . -type f \
      ! -path './.git/*' ! -path '*/__pycache__/*' ! -name '*.pyc' \
      ! -path "./$TEAM_CONFIG" -print \
    | sed 's|^\./||' | sort )
}

list_files "$UP" > "$TMP/up.txt"
list_files "$PKG" > "$TMP/local.txt"

if ! diff -u "$TMP/up.txt" "$TMP/local.txt" > "$TMP/structure.diff"; then
  echo "Estrutura de arquivos diferente do upstream (upstream -> pacote):" >&2
  cat "$TMP/structure.diff" >&2
  exit 1
fi

STATUS=0
while IFS= read -r file; do
  if ! cmp -s "$UP/$file" "$PKG/$file"; then
    echo "DIFERENTE: $file" >&2
    STATUS=1
  fi
done < "$TMP/up.txt"

# challenge.yaml is the team configuration: same keys as upstream, and only the
# documented keys may hold different values.
if ! python3 - "$UP/$TEAM_CONFIG" "$PKG/$TEAM_CONFIG" <<'PY'
import sys

import yaml

allowed = {
    ("challenge", "robot_name"),
    ("challenge", "require_plan_submission"),
    ("dynamic_event", "enabled"),
}


def flatten(node, prefix=()):
    if isinstance(node, dict):
        out = {}
        for key, value in node.items():
            out.update(flatten(value, prefix + (str(key),)))
        return out
    return {prefix: node}


with open(sys.argv[1], encoding="utf-8") as handle:
    upstream = flatten(yaml.safe_load(handle))
with open(sys.argv[2], encoding="utf-8") as handle:
    local = flatten(yaml.safe_load(handle))

missing = sorted(set(upstream) - set(local))
extra = sorted(set(local) - set(upstream))
if missing or extra:
    for key in missing:
        print("FALTA em %s: %s" % (sys.argv[2], ".".join(key)), file=sys.stderr)
    for key in extra:
        print("CHAVE EXTRA em %s: %s" % (sys.argv[2], ".".join(key)), file=sys.stderr)
    sys.exit(1)

diffs = {key for key in upstream if upstream[key] != local[key]}
unexpected = sorted(diffs - allowed)
for key in unexpected:
    print("DIFERENTE (nao permitido): %s: %r -> %r"
          % (".".join(key), upstream[key], local[key]), file=sys.stderr)
for key in sorted(diffs & allowed):
    print("INFO: configuracao da equipe: %s = %r" % (".".join(key), local[key]))
sys.exit(1 if unexpected else 0)
PY
then
  STATUS=1
fi

if [ "$STATUS" -ne 0 ]; then
  echo "FALHOU: o pacote do desafio difere do upstream $UP_COMMIT (v$UP_VERSION)." >&2
  exit 1
fi

echo "OK: pacote do desafio identico ao upstream ${UPSTREAM_URL} @ ${UP_COMMIT} (v$UP_VERSION)."
echo "    $TEAM_CONFIG: mesmas chaves; apenas os valores da equipe foram alterados."
