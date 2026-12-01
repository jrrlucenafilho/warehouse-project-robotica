#!/usr/bin/env bash
# Verify that the original challenge package was not modified.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT/src/warehouse_task_challenge"
sha256sum -c "$ROOT/docs/checksums_original.sha256"
echo "OK: o pacote original esta identico ao commit 866d0e0 (fontes)."
