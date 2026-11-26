#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-2.0
#
# Creates the Kleaf workspace that LineageOS' kernel.mk ("kernel platform" mode,
# TARGET_KERNEL_PLATFORM_TARGET) expects at   $LINEAGE_ROOT/kernel/platform/kernel-6.12
#
# kernel.mk runs   ./tools/bazel run //common/X6837:X6837_dist  from that directory, so it needs
# the usual Kleaf workspace layout (tools/ build/ prebuilts/ external/ ...) with this kernel tree
# at  common/ . The toolchain parts are taken from an existing android16-6.12 Kleaf checkout
# (KLEAF_ROOT, default ~/6.12); only symlinks are created, nothing is copied.
#
#   $LINEAGE_ROOT/kernel/X6837                       this tree (android_kernel_infinix_X6837)
#   $LINEAGE_ROOT/kernel/platform/kernel-6.12/
#       common            -> ../../X6837
#       build prebuilts external ... -> $KLEAF_ROOT/<same>
#       tools/bazel       -> ../build/kernel/kleaf/bazel.sh
#       MODULE.bazel, WORKSPACE.bzlmod -> build/kernel/kleaf/bzlmod/...
#
# Usage: X6837/scripts/setup_lineage_workspace.sh [--force]
set -euo pipefail

SRC="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
LINEAGE_ROOT="${LINEAGE_ROOT:-/ssd/lineage-24.0}"
KLEAF_ROOT="${KLEAF_ROOT:-$HOME/6.12}"
KVER="${KVER:-6.12}"
WS="$LINEAGE_ROOT/kernel/platform/kernel-$KVER"
force=0; [ "${1:-}" = "--force" ] && force=1

die() { echo "error: $*" >&2; exit 1; }
[ -d "$KLEAF_ROOT/build/kernel/kleaf" ] || die "KLEAF_ROOT=$KLEAF_ROOT is not a Kleaf workspace"
[ "$(readlink -f "$SRC")" = "$(readlink -f "$LINEAGE_ROOT/kernel/X6837")" ] ||
  die "this tree must live at $LINEAGE_ROOT/kernel/X6837 (it is at $SRC)"

if [ -e "$WS" ] && [ "$force" = 0 ]; then
  echo "$WS already exists (use --force to recreate)"; exit 0
fi
rm -rf "$WS"
mkdir -p "$WS/tools"

# kernel tree (relative, so the Lineage tree stays relocatable)
ln -s ../../X6837 "$WS/common"

# toolchain / bazel rules shared with the Kleaf checkout
for d in build prebuilts external common-modules bootable system test; do
  [ -e "$KLEAF_ROOT/$d" ] && ln -s "$KLEAF_ROOT/$d" "$WS/$d"
done
ln -s ../build/kernel/kleaf/bazel.sh "$WS/tools/bazel"
for t in "$KLEAF_ROOT"/tools/*; do
  n="$(basename "$t")"; [ "$n" = bazel ] || ln -s "$t" "$WS/tools/$n"
done
ln -s build/kernel/kleaf/bzlmod/bazel.MODULE.bazel "$WS/MODULE.bazel"
ln -s build/kernel/kleaf/bzlmod/bazel.WORKSPACE.bzlmod "$WS/WORKSPACE.bzlmod"

echo "created $WS"
ls -la "$WS"
