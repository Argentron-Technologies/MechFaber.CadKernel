#!/usr/bin/env bash
#
# Copies a flattened Linux native stage onto the Windows tree.
#
# THIS EXISTS BECAUSE OF AN INCIDENT. The previous version of this step was an
# inline `wsl.exe -- bash -c "rm -rf \"$D\"/*"`. The CALLING shell expanded $D
# before wsl.exe saw it, so the command that actually ran was:
#
#     rm -rf /*
#
# It executed as an unprivileged user, so system paths were refused, but it
# emptied the entire home directory -- the synced source, the built OCCT install,
# and the .NET SDK.
#
# Three rules are enforced below, and none of them are optional:
#
#   1. SCRIPT FILE, never an inline command. Inline variables are expanded by the
#      calling shell; in a file they are expanded by the shell that runs them.
#   2. ${VAR:?} on every path used in a delete. An unset or empty variable aborts
#      the script instead of expanding to nothing.
#   3. The destination is PATTERN-CHECKED before anything is removed. A path that
#      does not look like an artifacts/native/<rid> directory is refused outright.
#
# Usage: bash publish-stage-to-windows.sh <rid> [MechFaber.CadKernel.OCCT-dir-on-windows]

set -euo pipefail

RID="${1:?usage: publish-stage-to-windows.sh <rid> [MechFaber.CadKernel.OCCT-dir-on-windows]}"
# Default: this script's own MechFaber.CadKernel.OCCT folder (run from /mnt/d under WSL).
WIN_REPO="${2:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}"

SRC="${HOME:?}/occt-build/mechfaber/artifacts/native-flat/${RID:?}"
DEST="${WIN_REPO:?}/artifacts/native/${RID:?}"

# --- rule 3: refuse a destination that is not what we expect ---------------
case "$DEST" in
  */artifacts/native/*)
    ;;
  *)
    echo "REFUSING: destination does not look like an artifacts/native path: $DEST" >&2
    exit 1
    ;;
esac

# Guard against a suspiciously short path even if the pattern somehow matched.
if [ "${#DEST}" -lt 20 ]; then
  echo "REFUSING: destination path implausibly short: $DEST" >&2
  exit 1
fi

if [ ! -d "$SRC" ]; then
  echo "No flattened stage at $SRC" >&2
  echo "Run flatten-linux-stage.sh $RID first." >&2
  exit 1
fi

# Refuse to publish an empty stage: that would quietly leave the package with no
# natives for this RID.
count=$(find "$SRC" -maxdepth 1 -type f | wc -l)
if [ "$count" -eq 0 ]; then
  echo "REFUSING: $SRC contains no files" >&2
  exit 1
fi

mkdir -p "$DEST"

echo "==> Publishing $count files"
echo "    from $SRC"
echo "    to   $DEST"

# Delete FILES ONLY, inside the validated directory, never the directory itself
# and never recursively. -maxdepth 1 keeps this from reaching anywhere unexpected.
find "$DEST" -maxdepth 1 -type f -delete

# Any symlink left by an older run: Windows cannot remove those, so clear them here.
find "$DEST" -maxdepth 1 -type l -delete

cp "$SRC"/* "$DEST"/

published=$(find "$DEST" -maxdepth 1 -type f | wc -l)
links=$(find "$DEST" -maxdepth 1 -type l | wc -l)

echo "    published $published files, $links symlinks (must be 0)"

if [ "$links" -ne 0 ]; then
  echo "REFUSING to report success: symlinks reached the Windows tree" >&2
  exit 1
fi
