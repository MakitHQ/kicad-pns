#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "$0")/.." && pwd)"
BUILD_DIR="${BUILD_DIR:-$ROOT_DIR/build}"
ENV_DIR="${ENV_DIR:-$ROOT_DIR/.env}"
DIST_DIR="${DIST_DIR:-$ROOT_DIR/dist}"
PKG_NAME="kicad-pns-macos-arm64"
STAGE_DIR="$DIST_DIR/$PKG_NAME"
ARCHIVE="$DIST_DIR/$PKG_NAME.tar.gz"
SHA_FILE="$ARCHIVE.sha256"

BIN="$BUILD_DIR/kicad_pns/kicad-pns"
FRAMEWORKS_DIR="$BUILD_DIR/kicad/KiCad.app/Contents/Frameworks"
ENV_LIB_DIR="$ENV_DIR/lib"

if [ ! -x "$BIN" ]; then
    echo "ERROR: $BIN not found. Run ./scripts/build.sh first."
    exit 1
fi

echo "=== Staging relocatable macOS arm64 bundle ==="
mkdir -p "$DIST_DIR"
python3 "$ROOT_DIR/scripts/bundle_dylibs.py" "$BIN" "$FRAMEWORKS_DIR" "$ENV_LIB_DIR" "$STAGE_DIR"

echo "=== Adding GPL-3.0 legal files and metadata ==="
mkdir -p "$STAGE_DIR/legal"
cp "$ROOT_DIR/LICENSE" "$STAGE_DIR/legal/LICENSE.GPL-3.0.txt"
cp "$ROOT_DIR/patches/kicad-10.0.4-headless.patch" "$STAGE_DIR/legal/kicad-10.0.4-headless.patch"
cp "$ROOT_DIR/README.md" "$STAGE_DIR/README.md"
cat > "$STAGE_DIR/legal/NOTICE.txt" <<EOF
kicad-pns - Standalone Headless KiCad Push-and-Shove Router
License: GNU General Public License v3.0 (GPL-3.0)

Built from KiCad 10.0.4 (commit f7414d419cae5df2d00e7eaacb16fc0e803799bc)
with the minimal headless patch included in legal/kicad-10.0.4-headless.patch.

Source repository: kicad-pns
Target platform: macOS arm64 (Apple Silicon)
EOF

echo "=== Creating tarball & SHA-256 ==="
rm -f "$ARCHIVE" "$SHA_FILE"
COPYFILE_DISABLE=1 tar -czf "$ARCHIVE" -C "$DIST_DIR" "$PKG_NAME"
(cd "$DIST_DIR" && shasum -a 256 "$(basename "$ARCHIVE")" > "$(basename "$SHA_FILE")")
ls -lh "$ARCHIVE" "$SHA_FILE"
cat "$SHA_FILE"

echo "=== Isolated relocation verification ==="
VERIFY_DIR="$(mktemp -d /tmp/kicad-pns-verify.XXXXXX)"
VERIFY_HOME="$VERIFY_DIR/home"
VERIFY_OUT="$VERIFY_DIR/out"
mkdir -p "$VERIFY_HOME" "$VERIFY_OUT"
trap 'rm -rf "$VERIFY_DIR"' EXIT

tar -xzf "$ARCHIVE" -C "$VERIFY_DIR"
ISO_BIN="$VERIFY_DIR/$PKG_NAME/bin/kicad-pns"

echo "--- Running --version in clean env -i ---"
env -i HOME="$VERIFY_HOME" PATH="/usr/bin:/bin" "$ISO_BIN" --version

echo "--- Running full 21-check suite against relocated package in clean env ---"
env -i \
    HOME="$VERIFY_HOME" \
    PATH="/usr/bin:/bin" \
    KICAD_PNS_BIN="$ISO_BIN" \
    KICAD_PNS_OUT_DIR="$VERIFY_OUT" \
    /usr/bin/python3 "$ROOT_DIR/examples/full_test.py"

echo "=== Package verified cleanly: $ARCHIVE ==="
