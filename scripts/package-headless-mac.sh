#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "$0")/.." && pwd)"
BUILD_DIR="${BUILD_DIR:-$ROOT_DIR/build}"
ENV_DIR="${ENV_DIR:-$ROOT_DIR/.env}"
KICAD_DIR="$ROOT_DIR/third_party/kicad"
DIST_DIR="${DIST_DIR:-$ROOT_DIR/dist}"
PKG_NAME="kicad-headless-macos-arm64"
STAGE_DIR="$DIST_DIR/$PKG_NAME"
ARCHIVE="$DIST_DIR/$PKG_NAME.tar.xz"
SHA_FILE="$ARCHIVE.sha256"
XZ_THREADS="${XZ_THREADS:-4}"

SKIP_VERIFY=0
NO_PYTHON=0
for arg in "$@"; do
    case "$arg" in
        --skip-verify) SKIP_VERIFY=1 ;;
        --no-python)   NO_PYTHON=1 ;;
        *) echo "Unknown argument: $arg" >&2; exit 2 ;;
    esac
done

# The commit these binaries are published under. GPL-3.0 requires the matching
# source to be public, so a tree with local changes is marked -dirty and
# Makit's release script refuses to publish it.
SOURCE_COMMIT="$(git -C "$ROOT_DIR" rev-parse HEAD)"
if [ -n "$(git -C "$ROOT_DIR" status --porcelain)" ]; then
    SOURCE_COMMIT="${SOURCE_COMMIT}-dirty"
fi

echo "=== Staging unified relocatable macOS arm64 headless KiCad bundle ==="
mkdir -p "$DIST_DIR"
BUNDLE_ARGS=(
    --build-dir "$BUILD_DIR"
    --env-dir "$ENV_DIR"
    --kicad-dir "$KICAD_DIR"
    --stage-dir "$STAGE_DIR"
)
if [ "$NO_PYTHON" -eq 1 ]; then
    BUNDLE_ARGS+=(--no-python)
fi

python3 "$ROOT_DIR/scripts/bundle_headless.py" "${BUNDLE_ARGS[@]}"

echo "=== Adding GPL-3.0 legal files and metadata ==="
mkdir -p "$STAGE_DIR/legal"
cp "$ROOT_DIR/LICENSE" "$STAGE_DIR/legal/LICENSE.GPL-3.0.txt"
if [ -f "$ROOT_DIR/patches/kicad-10.0.4-headless-bundle.patch" ]; then
    cp "$ROOT_DIR/patches/kicad-10.0.4-headless-bundle.patch" "$STAGE_DIR/legal/kicad-10.0.4-headless-bundle.patch"
fi
cat > "$STAGE_DIR/legal/NOTICE.txt" <<'EOF'
kicad-headless - Unified Standalone Headless KiCad CLI + Push-and-Shove Router
License: GNU General Public License v3.0 (GPL-3.0)

Built from KiCad 10.0.4 (commit f7414d419cae5df2d00e7eaacb16fc0e803799bc)
with the headless bundle patch included in legal/kicad-10.0.4-headless-bundle.patch.

Bundled third-party runtime libraries include:
- OpenCASCADE Technology 7.9.3 (LGPL-2.1 with OCCT Exception)
- wxWidgets 3.2 (wxWindows Library Licence 3.1)
- Python 3.12 (PSF-2.0)
- Boost (BSL-1.0)
- Cairo / Pixman / FreeType / HarfBuzz / Fontconfig (LGPL-2.1 / MPL-1.1 / FTL / MIT)
- ICU (Unicode-3.0)
- libcurl / OpenSSL / libgit2 / Protobuf / Abseil

Target platform: macOS arm64 (Apple Silicon)
EOF
echo "Source: https://github.com/MakitHQ/kicad-pns commit $SOURCE_COMMIT" >> "$STAGE_DIR/legal/NOTICE.txt"

echo "=== Measuring uncompressed staged bundle ==="
du -sh "$STAGE_DIR"
du -sh "$STAGE_DIR/Contents"/* "$STAGE_DIR/legal"

echo "=== Creating .tar.xz archive & SHA-256 (xz -T$XZ_THREADS -6) ==="
rm -f "$ARCHIVE" "$SHA_FILE" "$ARCHIVE.commit"
if command -v xz >/dev/null 2>&1; then
    COPYFILE_DISABLE=1 tar -cf - -C "$DIST_DIR" "$PKG_NAME" | xz -T"$XZ_THREADS" -6 > "$ARCHIVE"
else
    COPYFILE_DISABLE=1 tar -cJf "$ARCHIVE" -C "$DIST_DIR" "$PKG_NAME"
fi
(cd "$DIST_DIR" && shasum -a 256 "$(basename "$ARCHIVE")" > "$(basename "$SHA_FILE")")
echo "$SOURCE_COMMIT" > "$ARCHIVE.commit"
ls -lh "$ARCHIVE" "$SHA_FILE"
cat "$SHA_FILE"

if [ "$SKIP_VERIFY" -eq 0 ]; then
    echo "=== Running isolated env -i smoke test suite ==="
    "$ROOT_DIR/scripts/verify-headless-smoke.sh" "$ARCHIVE"
fi

echo "=== Package complete: $ARCHIVE ==="
