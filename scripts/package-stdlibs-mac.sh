#!/usr/bin/env bash
set -euo pipefail

# Package KiCad 10.0.4 standard symbol & footprint libraries (ZERO 3dmodels) into
# dist/kicad-stdlibs-10.0.4.tar.xz + .sha256.

ROOT_DIR="$(cd "$(dirname "$0")/.." && pwd)"
DIST_DIR="${DIST_DIR:-$ROOT_DIR/dist}"
KICAD_VERSION="${KICAD_VERSION:-10.0.4}"
SHARED_SUPPORT="${KICAD_SHARED_SUPPORT:-/Applications/KiCad/KiCad.app/Contents/SharedSupport}"
PKG_NAME="kicad-stdlibs-${KICAD_VERSION}"
ARCHIVE="$DIST_DIR/${PKG_NAME}.tar.xz"
SHA_FILE="${ARCHIVE}.sha256"
XZ_THREADS="${XZ_THREADS:-4}"
XZ_LEVEL="${XZ_LEVEL:-6}"

for req in \
    "$SHARED_SUPPORT/symbols" \
    "$SHARED_SUPPORT/footprints" \
    "$SHARED_SUPPORT/template/fp-lib-table" \
    "$SHARED_SUPPORT/template/sym-lib-table"; do
    if [ ! -e "$req" ]; then
        echo "ERROR: Missing required KiCad SharedSupport path: $req" >&2
        exit 1
    fi
done

STAGE_PARENT="$(mktemp -d /tmp/kicad-stdlibs-stage.XXXXXX)"
trap 'rm -rf "$STAGE_PARENT"' EXIT

STAGE_DIR="$STAGE_PARENT/$PKG_NAME"
mkdir -p "$STAGE_DIR/symbols" "$STAGE_DIR/footprints" "$STAGE_DIR/template"

echo "=== Staging KiCad ${KICAD_VERSION} standard libraries (no 3dmodels) ==="
echo "  Source: $SHARED_SUPPORT"

# Copy symbol libraries (*.kicad_sym)
find "$SHARED_SUPPORT/symbols" -maxdepth 1 -type f -name '*.kicad_sym' -exec cp -p {} "$STAGE_DIR/symbols/" \;

# Copy footprint libraries (*.pretty directories)
for pretty_dir in "$SHARED_SUPPORT/footprints"/*.pretty; do
    [ -d "$pretty_dir" ] || continue
    base="$(basename "$pretty_dir")"
    mkdir -p "$STAGE_DIR/footprints/$base"
    find "$pretty_dir" -maxdepth 1 -type f -name '*.kicad_mod' -exec cp -p {} "$STAGE_DIR/footprints/$base/" \;
done

# Copy canonical library tables
cp -p "$SHARED_SUPPORT/template/fp-lib-table" "$STAGE_DIR/template/fp-lib-table"
cp -p "$SHARED_SUPPORT/template/sym-lib-table" "$STAGE_DIR/template/sym-lib-table"

# Include KiCad Official Libraries CC-BY-SA-4.0 + Library Exception license notice
cat > "$STAGE_DIR/LICENSE.md" <<'EOF'
# KiCad Official Libraries License

This archive contains unmodified KiCad 10.0.4 official schematic symbol libraries
(`symbols/`), PCB footprint libraries (`footprints/`), and library table templates
(`template/sym-lib-table`, `template/fp-lib-table`). No 3D models are included.

## License: Creative Commons Attribution-ShareAlike 4.0 International (CC-BY-SA-4.0) with KiCad Library Exception

Copyright (C) KiCad Library Contributors

The KiCad official libraries (`kicad-symbols`, `kicad-footprints`, and `kicad-templates`)
are licensed under the **Creative Commons Attribution-ShareAlike 4.0 International
(CC-BY-SA-4.0)** license, with the following **KiCad Library Exception**:

> To the extent that the creation of electronic designs that use "Licensed Material"
> can be considered to be "Adapted Material", then the copyright holder waives
> Article 3 of the license with respect to these designs and any generated files
> which use data provided as part of the "Licensed Material".

Full CC-BY-SA-4.0 legal text:
https://creativecommons.org/licenses/by-sa/4.0/legalcode

Official KiCad Library License & upstream sources:
- https://www.kicad.org/libraries/license/
- https://gitlab.com/kicad/libraries/kicad-symbols (tag 10.0.4)
- https://gitlab.com/kicad/libraries/kicad-footprints (tag 10.0.4)
- https://gitlab.com/kicad/libraries/kicad-templates (tag 10.0.4)
EOF

SYM_COUNT="$(find "$STAGE_DIR/symbols" -maxdepth 1 -name '*.kicad_sym' | wc -l | tr -d ' ')"
FP_LIB_COUNT="$(find "$STAGE_DIR/footprints" -maxdepth 1 -type d -name '*.pretty' | wc -l | tr -d ' ')"
FP_MOD_COUNT="$(find "$STAGE_DIR/footprints" -type f -name '*.kicad_mod' | wc -l | tr -d ' ')"

echo "  Symbol libraries:    $SYM_COUNT"
echo "  Footprint libraries: $FP_LIB_COUNT ($FP_MOD_COUNT .kicad_mod files)"
du -sh "$STAGE_DIR" "$STAGE_DIR/symbols" "$STAGE_DIR/footprints" "$STAGE_DIR/template"

mkdir -p "$DIST_DIR"
rm -f "$ARCHIVE" "$SHA_FILE" "$ARCHIVE.commit"

echo "=== Compressing $ARCHIVE (xz -T$XZ_THREADS -$XZ_LEVEL) ==="
if command -v xz >/dev/null 2>&1; then
    COPYFILE_DISABLE=1 tar -cf - -C "$STAGE_PARENT" "$PKG_NAME" | xz -T"$XZ_THREADS" -"$XZ_LEVEL" > "$ARCHIVE"
else
    COPYFILE_DISABLE=1 tar -cJf "$ARCHIVE" -C "$STAGE_PARENT" "$PKG_NAME"
fi

# Verify zero 3dmodels in archive
if tar -tJf "$ARCHIVE" | grep -q "3dmodels"; then
    echo "ERROR: Unexpected 3dmodels entry found in $ARCHIVE" >&2
    exit 1
fi

(cd "$DIST_DIR" && shasum -a 256 "$(basename "$ARCHIVE")" > "$(basename "$SHA_FILE")")

# Lets Makit's release script tell a leftover archive from one made at the
# commit it publishes.
SOURCE_COMMIT="$(git -C "$ROOT_DIR" rev-parse HEAD)"
if [ -n "$(git -C "$ROOT_DIR" status --porcelain)" ]; then
    SOURCE_COMMIT="${SOURCE_COMMIT}-dirty"
fi
echo "$SOURCE_COMMIT" > "$ARCHIVE.commit"
ls -lh "$ARCHIVE" "$SHA_FILE"
cat "$SHA_FILE"
echo "=== Standard libraries archive complete: $ARCHIVE ==="
