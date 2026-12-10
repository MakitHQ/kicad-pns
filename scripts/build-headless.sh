#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "$0")/.." && pwd)"
ENV_DIR="${ENV_DIR:-$ROOT_DIR/.env}"
KICAD_DIR="$ROOT_DIR/third_party/kicad"
BUILD_DIR="${BUILD_DIR:-$ROOT_DIR/build}"
PATCH_FILE="$ROOT_DIR/patches/kicad-10.0.4-headless-bundle.patch"
JOBS="${JOBS:-6}"

if [ ! -x "$ENV_DIR/bin/clang++" ]; then
    echo "ERROR: conda toolchain env not found at $ENV_DIR"
    echo "Create it with:"
    echo "  micromamba create -y -p \"$ENV_DIR\" -c conda-forge --override-channels \\"
    echo "    cxx-compiler cmake ninja pkg-config libboost-devel 'wxwidgets<3.3' \\"
    echo "    'occt=7.9.*=novtk*' 'swig>=4.0,<5' \\"
    echo "    zlib zstd libcurl cairo pixman harfbuzz fontconfig freetype \\"
    echo "    glm libgit2 'libprotobuf<6' unixodbc python=3.12"
    exit 1
fi

if [ ! -f "$KICAD_DIR/CMakeLists.txt" ]; then
    echo "ERROR: KiCad 10.0.4 source not found at $KICAD_DIR"
    echo "Clone it with:"
    echo "  git clone --depth 1 --branch 10.0.4 --single-branch https://github.com/KiCad/kicad-source-mirror.git \"$KICAD_DIR\""
    exit 1
fi

if [ -f "$PATCH_FILE" ]; then
    if ! git -C "$KICAD_DIR" apply --reverse --check "$PATCH_FILE" 2>/dev/null; then
        echo "=== Applying headless bundle patch to KiCad 10.0.4 ==="
        git -C "$KICAD_DIR" apply "$PATCH_FILE"
    fi
fi

export PATH="$ENV_DIR/bin:$PATH"

PYTHON="$ENV_DIR/bin/python3"
PYTHON_INCLUDE="$($PYTHON -c "import sysconfig; print(sysconfig.get_path('include'))")"
PYTHON_LIB_DIR="$($PYTHON -c "import sysconfig; print(sysconfig.get_config_var('LIBDIR'))")"
PYTHON_LIBRARY="$(find "$PYTHON_LIB_DIR" -maxdepth 1 -name "libpython3*.dylib" 2>/dev/null | head -1)"

echo "=== Configuring unified headless KiCad bundle ==="
echo "  Env:    $ENV_DIR"
echo "  KiCad:  $KICAD_DIR"
echo "  Build:  $BUILD_DIR"
echo "  Jobs:   $JOBS"

mkdir -p "$BUILD_DIR"

CMAKE_ARGS=(
    -S "$KICAD_DIR"
    -B "$BUILD_DIR"
    -G Ninja
    -DCMAKE_BUILD_TYPE=Release
    -DKICAD_HEADLESS_PNS_ONLY=OFF
    -DKICAD_HEADLESS_BUNDLE=ON
    -DKICAD_HEADLESS_NO_SPICE=ON
    "-DKICAD_PNS_SRC_DIR=$ROOT_DIR/src"
    -DKICAD_IPC_API=OFF
    -DKICAD_SCRIPTING_WXPYTHON=OFF
    -DKICAD_BUILD_I18N=OFF
    -DKICAD_BUILD_QA_TESTS=OFF
    -DKICAD_USE_PCH=ON
    -DKICAD_UPDATE_CHECK=OFF
    -DKICAD_USE_SENTRY=OFF
    -DKICAD_INSTALL_DEMOS=OFF
    "-DCMAKE_PREFIX_PATH=$ENV_DIR"
    "-DOCC_INCLUDE_DIR=$ENV_DIR/include/opencascade"
    "-DOCC_LIBRARY_DIR=$ENV_DIR/lib"
    "-DCMAKE_C_COMPILER=$ENV_DIR/bin/clang"
    "-DCMAKE_CXX_COMPILER=$ENV_DIR/bin/clang++"
    "-DCMAKE_CXX_FLAGS=${CXXFLAGS:-} -include cstdlib"
    "-DCMAKE_SYSTEM_IGNORE_PREFIX_PATH=/opt/homebrew;/usr/local"
    "-DPYTHON_EXECUTABLE=$PYTHON"
    "-DPYTHON_INCLUDE_DIR=$PYTHON_INCLUDE"
    "-DPYTHON_LIBRARY=$PYTHON_LIBRARY"
    -Wno-author
)

for dep in absl:absl Protobuf:protobuf utf8_range:utf8_range; do
    if [ -d "$ENV_DIR/lib/cmake/${dep#*:}" ]; then
        CMAKE_ARGS+=("-D${dep%%:*}_DIR=$ENV_DIR/lib/cmake/${dep#*:}")
    fi
done

cmake "${CMAKE_ARGS[@]}"

if [ "${1:-}" = "--configure-only" ]; then
    echo "=== Configure only complete ==="
    exit 0
fi

echo "=== Building headless bundle targets (ninja -j$JOBS) ==="
ninja -C "$BUILD_DIR" -j"$JOBS" \
    kicad-cli \
    pcbnew_kiface \
    eeschema_kiface \
    s3d_plugin_oce \
    s3d_plugin_vrml \
    kicad-pns \
    kicad-python \
    ScriptingPcbnewPyCopy

echo "=== Built headless bundle targets ==="
ls -lh \
    "$BUILD_DIR/kicad/KiCad.app/Contents/MacOS/kicad-cli" \
    "$BUILD_DIR/kicad/KiCad.app/Contents/PlugIns/_pcbnew.kiface" \
    "$BUILD_DIR/kicad/KiCad.app/Contents/PlugIns/_eeschema.kiface" \
    "$BUILD_DIR/kicad/KiCad.app/Contents/PlugIns/3d/libs3d_plugin_oce.so" \
    "$BUILD_DIR/kicad/KiCad.app/Contents/PlugIns/3d/libs3d_plugin_vrml.so" \
    "$BUILD_DIR/kicad_pns/kicad-pns" \
    "$BUILD_DIR/kicad_pns/kicad-python" \
    "$BUILD_DIR/pcbnew/pcbnew.py"
