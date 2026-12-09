#!/bin/zsh
# Builds the whole native stack. Safe to re-run. Everything it creates is listed
# in INSTALL_MANIFEST.md and removed by wipe.sh.
set -euo pipefail
HERE="${0:A:h}"
source "$HERE/env.sh"

LIBFREENECT2_COMMIT=fd64c5d9b214df6f6a55b4419357e51083f15d93
SRC="$K2_ROOT/.deps/libfreenect2"

echo "== Homebrew build tools (pkgconf) =="
for pkg in pkgconf; do
  brew list --versions "$pkg" >/dev/null 2>&1 || brew install "$pkg"
done

echo "== libfreenect2 =="
if [[ ! -f "$FREENECT2_PREFIX/lib/libfreenect2.dylib" ]]; then
  mkdir -p "$K2_ROOT/.deps"
  [[ -d "$SRC" ]] || git clone -q https://github.com/OpenKinect/libfreenect2.git "$SRC"
  git -C "$SRC" checkout -q "$LIBFREENECT2_COMMIT"
  cmake -S "$SRC" -B "$SRC/build" \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_INSTALL_PREFIX="$FREENECT2_PREFIX" \
    -DCMAKE_POLICY_VERSION_MINIMUM=3.5 \
    -DBUILD_OPENNI2_DRIVER=OFF -DENABLE_CXX11=ON \
    -DENABLE_OPENGL=OFF -DENABLE_OPENCL=OFF >/dev/null
  # OpenGL must stay off: with it on, opening the device starts macOS window
  # code (via GLFW) that aborts the process unless it runs on the main thread,
  # and the MCP server captures on a background thread.
  cmake --build "$SRC/build" -j"$(sysctl -n hw.ncpu)" >/dev/null
  cmake --install "$SRC/build" >/dev/null
fi
echo "installed at $FREENECT2_PREFIX"

echo "== k2shim (C bridge for Python) =="
mkdir -p "$K2_ROOT/.deps/build"
clang++ -std=c++17 -O2 -shared -fPIC "$K2_ROOT/native/k2shim.cpp" \
  -I"$FREENECT2_PREFIX/include" -L"$FREENECT2_PREFIX/lib" -lfreenect2 \
  -Wl,-rpath,@loader_path/../freenect2/lib \
  -install_name @rpath/libk2shim.dylib \
  -o "$K2_ROOT/.deps/build/libk2shim.dylib.new"
# Relative rpath, so the project folder can be moved without rebuilding.
# Built under a temporary name and renamed, so a running server keeps its copy.
mv -f "$K2_ROOT/.deps/build/libk2shim.dylib.new" "$K2_ROOT/.deps/build/libk2shim.dylib"
echo "built $K2_ROOT/.deps/build/libk2shim.dylib"

echo "== Python environment =="
cd "$K2_ROOT"
uv sync --python 3.13
echo "done. Run:  source env.sh && uv run detect.py"
