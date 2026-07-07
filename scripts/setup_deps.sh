#!/usr/bin/env bash
# One-time builds of the vendored external packages, skipped if already installed.
# Run by `pixi run build` before the colcon build. Delete a package (or pip
# uninstall it) to force a rebuild after pulling submodule changes.
set -e

# OREN's CUDA SDF-octree extension. CUDAARCHS defaults to Ampere (RTX 30xx);
# override for other GPUs, e.g. CUDAARCHS=89 (RTX 40xx) or 75 (RTX 20xx).
if ! python -c 'import erl_geometry' >/dev/null 2>&1; then
  echo ">>> building erl_geometry (CUDA)"
  ( cd external/oren/deps/erl_geometry && \
    USE_INTEL_MKL=OFF USE_PLPLOT=OFF USE_LAPACK=OFF BUILD_TEST=OFF \
    CUDAARCHS="${CUDAARCHS:-86}" TORCH_CUDA_ARCH_LIST="${TORCH_CUDA_ARCH_LIST:-8.6}" \
    CMAKE_EXECUTABLE="$CONDA_PREFIX/bin/cmake" \
    python -m pip install --no-build-isolation . )
fi

if ! python -c 'import erl_bubble_star_py' >/dev/null 2>&1; then
  echo ">>> building erl_bubble_star"
  ( cd external/erl_bubble_star && \
    EIGEN3_INCLUDE_DIR="$CONDA_PREFIX/include/eigen3" BOOST_INCLUDEDIR="$CONDA_PREFIX/include" \
    python -m pip install --no-build-isolation . )
fi

if ! python -c 'import erl_gcopter' >/dev/null 2>&1; then
  echo ">>> building erl_gcopter"
  ( cd external/erl_gcopter && \
    CPLUS_INCLUDE_PATH="$CONDA_PREFIX/include/eigen3:$CONDA_PREFIX/include" \
    python -m pip install --no-build-isolation . )
fi
