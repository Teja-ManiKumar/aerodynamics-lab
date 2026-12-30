#!/usr/bin/env bash
# Reproduce the archived P0A-011 DEVELOPMENT delta with the historical
# interpreter and a CPU profile that exposes AVX-512. The inputs and
# emulator must already be installed in isolated local directories.
set -euo pipefail

if [[ $# != 4 ]]; then
    echo "Usage: $0 PYTHON_RUNTIME LOCKED_WHEEL_DIR SDE_DIR UAV_FD_ORIGINALS" >&2
    exit 2
fi
runtime="$(realpath "$1")"
dependencies="$(realpath "$2")"
emulator="$(realpath "$3")/sde64"
originals="$(realpath "$4")"
repo="$(cd "$(dirname "$0")/../.." && pwd)"
cd "$repo"
python="$runtime/bin/python3.11"
frozen='docs/campaigns/m25_p0a_011_detector_delta.json'
expected='ea4986afe82f65bbf249437f47a3fd6ba63a206c180b9604a2eb1ad6ee2926e7'
printf '%s  %s\n' "$expected" "$frozen" | sha256sum --check -

export LD_LIBRARY_PATH="$runtime/lib"
export PYTHONPATH="$dependencies"
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
unset GLIBC_TUNABLES OPENBLAS_CORETYPE NPY_DISABLE_CPU_FEATURES PYTHONHOME

"$emulator" -version
"$emulator" -skx -- "$python" -B -c '
import sys
import numpy as np
import scipy

assert sys.version_info[:3] == (3, 11, 18), sys.version
assert np.__version__ == "2.4.6", np.__version__
assert scipy.__version__ == "1.17.1", scipy.__version__
np.show_runtime()
'
"$emulator" -skx -- "$python" -B scripts/benchmark_p0a_011_uav_fd.py --originals "$originals" --check
printf '%s  %s\n' "$expected" "$frozen" | sha256sum --check -
