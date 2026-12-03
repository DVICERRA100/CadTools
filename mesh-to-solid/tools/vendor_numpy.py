"""Download numpy for Fusion's bundled Python into the add-in's lib/ folder.

Fusion ships Python without numpy, and its standalone interpreter can't load third-party
compiled code (Fusion itself can). So the wheel is downloaded for Fusion's Python version
and this machine's platform, then unpacked; nothing runs it outside Fusion.

    python3 tools/vendor_numpy.py

Needs pip in whichever Python runs this script (core/.venv works).
"""

import glob
import os
import platform
import shutil
import subprocess
import sys
import tempfile
import zipfile

FUSION_PYTHON = '3.14'  # check with sys.version in Fusion's Text Commands window
REPO = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
LIB = os.path.join(REPO, 'addin', 'PrismaticMeshToSolid', 'lib')


def wheel_platform():
    machine = platform.machine().lower()
    if sys.platform == 'darwin':
        return 'macosx_14_0_arm64' if machine == 'arm64' else 'macosx_10_15_x86_64'
    if sys.platform == 'win32':
        return 'win_amd64'
    raise SystemExit('Fusion only runs on macOS and Windows.')


def main():
    with tempfile.TemporaryDirectory() as tmp:
        subprocess.check_call([
            sys.executable, '-m', 'pip', 'download', 'numpy', '--no-deps', '--only-binary=:all:',
            '--implementation', 'cp', '--python-version', FUSION_PYTHON,
            '--platform', wheel_platform(), '--dest', tmp])
        wheel = glob.glob(os.path.join(tmp, 'numpy-*.whl'))[0]
        shutil.rmtree(LIB, ignore_errors=True)
        os.makedirs(LIB)
        with zipfile.ZipFile(wheel) as z:
            z.extractall(LIB)
    print('numpy unpacked into', LIB)


if __name__ == '__main__':
    main()
