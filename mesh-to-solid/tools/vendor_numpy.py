"""Download numpy for Fusion's bundled Python into the add-in's lib/ folder.

Fusion ships Python without numpy, and its standalone interpreter can't load third-party
compiled code (Fusion itself can). So the wheel is downloaded for Fusion's Python version
and this machine's platform, then unpacked; nothing runs it outside Fusion.

    python3 tools/vendor_numpy.py [--python-version 3.14] [--numpy-version 2.5.4] [--platform ...]

Needs pip in whichever Python runs this script (core/.venv works).
"""

import argparse
import glob
import os
import platform
import shutil
import subprocess
import sys
import tempfile
import zipfile

DEFAULT_PYTHON_VERSION = '3.14'  # check with sys.version in Fusion's Text Commands window
DEFAULT_NUMPY_VERSION = '2.5.4'  # pinned default matching vendored wheel
REPO = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
LIB = os.path.join(REPO, 'addin', 'PrismaticMeshToSolid', 'lib')


def wheel_platform(sys_platform=None, machine=None):
    """Return the pip wheel platform tag for Fusion on macOS or Windows."""
    plat = sys.platform if sys_platform is None else sys_platform
    arch = (platform.machine() if machine is None else machine).lower()
    if plat == 'darwin':
        if arch in ('arm64', 'aarch64'):
            return 'macosx_14_0_arm64'
        if arch in ('x86_64', 'amd64'):
            return 'macosx_10_15_x86_64'
        raise SystemExit('Unsupported macOS architecture: {!r}'.format(arch))
    if plat == 'win32':
        if arch in ('arm64', 'aarch64'):
            return 'win_arm64'
        if arch in ('amd64', 'x86_64'):
            return 'win_amd64'
        raise SystemExit('Unsupported Windows architecture: {!r}'.format(arch))
    raise SystemExit('Fusion only runs on macOS and Windows (got {!r}).'.format(plat))


def _is_test_member(name):
    parts = name.replace('\\', '/').strip('/').split('/')
    return bool(parts) and parts[0] == 'numpy' and 'tests' in parts[1:]


def _verify_staged_numpy(stage_dir):
    init_py = os.path.join(stage_dir, 'numpy', '__init__.py')
    if not os.path.isfile(init_py):
        raise RuntimeError('Staged wheel is missing numpy/__init__.py')
    numpy_root = os.path.join(stage_dir, 'numpy')
    compiled = []
    for root, _, files in os.walk(numpy_root):
        for fname in files:
            if fname.startswith('_multiarray_umath') and fname.endswith(('.so', '.pyd')):
                compiled.append(os.path.join(root, fname))
    if not compiled:
        raise RuntimeError('Staged wheel is missing compiled _multiarray_umath extension (.so/.pyd)')


def install_wheel(wheel_path, lib_dir=LIB):
    """Extract a numpy wheel into a sibling staging dir, verify it, and atomically swap into lib_dir."""
    lib_dir = os.path.abspath(lib_dir)
    parent = os.path.dirname(lib_dir)
    os.makedirs(parent, exist_ok=True)
    stage_dir = lib_dir + '.tmp'
    bak_dir = lib_dir + '.bak'

    shutil.rmtree(stage_dir, ignore_errors=True)
    os.makedirs(stage_dir, exist_ok=True)

    try:
        stage_real = os.path.realpath(stage_dir)
        with zipfile.ZipFile(wheel_path) as zf:
            for info in zf.infolist():
                if _is_test_member(info.filename):
                    continue
                target = os.path.realpath(os.path.join(stage_real, info.filename))
                if target != stage_real and not target.startswith(stage_real + os.sep):
                    raise RuntimeError('Unsafe wheel member path: {!r}'.format(info.filename))
                zf.extract(info, stage_dir)
        _verify_staged_numpy(stage_dir)
    except Exception:
        shutil.rmtree(stage_dir, ignore_errors=True)
        raise

    shutil.rmtree(bak_dir, ignore_errors=True)
    had_existing = os.path.exists(lib_dir)
    if had_existing:
        os.rename(lib_dir, bak_dir)
    try:
        os.rename(stage_dir, lib_dir)
    except Exception:
        if had_existing and os.path.exists(bak_dir) and not os.path.exists(lib_dir):
            os.rename(bak_dir, lib_dir)
        shutil.rmtree(stage_dir, ignore_errors=True)
        raise
    else:
        if had_existing:
            shutil.rmtree(bak_dir, ignore_errors=True)


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        '--python-version',
        default=DEFAULT_PYTHON_VERSION,
        help='Fusion bundled Python minor version (default: %(default)s)',
    )
    parser.add_argument(
        '--numpy-version',
        default=DEFAULT_NUMPY_VERSION,
        help='NumPy version to download (default: %(default)s; pass empty string for latest)',
    )
    parser.add_argument(
        '--platform',
        default=None,
        help='Override pip wheel platform tag (auto-detected by default)',
    )
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    plat = args.platform or wheel_platform()
    requirement = 'numpy=={}'.format(args.numpy_version) if args.numpy_version else 'numpy'

    with tempfile.TemporaryDirectory() as tmp:
        subprocess.check_call([
            sys.executable, '-m', 'pip', 'download', requirement,
            '--no-deps', '--only-binary=:all:',
            '--implementation', 'cp',
            '--python-version', args.python_version,
            '--platform', plat,
            '--dest', tmp,
        ])
        wheels = sorted(glob.glob(os.path.join(tmp, 'numpy-*.whl')))
        if not wheels:
            raise SystemExit(
                'No numpy wheel was downloaded for Python {} on {} (requirement: {}).'.format(
                    args.python_version, plat, requirement
                )
            )
        install_wheel(wheels[0], LIB)
    print('numpy unpacked into', LIB)


if __name__ == '__main__':
    main()
