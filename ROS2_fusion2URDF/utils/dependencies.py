"""Installs the third-party libraries this script needs, on Windows and macOS.

Libraries go in a _deps folder next to the script rather than into Fusion's own
Python, which is replaced on every Fusion update.
"""
import importlib
import importlib.util
import platform
import subprocess
import sys
from pathlib import Path

# import name -> pip requirement
REQUIRED = {'numpy': 'numpy>=2,<3', 'yaml': 'PyYAML>=6,<7'}

# Separate folder per Python version/OS/CPU, since the wheels are compiled.
DEPS_DIR = Path(__file__).resolve().parent.parent / '_deps' / (
    f'{sys.implementation.cache_tag}-{sys.platform}-{platform.machine()}')


def _missing():
    importlib.invalidate_caches()
    return [req for name, req in REQUIRED.items()
            if importlib.util.find_spec(name) is None]


def _find_python(stdlib: Path) -> Path:
    # sys.executable is normally Fusion itself, so search near the stdlib.
    if sys.platform == 'win32':
        candidates = [stdlib.parent / 'python.exe', Path(sys.prefix) / 'python.exe']
    else:
        version = f'{sys.version_info.major}.{sys.version_info.minor}'
        candidates = [root / 'bin' / name
                      for root in (stdlib.parent.parent, Path(sys.prefix), Path(sys.base_prefix))
                      for name in (f'python{version}', 'python3')]
    for candidate in candidates:
        if candidate.is_absolute() and candidate.is_file():
            return candidate
    raise RuntimeError("Could not find Fusion's Python. Looked in:\n"
                       + '\n'.join(str(c) for c in candidates))


def _find_pip(stdlib: Path) -> Path:
    # Fusion does not install pip, but ensurepip carries a runnable copy.
    bundled = stdlib / 'ensurepip' / '_bundled'
    wheel = next(bundled.glob('pip-*.whl'), None)
    if wheel is None:
        raise RuntimeError(f'Could not find a bundled copy of pip in {bundled}')
    return wheel / 'pip'


def ensure(confirm):
    """Make REQUIRED importable. confirm(list) -> bool asks the user first."""
    if str(DEPS_DIR) not in sys.path:
        sys.path.append(str(DEPS_DIR))
    missing = _missing()
    if not missing:
        return
    if not confirm(missing):
        raise RuntimeError('Required libraries were not installed: ' + ', '.join(missing))

    # Not os.__file__: os is frozen into Fusion's embedded Python and has no path.
    stdlib = Path(subprocess.__file__).resolve().parent
    result = subprocess.run(
        [str(_find_python(stdlib)), '-I', str(_find_pip(stdlib)), 'install',
         '--only-binary=:all:', '--no-input', '--disable-pip-version-check',
         '--upgrade', '--target', str(DEPS_DIR), *missing],
        stdin=subprocess.DEVNULL, capture_output=True, text=True, timeout=600,
        creationflags=subprocess.CREATE_NO_WINDOW if sys.platform == 'win32' else 0)
    if result.returncode or _missing():
        raise RuntimeError('pip install failed:\n' + result.stderr[-2000:])
