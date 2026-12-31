"""Installs the third-party libraries this script needs, on Windows and macOS.

Libraries go in a _deps folder next to the script rather than into Fusion's own
Python, which is replaced on every Fusion update.
"""
import contextlib
import importlib
import importlib.util
import io
import locale
import logging
import platform
import subprocess
import sys
import warnings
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


def _find_pip(stdlib: Path) -> Path:
    # Fusion does not install pip, but ensurepip carries a runnable copy.
    bundled = stdlib / 'ensurepip' / '_bundled'
    wheel = next(bundled.glob('pip-*.whl'), None)
    if wheel is None:
        raise RuntimeError(f'Could not find a bundled copy of pip in {bundled}')
    return wheel


def _pip_subprocess(stdlib: Path, wheel: Path, args: list):
    """Run pip with Fusion's python.exe (Windows). Returns (exit code, output)."""
    # sys.executable is normally Fusion itself, so search near the stdlib.
    python = stdlib.parent / 'python.exe'
    if not python.is_file():
        raise RuntimeError(f"Could not find Fusion's Python at {python}")
    result = subprocess.run(
        [str(python), '-I', str(wheel / 'pip'), *args],
        stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
        text=True, timeout=600, creationflags=subprocess.CREATE_NO_WINDOW)
    return result.returncode, result.stdout


def _pip_in_process(wheel: Path, args: list):
    """Run pip inside Fusion's own interpreter. Returns (exit code, output).

    Used on macOS, where the python3 inside the Fusion app fails to launch.
    pip changes some process-wide state, so put it back afterwards.
    """
    output = io.StringIO()
    root = logging.getLogger()
    handlers, level = root.handlers[:], root.level
    old_locale = locale.setlocale(locale.LC_ALL)
    already_loaded = set(sys.modules)
    sys.path.insert(0, str(wheel))
    try:
        with warnings.catch_warnings(), \
                contextlib.redirect_stdout(output), contextlib.redirect_stderr(output):
            from pip._internal.cli.main import main
            code = main(args)
    finally:
        sys.path.remove(str(wheel))
        for name in set(sys.modules) - already_loaded:
            if name == 'pip' or name.startswith('pip.'):
                del sys.modules[name]
        locale.setlocale(locale.LC_ALL, old_locale)
        root.handlers[:] = handlers
        root.setLevel(level)
    return code, output.getvalue()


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
    wheel = _find_pip(stdlib)
    args = ['install', '--isolated', '--only-binary=:all:', '--no-input', '--no-color',
            '--progress-bar=off', '--disable-pip-version-check',
            '--upgrade', '--target', str(DEPS_DIR), *missing]
    if sys.platform == 'win32':
        code, output = _pip_subprocess(stdlib, wheel, args)
    else:
        code, output = _pip_in_process(wheel, args)
    if code or _missing():
        raise RuntimeError(f'pip install failed (exit code {code}):\n{output[-2000:]}')
