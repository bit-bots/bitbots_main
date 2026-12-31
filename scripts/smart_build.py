#!/usr/bin/env python3
"""Cached colcon build.

Every package gets a key: a hash of its source files, the keys of its workspace build dependencies,
the installed pixi environment and the CMake flags. A package whose key matches its last build is skipped.
A package whose key is in the local artifact cache is restored from it instead of being built.
Only the remaining packages are passed to colcon, and they are added to the cache afterwards.

The build never uses the network. The cache directory can be filled from other machines (other checkouts,
robots, teammates) with plain file copies, because artifacts are relocatable.

Usage: python scripts/smart_build.py <colcon build arguments>
Set BITBOTS_BUILD_CACHE=0 to run plain colcon build with the same arguments.
"""

import hashlib
import io
import json
import os
import platform
import re
import shutil
import subprocess
import sys
import tarfile
import time
import xml.etree.ElementTree as ET
from concurrent.futures import ProcessPoolExecutor, ThreadPoolExecutor
from fnmatch import fnmatch
from pathlib import Path

# Bump to invalidate every cache entry, e.g. after fixing a missing key input.
CACHE_SCHEMA = "2"
WS_PLACEHOLDER = b"@@BITBOTS_WORKSPACE@@"
ENV_PLACEHOLDER = b"@@BITBOTS_PIXI_ENV@@"
# Dependency tags that can change a package's build output. Exec and test dependencies are not part of the key.
BUILD_DEP_TAGS = ("depend", "build_depend", "buildtool_depend", "build_export_depend")
# Selection arguments that make the caller responsible for what is built. The cache is bypassed then.
SELECTION_PREFIX = "--packages-"
SKIP_OPTION = "--packages-skip"
# colcon options that do not change build output. Every other argument is part of the key, verbatim.
OUTPUT_NEUTRAL_OPTIONS = ("--parallel-workers", "--event-handlers", "--executor", "--continue-on-error", SKIP_OPTION)
PREFIX_ENTRY = "__install_prefix__"
STAMP_NAME = ".smart_build_key"


class CacheError(Exception):
    """An artifact or the workspace is not in the state the cache relies on."""


def log(msg: str) -> None:
    print(f"[smart_build] {msg}", flush=True)


def ignore_patterns(ws: Path) -> list[str]:
    """Name patterns from .rsyncignore, so laptop and robot hash the same file set.

    Path-anchored patterns (containing an inner '/') are skipped: they exclude whole packages from the robot
    sync, and applying them here would make a package's key blind to its own sources on the laptop.
    ponytail: a newly added file with an ignored name (e.g. *.bag) inside an install(DIRECTORY) source is not
    installed until something else changes the package key. Run with BITBOTS_BUILD_CACHE=0 in that case.
    """
    # Tool caches that tests and linters write into source directories.
    patterns = ["*.pyc", "__pycache__", "*.git", ".pytest_cache", ".mypy_cache", ".ruff_cache"]
    rsyncignore = ws / ".rsyncignore"
    if rsyncignore.exists():
        for line in rsyncignore.read_text().splitlines():
            line = line.strip().rstrip("/")
            if line and not line.startswith("#") and "/" not in line:
                patterns.append(line)
    return patterns


def is_ignored(name: str, patterns: list[str]) -> bool:
    return any(fnmatch(name, p) for p in patterns)


def discover_packages(ws: Path, patterns: list[str]) -> dict[str, dict]:
    """Find packages under src/ the way colcon does: a package.xml, no COLCON_IGNORE/AMENT_IGNORE above it."""
    packages = {}
    for root, dirs, files in os.walk(ws / "src"):
        if "COLCON_IGNORE" in files or "AMENT_IGNORE" in files:
            dirs.clear()
            continue
        dirs[:] = sorted(d for d in dirs if not is_ignored(d, patterns))
        if "package.xml" not in files:
            continue
        xml = ET.parse(Path(root) / "package.xml").getroot()
        name = xml.findtext("name").strip()
        build_type = (xml.findtext("export/build_type") or "ament_cmake").strip()
        deps = {e.text.strip() for tag in BUILD_DEP_TAGS for e in xml.findall(tag)}
        if name in packages:
            raise CacheError(f"Duplicate package {name} in {root} and {packages[name]['path']}")
        packages[name] = {"path": Path(root), "type": build_type, "deps": deps}
    for pkg in packages.values():
        pkg["deps"] = sorted(d for d in pkg["deps"] if d in packages)
    return packages


def package_files(pkg_path: Path, patterns: list[str]) -> list[Path]:
    """All files of one package, excluding nested packages and ignored names."""
    result = []
    for root, dirs, files in os.walk(pkg_path):
        root_path = Path(root)
        if root_path != pkg_path and "package.xml" in files:
            dirs.clear()
            continue
        dirs[:] = [d for d in dirs if not is_ignored(d, patterns)]
        result.extend(root_path / f for f in files if not is_ignored(f, patterns))
    return sorted(result)


class FileHasher:
    """sha256 of file contents, memoized by (size, mtime) so unchanged files are not read again."""

    def __init__(self, memo_path: Path):
        self.memo_path = memo_path
        try:
            self.memo = json.loads(memo_path.read_text())
        except (FileNotFoundError, json.JSONDecodeError):
            self.memo = {}

    def __call__(self, path: Path) -> str:
        st = path.stat()
        stamp = [st.st_size, st.st_mtime_ns]
        cached = self.memo.get(str(path))
        if cached and cached[:2] == stamp:
            return cached[2]
        digest = hashlib.sha256(path.read_bytes()).hexdigest()
        self.memo[str(path)] = [*stamp, digest]
        return digest

    def save(self) -> None:
        self.memo_path.parent.mkdir(parents=True, exist_ok=True)
        self.memo_path.write_text(json.dumps(self.memo))


def environment_fingerprint(env_prefix: Path, env_name: str) -> str:
    """Installed conda and PyPI packages, platform and pixi environment name."""
    names = sorted(os.listdir(env_prefix / "conda-meta"))
    site = next((env_prefix / "lib").glob("python3*/site-packages"), None)
    if site is not None:
        names += sorted(p.name for p in site.glob("*.dist-info"))
    names += [platform.machine(), env_name]
    return hashlib.sha256("\n".join(names).encode()).hexdigest()


def option_groups(colcon_args: list[str]) -> list[list[str]]:
    """Split arguments into groups of one '--option' and the values that follow it, as colcon parses them."""
    groups: list[list[str]] = []
    for arg in colcon_args:
        if arg.startswith("--") or not groups:
            groups.append([arg])
        else:
            groups[-1].append(arg)
    return groups


def key_relevant_args(colcon_args: list[str]) -> list[str]:
    """All arguments except the ones that cannot change build output, in their original order."""
    return [a for g in option_groups(colcon_args) if g[0] not in OUTPUT_NEUTRAL_OPTIONS for a in g]


def skipped_packages(colcon_args: list[str]) -> set[str]:
    """Values of the last --packages-skip, because colcon keeps only the last occurrence."""
    skips = [g[1:] for g in option_groups(colcon_args) if g[0] == SKIP_OPTION]
    return set(skips[-1]) if skips else set()


def compute_keys(
    ws: Path, packages: dict[str, dict], hasher, env_fp: str, colcon_args: list[str], patterns: list[str]
) -> dict[str, str]:
    symlink = "--symlink-install" in colcon_args
    base = hashlib.sha256("\n".join([CACHE_SCHEMA, env_fp, *key_relevant_args(colcon_args)]).encode()).hexdigest()
    keys: dict[str, str] = {}

    def key(name: str, visiting: tuple = ()) -> str:
        if name in keys:
            return keys[name]
        if name in visiting:
            raise CacheError(f"Dependency cycle: {' -> '.join((*visiting, name))}")
        pkg = packages[name]
        h = hashlib.sha256(f"{base}\n{name}\n{pkg['type']}\n".encode())
        for dep in pkg["deps"]:
            h.update(f"dep {dep} {key(dep, (*visiting, name))}\n".encode())
        for f in package_files(pkg["path"], patterns):
            rel = f.relative_to(ws)
            # ponytail: with --symlink-install, ament_python code is symlinked into the install space, so
            # editing an existing .py file needs no rebuild. Only its name enters the key; setup.py is executed
            # at build time and stays in by content. Assumes no dependent runs this package's code at build time.
            if symlink and pkg["type"] == "ament_python" and f.suffix == ".py" and f.name != "setup.py":
                h.update(f"py {rel}\n".encode())
            else:
                h.update(f"file {rel} {hasher(f)}\n".encode())
        # Cargo packages are members of the workspace-level Cargo workspace: its manifest (patches, profiles)
        # and lock file decide which crate versions get compiled.
        if (pkg["path"] / "Cargo.toml").exists():
            for f in (ws / "Cargo.toml", ws / "Cargo.lock"):
                if f.exists():
                    h.update(f"cargo {f.name} {hasher(f)}\n".encode())
        keys[name] = h.hexdigest()
        return keys[name]

    for name in packages:
        key(name)
    return keys


def prefix_key(env_fp: str, colcon_args: list[str]) -> str:
    data = "\n".join([CACHE_SCHEMA, env_fp, PREFIX_ENTRY, *key_relevant_args(colcon_args)])
    return hashlib.sha256(data.encode()).hexdigest()


def is_text(data: bytes) -> bool:
    return b"\0" not in data[:8192]


def path_pattern(path: Path) -> re.Pattern:
    """The path as a whole path, not as the prefix of a longer name such as <ws>_other."""
    return re.compile(re.escape(str(path).encode()) + rb"(?![A-Za-z0-9_.+-])")


def to_placeholders(data: bytes, ws: Path, env: Path) -> bytes:
    # The pixi env usually lives inside the workspace, so it has to be replaced first.
    data = path_pattern(env).sub(ENV_PLACEHOLDER, data)
    return path_pattern(ws).sub(WS_PLACEHOLDER, data)


def from_placeholders(data: bytes, ws: Path, env: Path) -> bytes:
    return data.replace(ENV_PLACEHOLDER, str(env).encode()).replace(WS_PLACEHOLDER, str(ws).encode())


def pack(ws: Path, env: Path, roots: list[Path], dest: Path) -> None:
    """Write roots (directories or single files) into a relocatable tar, atomically.

    Absolute workspace and environment paths in text files and symlink targets become placeholders.
    Symlinks into src/ or into the roots stay symlinks; symlinks to other build outputs are stored as copies,
    because those outputs are not part of this artifact.
    Modification times are not stored: restored files must look newer than anything built before the restore.
    ponytail: binaries keep their absolute paths (RUNPATH, __FILE__ strings). After relocation the libraries
    are found through LD_LIBRARY_PATH from the setup scripts, as for every colcon workspace.
    """
    keep_link_roots = [ws / "src", *(r for r in roots if r.is_dir())]
    tmp = dest.with_suffix(f".tmp{os.getpid()}_{id(roots)}")
    try:
        with open(tmp, "wb") as fileobj:
            with tarfile.open(fileobj=fileobj, mode="w") as tar:
                for root in roots:
                    for path in [root] if root.is_file() else [root, *sorted(root.rglob("*"))]:
                        if path.suffix != ".o":
                            add_member(tar, ws, env, path, keep_link_roots)
            fileobj.flush()
            os.fsync(fileobj.fileno())
        tmp.rename(dest)
    finally:
        tmp.unlink(missing_ok=True)


def add_member(tar: tarfile.TarFile, ws: Path, env: Path, path: Path, keep_link_roots: list[Path]) -> None:
    info = tarfile.TarInfo(str(path.relative_to(ws)))
    info.mode = path.lstat().st_mode & 0o7777
    if path.is_symlink():
        target = os.readlink(path)
        resolved = Path(target) if os.path.isabs(target) else (path.parent / target).resolve()
        keep = (
            not os.path.isabs(target)
            or resolved.is_relative_to(env)
            or not resolved.is_relative_to(ws)
            or any(resolved.is_relative_to(r) for r in keep_link_roots)
        )
        if keep:
            info.type = tarfile.SYMTYPE
            info.linkname = to_placeholders(target.encode(), ws, env).decode()
            tar.addfile(info)
            return
        if not resolved.is_file():
            raise CacheError(f"Cannot pack {path}: it points to {resolved}, which is not a file")
        info.mode = resolved.stat().st_mode & 0o7777
        path = resolved
    elif path.is_dir():
        info.type = tarfile.DIRTYPE
        tar.addfile(info)
        return
    data = path.read_bytes()
    if is_text(data):
        data = to_placeholders(data, ws, env)
    info.size = len(data)
    tar.addfile(info, io.BytesIO(data))


def unpack(ws: Path, env: Path, archive: Path, allowed_roots: list[str]) -> None:
    """Extract an artifact. Members must lie in allowed_roots ('build/<pkg>', 'install/<pkg>' or 'install/*'
    for single top-level files), so one archive cannot overwrite other packages or sources."""

    def allowed(name: str) -> bool:
        parts = Path(name).parts
        if "install/*" in allowed_roots and len(parts) == 2 and parts[0] == "install":
            return True
        return any(parts[: len(Path(r).parts)] == Path(r).parts for r in allowed_roots)

    # Artifacts are always uncompressed. Without the explicit mode, tarfile probes compression formats and imports
    # their modules lazily.
    with tarfile.open(archive, "r:") as tar:
        for info in tar:
            if info.name.startswith("/") or ".." in Path(info.name).parts or not allowed(info.name):
                raise CacheError(f"{archive}: member {info.name} is outside {allowed_roots}")
            target = ws / info.name
            if info.isdir():
                target.mkdir(parents=True, exist_ok=True)
            else:
                target.parent.mkdir(parents=True, exist_ok=True)
            # A symlink extracted earlier must not redirect later members out of the workspace.
            if not (target if info.isdir() else target.parent).resolve().is_relative_to(ws):
                raise CacheError(f"{archive}: member {info.name} resolves outside the workspace")
            if info.isdir():
                continue
            if target.is_symlink() or target.exists():
                target.unlink()
            if info.issym():
                target.symlink_to(from_placeholders(info.linkname.encode(), ws, env).decode())
                continue
            data = tar.extractfile(info).read()
            if is_text(data):
                data = from_placeholders(data, ws, env)
            target.write_bytes(data)
            os.chmod(target, info.mode)


def remove_package_output(ws: Path, name: str) -> None:
    for d in (ws / "build" / name, ws / "install" / name):
        if d.is_symlink() or d.is_file():
            d.unlink()
        elif d.exists():
            shutil.rmtree(d)


def cache_dir(env_name: str) -> Path:
    base = Path(os.environ.get("XDG_CACHE_HOME", Path.home() / ".cache")) / "bitbots_build"
    return Path(os.environ.get("BITBOTS_BUILD_CACHE_DIR", base)) / f"{platform.machine()}-{env_name}"


def colcon(args: list[str]) -> int:
    return subprocess.call(["colcon", "build", *args])


def restore_package(ws: Path, env: Path, archive: Path, name: str, stamp: str) -> None:
    """Replace a package's build and install output with a cache entry. Runs in a worker process."""
    remove_package_output(ws, name)
    try:
        unpack(ws, env, archive, [f"build/{name}", f"install/{name}"])
    except tarfile.TarError as e:
        raise CacheError(f"{archive} for {name} is not a valid cache entry: {e}") from e
    (ws / "build" / name / STAMP_NAME).write_text(stamp)


def drop_workspace_from_sys_path(ws: Path) -> None:
    """Remove workspace build and install directories from the module search path.

    The pixi activation puts every workspace package on PYTHONPATH. Restoring deletes those directories while
    worker processes may still import standard library modules lazily, and scanning a directory deleted on NFS
    fails with ESTALE instead of being skipped. This script never imports workspace packages.
    """
    outputs = [ws / "build", ws / "install"]
    sys.path[:] = [p for p in sys.path if not any(Path(p).resolve().is_relative_to(o) for o in outputs)]


def clear_all_stamps(ws: Path) -> None:
    """A build outside the cache's control may change any package, so no stamp can be trusted afterwards."""
    for stamp in (ws / "build").glob(f"*/{STAMP_NAME}"):
        stamp.unlink()


def main(argv: list[str]) -> int:
    ws = Path.cwd().resolve()
    drop_workspace_from_sys_path(ws)
    if os.environ.get("BITBOTS_BUILD_CACHE", "1") == "0":
        log("BITBOTS_BUILD_CACHE=0, running plain colcon build")
        clear_all_stamps(ws)
        return colcon(argv)
    if any(a.startswith(SELECTION_PREFIX) and a != SKIP_OPTION for a in argv):
        log("Package selection given, bypassing the build cache")
        clear_all_stamps(ws)
        return colcon(argv)
    if not (ws / "src").is_dir():
        log(f"ERROR: run from the workspace root, {ws / 'src'} is missing")
        return 1
    env_value, env_name = os.environ.get("CONDA_PREFIX"), os.environ.get("PIXI_ENVIRONMENT_NAME")
    if not env_value or not env_name:
        log("ERROR: CONDA_PREFIX or PIXI_ENVIRONMENT_NAME is not set. Run through 'pixi run build'.")
        return 1
    env = Path(env_value).resolve()

    start = time.time()
    patterns = ignore_patterns(ws)
    packages = discover_packages(ws, patterns)
    hasher = FileHasher(ws / "build" / ".smart_build_hashes.json")
    env_fp = environment_fingerprint(env, env_name)
    # Skipped packages still contribute to their dependents' keys, they are only left out of the build.
    keys = compute_keys(ws, packages, hasher, env_fp, argv, patterns)
    hasher.save()
    for name in skipped_packages(argv):
        keys.pop(name, None)
    cache = cache_dir(env_name)
    cache.mkdir(parents=True, exist_ok=True)

    def stamp_path(name: str) -> Path:
        return ws / "build" / name / STAMP_NAME

    def stamp_text(name: str) -> str:
        # The workspace path is part of the stamp: a copied workspace still points to the old path.
        return f"{keys[name]}\n{ws}"

    up_to_date, restore, build = [], [], []
    for name, key in keys.items():
        stamp = stamp_path(name)
        if stamp.exists() and stamp.read_text() == stamp_text(name) and (ws / "install" / name).exists():
            up_to_date.append(name)
        elif (cache / f"{key}.tar").exists():
            restore.append(name)
        else:
            build.append(name)
    log(f"{len(up_to_date)} up to date, {len(restore)} from cache, {len(build)} to build ({time.time() - start:.1f}s)")

    # colcon marks its build directory as ignored, otherwise the package.xml files in it are found as duplicates.
    (ws / "build").mkdir(exist_ok=True)
    (ws / "build" / "COLCON_IGNORE").touch()
    # Processes, not threads: unpacking rewrites placeholders in Python and would be serialized by the GIL.
    with ProcessPoolExecutor(max(1, min(len(restore), os.cpu_count() or 1))) as pool:
        futures = [pool.submit(restore_package, ws, env, cache / f"{keys[n]}.tar", n, stamp_text(n)) for n in restore]
        for future in futures:
            future.result()
    if restore:
        log(f"Restored: {' '.join(sorted(restore))}")

    rc = 0
    if build:
        log(f"Building: {' '.join(sorted(build))}")
        # A failed or interrupted build leaves partial output, which must never count as up to date.
        for name in build:
            stamp_path(name).unlink(missing_ok=True)
        build_start = time.time()
        rc = colcon([*argv, "--packages-select", *build])

        def do_pack(name: str) -> None:
            rc_file = ws / "build" / name / "colcon_build.rc"
            if not rc_file.exists() or rc_file.stat().st_mtime < build_start or rc_file.read_text().strip() != "0":
                return
            pack(ws, env, [ws / "build" / name, ws / "install" / name], cache / f"{keys[name]}.tar")
            stamp_path(name).write_text(stamp_text(name))

        with ThreadPoolExecutor(8) as pool:
            list(pool.map(do_pack, build))

    prefix_archive = cache / f"{prefix_key(env_fp, argv)}.tar"
    prefix_files = [p for p in (ws / "install").glob("*") if p.is_file()] if (ws / "install").exists() else []
    if not (ws / "install" / "setup.sh").exists() and prefix_archive.exists():
        unpack(ws, env, prefix_archive, ["install/*"])
    elif prefix_files and not prefix_archive.exists():
        pack(ws, env, prefix_files, prefix_archive)
    if not (ws / "install" / "setup.sh").exists():
        log("ERROR: install/setup.sh is missing and not in the cache. Run 'BITBOTS_BUILD_CACHE=0 pixi run build'.")
        return rc or 1

    log(f"Done in {time.time() - start:.1f}s")
    return rc


if __name__ == "__main__":
    try:
        sys.exit(main(sys.argv[1:]))
    except CacheError as e:
        log(f"ERROR: {e}")
        log("Delete the named cache file, or run 'BITBOTS_BUILD_CACHE=0 pixi run build'.")
        sys.exit(1)
