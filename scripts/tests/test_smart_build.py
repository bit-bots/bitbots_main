"""Tests for smart_build.py. Run with: pixi run -e default pytest scripts/tests/test_smart_build.py"""

import io
import os
import sys
import tarfile
import tempfile
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import smart_build as sb  # noqa: E402

ARGS = ["--symlink-install", "--cmake-args", "-DX=1"]


def write(path: Path, text: str) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text)
    return path


def package_xml(name: str, build_type: str = "ament_cmake", deps: tuple = ()) -> str:
    dep_tags = "".join(f"<depend>{d}</depend>" for d in deps)
    return (
        f"<package><name>{name}</name>{dep_tags}<exec_depend>exec_only</exec_depend>"
        f"<export><build_type>{build_type}</build_type></export></package>"
    )


def make_ws(root: Path) -> Path:
    write(root / "src/msgs/package.xml", package_xml("msgs"))
    write(root / "src/msgs/msg/A.msg", "int32 a")
    write(root / "src/pylib/package.xml", package_xml("pylib", "ament_python", ("msgs",)))
    write(root / "src/pylib/setup.py", "setup()")
    write(root / "src/pylib/pylib/core.py", "X = 1")
    write(root / "src/node/package.xml", package_xml("node", deps=("pylib", "external_pkg")))
    write(root / "src/node/src/main.cpp", "int main(){}")
    write(root / "src/other/package.xml", package_xml("other"))
    write(root / "src/ignored/COLCON_IGNORE", "")
    write(root / "src/ignored/package.xml", package_xml("ignored"))
    return root


def keys_of(ws: Path, args: list[str] = ARGS) -> dict[str, str]:
    patterns = sb.ignore_patterns(ws)
    packages = sb.discover_packages(ws, patterns)
    hasher = sb.FileHasher(ws / "build/.hashes.json")
    return sb.compute_keys(ws, packages, hasher, "envfp", args, patterns)


def test_discovery_and_dependencies():
    with tempfile.TemporaryDirectory() as tmp:
        ws = make_ws(Path(tmp))
        packages = sb.discover_packages(ws, sb.ignore_patterns(ws))
        assert sorted(packages) == ["msgs", "node", "other", "pylib"], "COLCON_IGNORE must hide packages"
        assert packages["node"]["deps"] == ["pylib"], "only workspace build deps count"
        assert packages["pylib"]["type"] == "ament_python"


def test_key_propagates_to_dependents_only():
    with tempfile.TemporaryDirectory() as tmp:
        ws = make_ws(Path(tmp))
        before = keys_of(ws)
        write(ws / "src/msgs/msg/A.msg", "int32 b")
        after = keys_of(ws)
        assert all(before[p] != after[p] for p in ("msgs", "pylib", "node"))
        assert before["other"] == after["other"]


def test_python_edit_needs_no_rebuild_with_symlink_install():
    with tempfile.TemporaryDirectory() as tmp:
        ws = make_ws(Path(tmp))
        before = keys_of(ws)
        write(ws / "src/pylib/pylib/core.py", "X = 2")
        assert keys_of(ws) == before, "editing an existing .py file is covered by the symlink"
        assert keys_of(ws, ["--cmake-args", "-DX=1"])["pylib"] != keys_of(ws, ["--cmake-args", "-DX=2"])["pylib"]
        write(ws / "src/pylib/pylib/new.py", "")
        assert keys_of(ws)["pylib"] != before["pylib"], "a new file needs a rebuild"
        before = keys_of(ws)
        write(ws / "src/pylib/setup.py", "setup(name='x')")
        assert keys_of(ws)["pylib"] != before["pylib"], "setup.py is executed at build time"


def test_python_edit_counts_without_symlink_install():
    with tempfile.TemporaryDirectory() as tmp:
        ws = make_ws(Path(tmp))
        args = ["--cmake-args", "-DX=1"]
        before = keys_of(ws, args)
        write(ws / "src/pylib/pylib/core.py", "X = 2")
        assert keys_of(ws, args)["pylib"] != before["pylib"]


def test_ignored_files_do_not_change_keys():
    with tempfile.TemporaryDirectory() as tmp:
        ws = make_ws(Path(tmp))
        before = keys_of(ws)
        write(ws / "src/node/__pycache__/x.cpython-312.pyc", "junk")
        write(ws / "src/node/tool.pyc", "junk")
        write(ws / "src/node/.pytest_cache/v/cache/nodeids", "[]")
        assert keys_of(ws) == before


def test_cargo_workspace_files_are_part_of_cargo_package_keys():
    with tempfile.TemporaryDirectory() as tmp:
        ws = make_ws(Path(tmp))
        write(ws / "src/node/Cargo.toml", "[package]")
        write(ws / "Cargo.lock", "v1")
        before = keys_of(ws)
        write(ws / "Cargo.lock", "v2")
        after = keys_of(ws)
        assert before["node"] != after["node"], "a dependency bump must rebuild Cargo packages"
        assert before["other"] == after["other"], "packages without Cargo.toml do not depend on the lock file"


def test_only_relevant_args_enter_the_key():
    assert sb.key_relevant_args([*ARGS, "--parallel-workers", "2"]) == ARGS
    assert sb.key_relevant_args([*ARGS, "--packages-skip", "a", "b"]) == ARGS
    # colcon keeps the last --cmake-args, so a second one must change the key.
    assert sb.key_relevant_args([*ARGS, "--cmake-args", "-DX=2"]) != ARGS


def test_last_packages_skip_wins():
    assert sb.skipped_packages(["--packages-skip", "a", "--cmake-args", "-D", "--packages-skip", "b"]) == {"b"}


def test_placeholders_match_whole_paths_only():
    ws, env = Path("/x/ws"), Path("/x/ws/.pixi/envs/default")
    data = b"/x/ws/src /x/ws_other /x/ws/.pixi/envs/default/bin /x/ws"
    packed = sb.to_placeholders(data, ws, env)
    assert packed == b"@@BITBOTS_WORKSPACE@@/src /x/ws_other @@BITBOTS_PIXI_ENV@@/bin @@BITBOTS_WORKSPACE@@"
    assert sb.from_placeholders(packed, Path("/y"), Path("/e")) == b"/y/src /x/ws_other /e/bin /y"


def test_pack_and_unpack_relocate_paths():
    with tempfile.TemporaryDirectory() as tmp:
        a, b = make_ws(Path(tmp) / "a"), make_ws(Path(tmp) / "b")
        env_a, env_b = a / ".pixi/env", b / ".pixi/env"
        build, install = a / "build/node", a / "install/node"
        write(build / "CMakeCache.txt", f"DIR={build}\nPY={env_a}/bin/python\n")
        write(build / "obj.o", "object file")
        (build / "binary").write_bytes(b"\0ELF" + str(a).encode())
        write(a / "build/cargo_target/libx.so", "shared")
        (install / "lib").mkdir(parents=True)
        (install / "share/empty").mkdir(parents=True)
        (install / "lib/binary").symlink_to(build / "binary")
        (install / "lib/main.cpp").symlink_to(a / "src/node/src/main.cpp")
        (install / "lib/libx.so").symlink_to(a / "build/cargo_target/libx.so")
        archive = Path(tmp) / "node.tar"
        (build / "tool").write_text("#!/bin/sh")
        (build / "tool").chmod(0o755)
        sb.pack(a, env_a, [build, install], archive)
        assert not list(Path(tmp).glob("*.tmp*")), "no temporary files are left"

        sb.unpack(b, env_b, archive, ["build/node", "install/node"])
        assert (b / "build/node/tool").stat().st_mode & 0o777 == 0o755
        assert (b / "build/node/CMakeCache.txt").stat().st_mtime > time.time() - 60, (
            "restored files must be newer than older local objects, so make rebuilds dependents"
        )
        assert (b / "build/node/CMakeCache.txt").read_text() == f"DIR={b}/build/node\nPY={env_b}/bin/python\n"
        assert not (b / "build/node/obj.o").exists(), "object files are not cached"
        assert (b / "build/node/binary").read_bytes() == b"\0ELF" + str(a).encode(), "binaries are not rewritten"
        assert os.readlink(b / "install/node/lib/binary") == str(b / "build/node/binary")
        assert os.readlink(b / "install/node/lib/main.cpp") == str(b / "src/node/src/main.cpp")
        libx = b / "install/node/lib/libx.so"
        assert not libx.is_symlink() and libx.read_text() == "shared", "links to other outputs are copied"
        assert (b / "install/node/share/empty").is_dir()


def test_unpack_rejects_members_outside_its_package():
    with tempfile.TemporaryDirectory() as tmp:
        ws, outside = Path(tmp) / "ws", Path(tmp) / "outside"
        ws.mkdir()
        outside.mkdir()
        cases = {
            "escape.tar": [("install/node/l", str(outside)), ("install/node/l/pwn", None)],
            "other.tar": [("install/other/x", None)],
            "src.tar": [("src/node/x", None)],
        }
        for archive_name, members in cases.items():
            archive = Path(tmp) / archive_name
            with tarfile.open(archive, "w") as tar:
                for name, link in members:
                    info = tarfile.TarInfo(name)
                    if link:
                        info.type, info.linkname = tarfile.SYMTYPE, link
                    tar.addfile(info, None if link else io.BytesIO(b""))
            try:
                sb.unpack(ws, ws / "env", archive, ["build/node", "install/node"])
            except sb.CacheError:
                pass
            else:
                raise AssertionError(f"{archive_name} was extracted")
        assert not list(outside.iterdir()), "nothing may be written outside the workspace"


class FakeColcon:
    """Stands in for colcon build: writes build and install output, fails for the given packages."""

    def __init__(self, ws: Path, fail: tuple = ()):
        self.ws, self.fail, self.calls = ws, fail, []

    def __call__(self, args: list[str]) -> int:
        selected = args[args.index("--packages-select") + 1 :] if "--packages-select" in args else []
        self.calls.append(selected)
        for name in selected:
            write(self.ws / "build" / name / "out.txt", f"built in {self.ws}")
            write(self.ws / "build" / name / "CTestTestfile.cmake", "add_test(lint)")
            write(self.ws / "install" / name / "share" / "marker", name)
            write(self.ws / "build" / name / "colcon_build.rc", "1" if name in self.fail else "0")
        write(self.ws / "install/setup.sh", f"PREFIX={self.ws}/install")
        return 1 if any(n in self.fail for n in selected) else 0


def run_main(ws: Path, cache: Path, fake: FakeColcon, env: dict | None = None) -> int:
    (ws / ".pixi/env/conda-meta").mkdir(parents=True, exist_ok=True)
    old_env, old_cwd, old_colcon = dict(os.environ), Path.cwd(), sb.colcon
    os.environ.update(
        {"CONDA_PREFIX": str(ws / ".pixi/env"), "PIXI_ENVIRONMENT_NAME": "test", "BITBOTS_BUILD_CACHE_DIR": str(cache)}
    )
    os.environ.update(env or {})
    os.chdir(ws)
    sb.colcon = fake
    try:
        return sb.main(list(ARGS))
    finally:
        sb.colcon = old_colcon
        os.chdir(old_cwd)
        os.environ.clear()
        os.environ.update(old_env)


def test_main_partial_failure_then_restore_elsewhere():
    with tempfile.TemporaryDirectory() as tmp:
        ws, cache = make_ws(Path(tmp) / "ws"), Path(tmp) / "cache"
        fake = FakeColcon(ws, fail=("node",))
        assert run_main(ws, cache, fake) == 1
        assert sorted(fake.calls[0]) == ["msgs", "node", "other", "pylib"]
        assert not (ws / "build/node" / sb.STAMP_NAME).exists(), "a failed package is never stamped"
        assert len(list((cache / f"{os.uname().machine}-test").glob("*.tar"))) == 4, "3 packages + prefix"

        fake = FakeColcon(ws)
        assert run_main(ws, cache, fake) == 0
        assert fake.calls == [["node"]], "only the failed package is built again"
        assert run_main(ws, cache, fake) == 0 and fake.calls == [["node"]], "then nothing is built"

        ws2 = make_ws(Path(tmp) / "ws2")
        fake2 = FakeColcon(ws2)
        assert run_main(ws2, cache, fake2) == 0
        assert fake2.calls == [], "everything comes from the cache"
        assert (ws2 / "build/node/out.txt").read_text() == f"built in {ws2}"
        assert (ws2 / "build/node/CTestTestfile.cmake").exists(), "colcon test runs ctest in the build directory"
        assert (ws2 / "install/setup.sh").read_text() == f"PREFIX={ws2}/install"


def test_stamps_are_cleared_before_a_build_and_by_bypasses():
    with tempfile.TemporaryDirectory() as tmp:
        ws, cache = make_ws(Path(tmp) / "ws"), Path(tmp) / "cache"
        assert run_main(ws, cache, FakeColcon(ws)) == 0
        original = (ws / "src/node/src/main.cpp").read_text()
        write(ws / "src/node/src/main.cpp", "edited")
        # The build of the edited package fails, then the edit is reverted: the partial output must not count.
        assert run_main(ws, cache, FakeColcon(ws, fail=("node",))) == 1
        write(ws / "src/node/src/main.cpp", original)
        fake = FakeColcon(ws)
        assert run_main(ws, cache, fake) == 0 and fake.calls == [], "restored from cache, not kept as up to date"
        assert (ws / "build/node/colcon_build.rc").read_text() == "0"

        assert run_main(ws, cache, FakeColcon(ws), {"BITBOTS_BUILD_CACHE": "0"}) == 0
        assert not list((ws / "build").glob(f"*/{sb.STAMP_NAME}")), "a plain colcon build invalidates all stamps"


def test_broken_cache_entry_fails_loudly():
    with tempfile.TemporaryDirectory() as tmp:
        ws, cache = make_ws(Path(tmp) / "ws"), Path(tmp) / "cache"
        assert run_main(ws, cache, FakeColcon(ws)) == 0
        for archive in (cache / f"{os.uname().machine}-test").glob("*.tar"):
            archive.write_bytes(b"not a tar archive")
        ws2 = make_ws(Path(tmp) / "ws2")
        try:
            run_main(ws2, cache, FakeColcon(ws2))
        except sb.CacheError as e:
            assert ".tar" in str(e), "the error names the broken file"
        else:
            raise AssertionError("a corrupt cache entry must stop the build, not be ignored")


def test_workspace_outputs_are_dropped_from_sys_path():
    with tempfile.TemporaryDirectory() as tmp:
        ws = Path(tmp)
        keep = str(ws / "src/pylib")
        dropped = [str(ws / "install/pylib/lib/python3.12/site-packages"), str(ws / "build/pylib")]
        old = list(sys.path)
        sys.path[:] = [keep, *dropped, *old]
        try:
            sb.drop_workspace_from_sys_path(ws)
            assert keep in sys.path and not any(d in sys.path for d in dropped)
        finally:
            sys.path[:] = old


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
    print("all smart_build tests passed")
