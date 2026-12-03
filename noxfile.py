#!/usr/bin/env -S uv run --script --quiet
# Copyright (c) 2026 Chair for Design Automation, TUM
# Copyright (c) 2026 Munich Quantum Software Company GmbH
# All rights reserved.
#
# SPDX-License-Identifier: MIT
#
# Licensed under the MIT License

# /// script
# dependencies = [
#   "nox>=2026.10.20",
#   "mqt-nox~=1.0.2",
# ]
# ///

"""Nox sessions."""

from __future__ import annotations

import os
import re
import shutil
import tempfile
from pathlib import Path

import mqt.nox
import nox
from mqt.nox import utils

nox.needs_version = ">=2026.10.20"
nox.options.default_venv_backend = "uv"

PYTHON_ALL_VERSIONS = ["3.11", "3.12", "3.13", "3.14", "3.15"]

SCHEMA_DIR = Path("schemas")
GENERATED_CPP_DIR = Path("include") / "mqt-scpd" / "flatbuffers"
GENERATED_PYTHON_DIR = Path("python") / "mqt" / "scpd" / "flatbuffers"
# Python reads and writes the chip, the configuration and the stage artifacts itself. The DRC report
# is written as JSON, which Python reads without generated code.
PYTHON_ONLY_CPP_SCHEMAS = {"drc.fbs"}


@nox.session(reuse_venv=True, default=True)
def lint(session: nox.Session) -> None:
    """Run the linter."""
    mqt.nox.lint(session)


@nox.session(python=PYTHON_ALL_VERSIONS, reuse_venv=True, default=True)
def tests(session: nox.Session) -> None:
    """Run the test suite."""
    if os.environ.get("GITHUB_ACTIONS") != "true" or session.python != "3.14":
        mqt.nox.tests(session, build_isolation=False)
        return

    workflow = Path(".github/workflows/benchmarks.yml").read_text(encoding="utf-8")
    pin = re.search(r"(?m)^ +repository: cda-tum/planar-superconducting-pd\n +ref: ([0-9a-f]{40})$", workflow)
    if pin is None:
        session.error("Expected a pinned benchmark checkout in benchmarks.yml")

    with tempfile.TemporaryDirectory(prefix="mqt-scpd-benchmarks-") as data:
        session.run("git", "-C", data, "init", external=True)
        session.run(
            "git",
            "-C",
            data,
            "fetch",
            "--depth=1",
            "https://github.com/cda-tum/planar-superconducting-pd.git",
            pin[1],
            external=True,
        )
        session.run("git", "-C", data, "checkout", "--detach", "FETCH_HEAD", external=True)
        session.env["MQT_SCPD_BENCHMARKS"] = data
        mqt.nox.tests(session, build_isolation=False)


@nox.session(python=PYTHON_ALL_VERSIONS, reuse_venv=True, default=True)
def minimums(session: nox.Session) -> None:
    """Test the minimum versions of dependencies."""
    mqt.nox.minimums(session, build_isolation=False)


@nox.session(python="3.14", reuse_venv=True)
def benchmarks(session: nox.Session) -> None:
    """Check the benchmark chips of planar-superconducting-pd.

    Set ``MQT_SCPD_BENCHMARKS`` to a clone of https://github.com/cda-tum/planar-superconducting-pd.
    CI checks out the commit that ``.github/workflows/benchmarks.yml`` pins.
    """
    if not os.environ.get("MQT_SCPD_BENCHMARKS"):
        session.error("set MQT_SCPD_BENCHMARKS to a clone of https://github.com/cda-tum/planar-superconducting-pd")
    mqt.nox.tests(session, build_isolation=False, pytest_args=["test/python/benchmarks"])


@nox.session(python="3.14", reuse_venv=True)
def docs(session: nox.Session) -> None:
    """Build the docs.

    Use "--non-interactive" to avoid serving. Pass "-b linkcheck" to check links.
    """
    utils.install(session, build_isolation=False, groups=["docs"])
    # build the C++ API docs using doxygen
    with session.chdir("docs"):
        if shutil.which("doxygen") is None:
            session.error("doxygen is required to build the C++ API docs")

        Path("_build/doxygen").mkdir(parents=True, exist_ok=True)
        session.run("doxygen", "Doxyfile", external=True)
        Path("api/cpp").mkdir(parents=True, exist_ok=True)
        session.run(
            "breathe-apidoc",
            "-o",
            "api/cpp",
            "-m",
            "-f",
            "-g",
            "namespace",
            "_build/doxygen/xml/",
            external=True,
        )

    utils.run_sphinx(session)


def _find_flatc(build_dir: Path) -> Path:
    """Locate the flatc executable that the C++ build produced.

    Returns:
        The path to the executable.

    Raises:
        FileNotFoundError: If the build directory holds no flatc executable.
    """
    candidates = [
        path
        for path in (build_dir / "_deps" / "flatbuffers-build").glob("flatc*")
        if path.is_file() and path.suffix in {"", ".exe"}
    ]
    if not candidates:
        msg = f"flatc was not built under {build_dir}"
        raise FileNotFoundError(msg)
    return candidates[0].resolve()


@nox.session(reuse_venv=True, venv_backend="uv")
def schemas(session: nox.Session) -> None:
    """Regenerate the C++ and Python code from the FlatBuffers schemas.

    The session builds ``flatc`` from the FlatBuffers source that the C++ build fetches, so the
    generator always matches the runtime. Pass ``--check`` to fail when the committed code is stale.
    """
    check = "--check" in session.posargs
    if shutil.which("cmake") is None:
        session.install("cmake")
    if shutil.which("ninja") is None:
        session.install("ninja")

    build_dir = Path("build") / "schemas"
    session.run(
        "cmake",
        "-S",
        ".",
        "-B",
        str(build_dir),
        "-G",
        "Ninja",
        "-DCMAKE_BUILD_TYPE=Release",
        "-DMQT_SCPD_BUILD_FLATC=ON",
        "-DBUILD_MQT_SCPD_TESTS=OFF",
        external=True,
    )
    session.run("cmake", "--build", str(build_dir), "--target", "flatc", external=True)
    flatc = _find_flatc(build_dir)

    # Remove the output of schemas and types that no longer exist before regenerating.
    for stale in [
        *GENERATED_CPP_DIR.glob("*.hpp"),
        *(path for path in GENERATED_PYTHON_DIR.rglob("*.py*") if path.name != "__init__.py"),
    ]:
        stale.unlink()

    schema_names = sorted(path.name for path in SCHEMA_DIR.glob("*.fbs"))
    with session.chdir(SCHEMA_DIR):
        session.run(
            str(flatc),
            "--cpp",
            "--gen-object-api",
            "--gen-compare",
            "--scoped-enums",
            # The type tables these emit let the core render an artifact as JSON from the schema
            # itself, so that no second field list has to be kept in step with it.
            "--reflect-types",
            "--reflect-names",
            "--cpp-std",
            "c++17",
            "--filename-suffix",
            "",
            "--filename-ext",
            "hpp",
            "--include-prefix",
            "mqt-scpd/flatbuffers",
            "--warnings-as-errors",
            "-o",
            str(Path("..") / GENERATED_CPP_DIR),
            *schema_names,
            external=True,
        )

    # flatc writes one Python module per type into the directories of the schema namespace, one
    # subpackage per schema, together with empty package initializers and a stub per module. Only
    # the modules are wanted; they keep their inline annotations, and the package initializers are
    # hand-written.
    python_schema_names = [name for name in schema_names if name not in PYTHON_ONLY_CPP_SCHEMAS]
    with tempfile.TemporaryDirectory() as temp_dir_name, session.chdir(SCHEMA_DIR):
        session.run(
            str(flatc),
            "--python",
            "--gen-object-api",
            "--python-typing",
            "--python-decode-obj-api-strings",
            "--warnings-as-errors",
            "-o",
            temp_dir_name,
            *python_schema_names,
            external=True,
        )
        generated = Path(temp_dir_name) / "mqt" / "scpd" / "flatbuffers"
        for module in sorted(generated.rglob("*.py")):
            if module.name != "__init__.py":
                target = Path("..") / GENERATED_PYTHON_DIR / module.relative_to(generated)
                target.parent.mkdir(parents=True, exist_ok=True)
                shutil.copyfile(module, target)

    if check:
        status = session.run(
            "git",
            "status",
            "--porcelain",
            "--",
            str(GENERATED_CPP_DIR),
            str(GENERATED_PYTHON_DIR),
            external=True,
            silent=True,
        )
        if status and status.strip():
            session.log(status)
            session.error("The committed schema-generated code is stale. Run `uvx nox -s schemas` and commit it.")


@nox.session(reuse_venv=True)
def stubs(session: nox.Session) -> None:
    """Generate type stubs for Python bindings using nanobind."""
    mqt.nox.stubs(session, modules=["mqt.scpd.pyscpd"])


if __name__ == "__main__":
    nox.main()
