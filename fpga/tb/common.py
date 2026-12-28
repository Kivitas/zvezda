"""Build-and-run helper shared by every cocotb test.

Test files hold the ``@cocotb.test()`` coroutines (not named ``test_*``, so pytest ignores them)
and plain ``def test_*`` functions that call :func:`run_cocotb`.
"""
from __future__ import annotations

import hashlib
import os
from collections.abc import Mapping, Sequence
from pathlib import Path

from cocotb_tools.runner import get_results, get_runner

TB_DIR = Path(__file__).resolve().parent
FPGA_DIR = TB_DIR.parent
RTL_DIR = FPGA_DIR / "rtl"
BUILD_DIR = TB_DIR / "build"


def _verilator_supports_cocotb() -> bool:
    """Return False if installed Verilator lacks VerilatedVpi::clearEvalNeeded (cocotb 2.x)."""
    import shutil
    import subprocess

    verilator = shutil.which("verilator")
    if verilator is None:
        return False
    try:
        root = subprocess.check_output(
            [verilator, "--getenv", "VERILATOR_ROOT"], text=True
        ).strip()
    except (OSError, subprocess.CalledProcessError):
        return False
    hdr = Path(root) / "include" / "verilated_vpi.h"
    return hdr.is_file() and ("clearEvalNeeded" in hdr.read_text(encoding="utf-8", errors="ignore"))


def run_cocotb(
    module_name: str,
    sources: Sequence[str | os.PathLike],
    toplevel: str,
    parameters: Mapping[str, object] | None = None,
    simulator: str = "icarus",
    testcase: str | Sequence[str] | None = None,
    extra_env: Mapping[str, str] | None = None,
) -> None:
    """Compile ``sources`` and run the cocotb tests of ``module_name`` against ``toplevel``.

    Relative source paths are taken from ``fpga/rtl``. The ``SIM`` environment variable, when set,
    overrides ``simulator`` (used by ``make sim`` / ``make sim-verilator``).
    Raises AssertionError if any cocotb test fails.
    """
    simulator = os.environ.get("SIM") or simulator
    if simulator == "verilator" and not _verilator_supports_cocotb():
        import pytest

        pytest.skip(
            "cocotb 2.x requires VerilatedVpi::clearEvalNeeded (missing in Verilator 5.020); "
            "run `make -C fpga sim-verilator` instead"
        )
    params = dict(parameters or {})
    name = f"{toplevel}-{simulator}"
    if params:
        name += "-" + hashlib.sha1(repr(sorted(params.items())).encode()).hexdigest()[:8]
    build_dir = BUILD_DIR / name
    runner = get_runner(simulator)
    runner.build(
        sources=[p if Path(p).is_absolute() else RTL_DIR / p for p in sources],
        includes=[RTL_DIR],
        hdl_toplevel=toplevel,
        parameters=params,
        build_dir=build_dir,
        build_args=["-Wno-fatal"] if simulator == "verilator" else [],
        timescale=("1ns", "1ps"),
        always=True,
    )
    results = runner.test(
        test_module=module_name,
        hdl_toplevel=toplevel,
        build_dir=build_dir,
        testcase=testcase,
        extra_env=dict(extra_env or {}),
        timescale=("1ns", "1ps"),
    )
    total, failed = get_results(results)
    assert total > 0, f"no cocotb tests ran for {module_name}"
    assert failed == 0, f"{failed}/{total} cocotb tests failed for {module_name}"
