# ZVEZDA developer commands. Run from the repository root.
PYTHON ?= python3
FW_BUILD_DIR ?= firmware/host/build
CFS1_OUT := ../recordings/tmp/cfs1.mcap
CFS1_REPORTS := ../recordings/tmp/reports/cfs1

.PHONY: help sim core ui test test-ui build-ui test-fw clean-fw lint fmt trace check-trace check-gen \
	fpga-lint fpga-sim fpga-formal fpga benchmarks all-checks cfs1 replay

help:
	@echo "make sim         - start the core API (http://localhost:8000) and the UI (http://localhost:5173)"
	@echo "make core        - run the core API on http://localhost:8000"
	@echo "make ui          - run the UI dev server on http://localhost:5173"
	@echo "make cfs1        - headless run of the CFS-1 scenario (recording + incident reports)"
	@echo "make replay      - replay the CFS-1 recording and check outputs are identical"
	@echo "make test        - pytest in core/"
	@echo "make test-ui     - vitest in ui/"
	@echo "make build-ui    - production Vite/TypeScript build in ui/"
	@echo "make test-fw     - CMake build + ctest for firmware/host (FW_BUILD_DIR=$(FW_BUILD_DIR))"
	@echo "make clean-fw    - remove $(FW_BUILD_DIR)"
	@echo "make lint        - ruff check (core and tools)"
	@echo "make fmt         - ruff format (core and tools)"
	@echo "make trace       - regenerate docs/traceability.md"
	@echo "make check-trace - verify docs/traceability.md matches requirements/ and tests"
	@echo "make check-gen   - verify generated FW, FPGA, and telemetry-dictionary files (--check)"
	@echo "make fpga-lint   - Verilator lint on fpga/rtl"
	@echo "make fpga-sim    - Icarus cocotb + Verilator replay-injection tests"
	@echo "make fpga-formal - SymbiYosys formal proofs (fpga/formal)"
	@echo "make fpga        - full FPGA verification (lint + sim + sim-verilator + formal)"
	@echo "make benchmarks  - reproduce section 13 metrics and plots into docs/metrics/"
	@echo "make all-checks  - run lint, check-gen, check-trace, test, test-ui, build-ui, test-fw, and fpga"

# Starts the core API in the background and the UI dev server in the foreground.
# Ctrl-C stops the UI; the EXIT trap then stops the API.
sim:
	@echo "Core API: http://localhost:8000   UI: http://localhost:5173   (Ctrl-C stops both)"
	@(cd core && exec $(PYTHON) -m uvicorn zvezda.api.app:app --port 8000) & \
	api=$$!; \
	trap 'kill $$api 2>/dev/null' EXIT INT TERM; \
	cd ui && npm run dev

core:
	cd core && $(PYTHON) -m uvicorn zvezda.api.app:app --port 8000

ui:
	cd ui && npm run dev

cfs1:
	mkdir -p recordings/tmp/reports/cfs1
	cd core && $(PYTHON) -m zvezda.sim.run --scenario cfs1 --seed 1 --speed max \
		--out $(CFS1_OUT) --report-dir $(CFS1_REPORTS)

replay:
	cd core && $(PYTHON) -m zvezda.sim.replay $(CFS1_OUT) --report-dir $(CFS1_REPORTS)

test:
	cd core && $(PYTHON) -m pytest

test-ui:
	cd ui && npm test

build-ui:
	cd ui && npm run build

test-fw:
	cmake -S firmware/host -B $(FW_BUILD_DIR)
	cmake --build $(FW_BUILD_DIR)
	ctest --test-dir $(FW_BUILD_DIR) --output-on-failure

clean-fw:
	rm -rf $(FW_BUILD_DIR)

lint:
	$(PYTHON) -m ruff check --config core/pyproject.toml core tools

fmt:
	$(PYTHON) -m ruff format --config core/pyproject.toml core tools

trace:
	$(PYTHON) tools/traceability.py

check-trace:
	$(PYTHON) tools/traceability.py
	git diff --exit-code docs/traceability.md

check-gen:
	$(PYTHON) tools/gen_fw_config.py --check
	$(PYTHON) tools/gen_fpga_config.py --check
	$(PYTHON) tools/gen_telemetry_dict.py --check

fpga-lint:
	$(MAKE) -C fpga lint

fpga-sim:
	$(MAKE) -C fpga sim sim-verilator

fpga-formal:
	$(MAKE) -C fpga formal

fpga:
	$(MAKE) -C fpga lint sim sim-verilator formal

benchmarks:
	cd core && $(PYTHON) -m zvezda.benchmarks --out ../docs/metrics

all-checks: lint check-gen check-trace test test-ui build-ui test-fw fpga
