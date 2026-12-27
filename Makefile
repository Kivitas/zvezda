# ZVEZDA developer commands. Run from the repository root.
PYTHON ?= python3
CFS1_OUT := ../recordings/tmp/cfs1.mcap
CFS1_REPORTS := ../recordings/tmp/reports/cfs1

.PHONY: help sim core ui test test-ui lint fmt trace cfs1 replay

help:
	@echo "make sim    - start the core API (http://localhost:8000) and the UI (http://localhost:5173)"
	@echo "make core   - run the core API on http://localhost:8000"
	@echo "make ui     - run the UI dev server on http://localhost:5173"
	@echo "make cfs1   - headless run of the CFS-1 scenario (recording + incident reports)"
	@echo "make replay - replay the CFS-1 recording and check outputs are identical"
	@echo "make test   - pytest in core/"
	@echo "make test-ui- vitest in ui/"
	@echo "make lint   - ruff check (core and tools)"
	@echo "make fmt    - ruff format (core and tools)"
	@echo "make trace  - regenerate docs/traceability.md"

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

lint:
	$(PYTHON) -m ruff check --config core/pyproject.toml core tools

fmt:
	$(PYTHON) -m ruff format --config core/pyproject.toml core tools

trace:
	$(PYTHON) tools/traceability.py
