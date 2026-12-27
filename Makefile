# ZVEZDA developer commands. Run from the repository root.
PYTHON ?= python3

.PHONY: help sim core ui test lint fmt trace

help:
	@echo "make sim    - print how to start the simulation (core API + UI)"
	@echo "make core   - run the core API on http://localhost:8000"
	@echo "make ui     - run the UI dev server on http://localhost:5173"
	@echo "make test   - pytest in core/"
	@echo "make lint   - ruff check (core and tools)"
	@echo "make fmt    - ruff format (core and tools)"
	@echo "make trace  - regenerate docs/traceability.md"

# Placeholder entry point: the simulation runner is not built yet.
# Once it exists, `make sim` will start the API and UI in one command (ZV-SYS-001).
sim:
	@echo "Start the simulation in two terminals:"
	@echo "  terminal 1:  make core"
	@echo "  terminal 2:  make ui"
	@echo "Then open http://localhost:5173"
	@echo "(Placeholder: the sim runner and UI are not complete yet.)"

core:
	cd core && $(PYTHON) -m uvicorn zvezda.api.app:app --port 8000

ui:
	cd ui && npm run dev

test:
	cd core && $(PYTHON) -m pytest

lint:
	$(PYTHON) -m ruff check --config core/pyproject.toml core tools

fmt:
	$(PYTHON) -m ruff format --config core/pyproject.toml core tools

trace:
	$(PYTHON) tools/traceability.py
