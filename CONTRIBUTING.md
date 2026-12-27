# Contributing to ZVEZDA

Thank you for helping. ZVEZDA is a lab rig and a teaching project, so clear, honest changes are the
most useful ones. Read [docs/plan.md](docs/plan.md) and [CONTRACTS.md](CONTRACTS.md) first.

## Set up

Option A, local:

```sh
# Python 3.12+ and Node 22
python3 -m venv .venv && . .venv/bin/activate
pip install -e core ruff pytest
cd ui && npm ci   # once ui/ is in place
```

Option B, dev container: open the repository in VS Code or GitHub Codespaces. The `.devcontainer/`
configuration installs Python 3.12, Node 22, the core package, ruff and pytest.

Option C, Docker: `docker compose up --build` (see `docker-compose.yml`).

## Tests and checks

Run these before you open a pull request. CI runs the same checks.

```sh
make test     # pytest in core/
make lint     # ruff check on core/ and tools/
make fmt      # ruff format on core/ and tools/
make trace    # regenerate docs/traceability.md
```

- Line length is 110 (set in `core/pyproject.toml`). Use type hints and docstrings on public API.
- Every requirement in `requirements/*.yaml` needs a test. Name the test after the requirement, or put the
  ID in its docstring, for example `test_ZV_FDIR_002_host_loss` or a docstring that says `ZV-FDIR-002`.
  `make trace` links it to the requirement. Function names cannot contain hyphens, so use underscores there.
- `docs/traceability.md` is generated. Do not edit it by hand. CI fails if it is out of date.

## Commit and pull request style

- Short subject line in the imperative mood, under 72 characters, for example `twin: add lab convection term`.
- Use a prefix for the area: `core`, `twin`, `anomaly`, `fdir`, `tc`, `ccsds`, `record`, `api`, `ui`, `proto`,
  `config`, `scenarios`, `docs`, `deploy`, `ci`, `tools`.
- Explain the why in the body when it is not obvious from the diff.
- Keep changes to one area where you can. Do not change shared contracts (`core/zvezda/messages.py`,
  `CONTRACTS.md`, `docs/plan.md`) without raising an issue first.
- Note any new dependency in the pull request. Core has a small dependency list on purpose.

## Areas

| Area | Path |
|---|---|
| Thermal, power and orbit twin | `core/zvezda/twin/`, `config/thermal/` |
| Anomaly engine | `core/zvezda/anomaly/` |
| Autopsy | `core/zvezda/autopsy/`, `config/autopsy/` |
| FDIR and telecommands | `core/zvezda/fdir/`, `core/zvezda/tc/` |
| Wire formats and recording | `proto/`, `core/zvezda/ccsds/`, `core/zvezda/record/` |
| Sim runner, scenarios, HTTP API | `core/zvezda/sim/`, `core/zvezda/api/`, `scenarios/` |
| UI | `ui/` |
| Repo, docs, CI, tools | root files, `docs/`, `requirements/`, `tools/`, `.github/`, `.devcontainer/`, `deploy/` |

## Safety-related changes

Anything that touches heaters, the supervisor, telecommand arming or interlocks needs an extra
review and a test that matches a requirement ID (see [docs/safety.md](docs/safety.md)). Do not
weaken a limit check to make a test pass.

## Licence

By contributing, you agree that your code is licensed under Apache-2.0, hardware under CERN-OHL-S-2.0,
and documentation under CC-BY-4.0, as described in the README.
