# Contributing

Thanks for improving `tron2_visual_grasp`. The project is maintained by LimX
Dynamics on a best-effort basis. For anything beyond a small fix, please open an
issue first so the approach can be discussed before implementation.

## Development setup

The project runs as an application through `run.sh`; it is not currently a
network-installable Python package. Create the environment from
[environment.yml](environment.yml), then launch commands through `./run.sh`.
See the [English README](README.md) or [Chinese README](README_zh.md) for
hardware and operating requirements.

## Checks

Run every hardware-free test file:

```bash
for test_file in tests/test_*.py; do
  ./run.sh shell "${test_file}"
done
```

Run the same narrow lint check used by CI (Ruff is included in the environment):

```bash
conda activate tron2_visual_grasp
python -m ruff check .
```

The lint gate intentionally selects a small set of correctness rules; do not
add a repository-wide reformat to an unrelated change. Tests use `unittest` and
must be deterministic, fast, and hardware/network-free. Prefer assertions on
behavior, error types or stable substrings rather than exact diagnostic text.

Motion or hardware changes need extra care. The offline suite, `./run.sh
dry-run` and `./run.sh detect` check perception or arithmetic only; none of
them validates a motion command. Validate every affected motion in a cleared
area, at low speed, with the emergency stop ready and an operator present.
Record the robot model, controller firmware/protocol, commit, settings changed
and observed result in the pull request. Never test a new motion command or
protocol assumption with an unattended robot. If you cannot perform the
real-robot validation, say so explicitly rather than implying it passed.

## Pull requests

1. Open an issue for non-trivial changes.
2. Keep each pull request focused and include the reason for the change.
3. Add or update tests for behavior changes and update the READMEs,
   [CHANGELOG.md](CHANGELOG.md), or [config/default.yaml](config/default.yaml)
   when relevant.
4. Describe the checks you ran and any hardware validation, including the robot
   model, controller firmware/protocol, and commit when available.
5. Target the `main` branch. Maintainers may request changes or ask for a
   smaller, separately testable follow-up.

Do not include credentials, private network details, or third-party material
that cannot be redistributed. Report security issues through the
[LimX Dynamics security policy](https://github.com/limxdynamics/.github/blob/main/SECURITY.md),
not a public issue.

## Releases

No tagged releases exist yet. Maintainers update the **Unreleased** section in
[CHANGELOG.md](CHANGELOG.md) and decide when a version and tag are assigned.
