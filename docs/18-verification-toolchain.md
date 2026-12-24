# Verification workflow

From the repository root run `python tools/verify.py validate` and
`python tools/verify.py list`. Both check the entire registry before
returning. The registry uses JSON syntax within YAML to keep planning
independent of third-party packages. Update entries alongside recipes.
Related targets share RTL dependencies, including integration dependencies.
Job ceilings come from CI. Task limits come from SBY options.

Run `python -m unittest tools.test_ci_plan tools.test_verify` before review.
Registry validation establishes configuration consistency only.
