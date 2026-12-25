# Task <N> - <Short Title>

Repository: `https://github.com/lldroid958/diy-aes67-mixer`
Base commit: `origin/main` at `<FULL_40_CHAR_SHA>`.
Dependencies: `main` only (no unmerged branches, no sibling tasks).

## Scope & Assigned Paths
- Backlog / gap reference: `<GAP-XX or milestone>`
- Read: `<path/to/context_files>`
- Create / modify **only** these assigned paths:
  - `<path/to/file_1>`
  - `<path/to/file_2>`
- Do **not** modify `spec/`, `params/`, `freeze/`, `reference/vectors/*.json`, `fpga/golden/`, `eco/HANDOFF_TRACKER.md`, or any unassigned existing file.

## Requirements
1. <Requirement 1 — concrete behavior, interfaces, edge cases, and acceptance criteria.>
2. <Requirement 2>
3. <Testbench / unit-test expectations (e.g., deterministic `-g2012`, explicit coverage counts, `$fatal` on failure, single `PASS` line, timeouts).>

## Authoring, Assumptions & Parameter Rules
- Local Qwen authoring: edit only the assigned paths above, run relevant local checks, fix failures, and leave all changes uncommitted and unstaged.
- Do not stage, commit, push, open PRs, merge, or modify other worktrees.
- Report changed paths, commands run, outcomes, defects found, and any omitted checks.
- Tag any non-repo value or test threshold with `# ASSUMPTION:` in comments.
- If loading `params/*.yaml`, use zero silent fallbacks (`fallback_count == 0`) and fail immediately on missing or invalid data.

## Verification Commands (from worktree root)
```powershell
python tools/check_params.py
python tools/verify.py check --level quick
# Add task-specific checks here (e.g., py_compile, unittest, iverilog/vvp)
```
