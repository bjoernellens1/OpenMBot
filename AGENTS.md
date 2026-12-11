# Agent instructions

Read ROADMAP.md, CONTRIBUTING.md and docs/ARCHITECTURE.md. ROADMAP.md is the sole active plan; GitHub issues are the execution queue.

For every task:
1. Identify the gate, issue, acceptance test and non-goals. Do not broaden scope.
2. Inspect code, tests and cleared donor implementations before writing new code.
3. Build the smallest working vertical slice. Keep main runnable. No empty crates, speculative interfaces or duplicate production paths.
4. Test behavior and report actual commands/results. Hardware claims require physical evidence; never fabricate or conceal failures.
5. Review the diff for unused code, unnecessary dependencies, repetition and complexity. Remove replaced code after parity; update affected diagrams/contracts.
6. Stop at acceptance. Record blockers, tradeoffs and the next bounded action. Do not create competing plans.

Do not optimize without a baseline and profile unless correctness, safety or a demonstrated resource bound requires it. Native feasibility has a three-day cap and explicit fallback.

Do not import private donor code/assets, distribute firmware images, expose credentials/device identifiers, operate motors or flash hardware outside authorized, qualified procedures. Never treat simulation as hardware qualification. No false milestone completion.

Use short-lived branches, linked issues and small PRs; no direct pushes after bootstrap. Tests and evidence precede merge.
