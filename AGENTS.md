# Agent instructions

**Deliver working increments, integrate promptly, and stop at acceptance.** Read the relevant part of [ROADMAP.md](ROADMAP.md), [CONTRIBUTING.md](CONTRIBUTING.md) and the affected contract. Do not reread unrelated evidence or create parallel plans.

1. Choose one useful outcome from the active gate. Inspect existing code and reuse qualified evidence. Implement the smallest complete vertical slice.
2. Run targeted tests and a relevant demo; report actual results. Keep the required main CI green. Run expensive firmware, emulator and hardware suites only for affected boundaries, a new integrated candidate or release.
3. Review the diff for unnecessary code, dependencies and interfaces. Open one reviewable PR per functional increment, not per witness. Land ready work before adding features to it. Do not grow dependent PR chains; at most two substantive open implementation PRs/workstreams, with a temporary integration effort to drain existing work.
4. Stop when acceptance passes. Link existing test runs and backup records instead of repeating them; repeat only for changed inputs, a credible regression, or a release requirement. Do not invent extra acceptance gates or optimize speculative bottlenecks.

Use one qualified primary dependency stack; keep fallbacks recorded, not in every test matrix. Keep [SECURITY.md](SECURITY.md) safeguards at the affected boundary: supervised physical motion, independent expiry, disarmed recovery, verified local backup/recovery before first destructive layout change. Do not imply simulation is hardware proof or expose vendor firmware, secrets or device identifiers. A safety limitation can restrict a capability without blocking unrelated work or an explicitly software-only preview.

Use PRs with the required Host tests check; no force pushes or bypassing main protection. See [CONTRIBUTING.md](CONTRIBUTING.md) for risk-based validation and integration rules.
