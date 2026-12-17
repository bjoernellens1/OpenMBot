# Contributing to OpenMBot

OpenMBot welcomes contributors, educators, hardware testers and upstream collaborators. Choose the active goal in [ROADMAP.md](ROADMAP.md) or propose a change in Discussions. [AGENTS.md](AGENTS.md) is the short execution checklist.

## Engineering rules

- Working software first. KISS, YAGNI, cohesive modules and one production implementation per purpose. Prefer upstream APIs and reuse; no empty packages, speculative frameworks or broad rewrites.
- Keep dependencies small and pinned. Use one latest-qualified compatible stable primary toolchain; retain a known-good fallback without routinely rebuilding it. Compare another version only for an upgrade, compatibility issue or targeted investigation.
- SI units, explicit frames, timestamps, calibration and validity. Do not silently substitute stale or unavailable data. Preserve existing behavior when replacing a path; remove replaced code after parity.
- Keep physical safety and security at the actual boundary: see [SECURITY.md](SECURITY.md). All managed motion uses independent finite expiry, one authority, safe stop and disarmed reconnect. Never treat software/emulation as a physical witness. Keep private or proprietary material and device identifiers out of public history; record donor authorization and license before importing.
- Measure before optimizing demonstrated bottlenecks. Prefer the simplest correct implementation; no mandatory benchmarks for unrelated work.

## Fast delivery workflow

1. Pick a useful outcome with a short acceptance criterion. Inspect relevant code/tests and existing evidence. Implement the smallest complete slice.
2. Run the affected tests and example locally. The required Linux Host tests CI is the common regression gate on every PR and main push. The full Linux/macOS/Windows matrix runs weekly and on demand via Actions → CI → Run workflow; run it before a supported release or when changing platform-specific code. Do not manually repeat the entire matrix without a reason.
3. Open or update one PR for the coherent increment. Review the diff and link evidence once. Keep PRs reviewable; split by independently landable feature, not by arbitrary line count, one assertion or every test variant.
4. Integrate promptly once the affected behavior and required CI pass and review is complete. Do not stack new work on unmerged changes when it can land independently. Keep main runnable; squash merge, preserve history on existing branches, and avoid force-pushing shared work.
5. Stop at acceptance. A discovered bug becomes a focused fix; a speculative edge case or optimization goes to the backlog unless it blocks a demonstrated goal.

At most two substantive implementation workstreams/PRs at once. During the one-time backlog integration, group existing dependent changes into a small number of coherent, reviewed PRs against main, preserve their evidence and credit, and supersede originals only after their useful changes are accounted for. Do not open more stacks while draining the backlog.

## Validation proportional to changes

| Change | Evidence needed |
| --- | --- |
| Documentation, comments, formatting | Review affected text/links; required CI still applies. No hardware run. |
| Isolated software behavior | Relevant focused test or existing regression plus required host CI. |
| Native driver, protocol or runtime | Build the primary stack and run the affected host/emulator contract. Add one representative new regression when needed. |
| Integration or release candidate | One combined smoke/demo and applicable regression suites on the integrated revision; reuse unchanged evidence. |
| Bootloader, partition, update or persistent-storage behavior | Targeted recovery/compatibility witness for the affected behavior; preserve existing regression tests. First destructive layout change needs verified recovery. |
| Actual motion or safety boundary change | Supervised physical check of the affected stop/expiry/failure behavior before enabling or claiming support. Regression of unchanged functionality can reuse qualified evidence. |

Full soak, stress, fault-injection variants, alternate toolchain builds, physical regression matrices and detailed profiling are scheduled for relevant changes, observed failures or a release—not every PR. Do not require a separate negative control for every routine test; use one when a new test's sensitivity is uncertain. Keep valuable tests already written. Avoid false passes and label evidence as host, emulated or physical.

An evidence record is reusable when the artifact, hardware/configuration and relevant code path still match. Link the original commit, command, report and limitation; invalidate only the impacted claim. Private backup checks are one-time per device/artifact; repeat a full read only if the device, image, integrity or valuable on-device state has changed, or recovery has failed. Do not skip the initial supervised restoration or actual motion qualification.

## Releases and community

Software-only previews may be published after the applicable automated checks and a clean installed-package smoke, with limitations explicit. Independent installation feedback remains valuable but is not a blocker for a clearly labeled prerelease. Supported physical releases retain their hardware acceptance criteria.

Use standard upstream tooling; keep review and documentation brief. Credit contributors and prior work. Report vulnerabilities privately per SECURITY.md; do not claim affiliation or endorsement.
