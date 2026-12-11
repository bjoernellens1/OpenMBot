# Contributing to OpenMBot

We welcome upstream collaborators, educators, hardware testers and software developers. Existing projects can remain independent. Choose an active issue or propose a change in Discussions (or the founding contributor issue until enabled).

## Engineering rules

- Working software first; KISS, YAGNI, composition and cohesive modules. Apply DRY to genuine repeated logic, not superficial similarities.
- Use small explicit APIs and dependencies. Add abstractions only for a demonstrated boundary. No speculative framework, unused config switches, empty packages or broad rewrite branches.
- Prefer reuse and upstream fixes over forks; justify every new runtime dependency and its embedded footprint.
- Maintain one production algorithm per purpose. Test existing behavior before replacement; remove obsolete paths once parity is proven.
- SI units, explicit frames, timestamps and validity. Separate acquisition and receipt time. Capabilities and errors are honest; no silent fallbacks.
- Safety before motion: finite commands, qualified expiry/watchdog, one owner, no stale renewal, safe reconnect and known stock limitations.
- Test behavior/contracts, not internal implementation details. Use deterministic fixtures and a physical test record for hardware claims.
- Measure/profile before optimizing. Document the baseline, dominant bottleneck and before/after correctness. Rust is useful for native/portable code, not a reason to rewrite working Python.
- Keep documentation concise: explain invariants, constraints and decisions, not obvious syntax.
- Provenance required: source, revision, license and authorization for each donor import. No proprietary firmware, unclear assets, secrets or device identifiers in public history.

## Workflow

1. Claim a bounded issue. Specify the test and non-goals.
2. Branch from main; make the smallest complete change.
3. Run tests and the example:
   ```sh
   python -m unittest discover -s tests -v
   python -m openmbot
   ```
4. Review the diff, delete unnecessary code and update relevant documentation.
5. Open a PR linked to its issue. Include real test evidence and known limitations. Keep PRs reviewable; more than roughly 400 changed non-generated lines warrants a split discussion, not a hard limit.

Require green CI and maintainer review for substantive changes. Critical hardware/safety changes need independent physical verification before release. Do not approve your own hardware claims based on simulated tests.

Use standard tooling only when needed: Cargo/rustfmt/Clippy for Rust, uv/Ruff/pytest when Python dependencies and tests warrant them, ament/colcon for ROS. Lock dependencies when introduced. Avoid custom build systems.

## Community

Be respectful, credit prior work and discuss consequential changes publicly. Maintainer roles are earned through sustained review, contribution and stewardship, not language preference or institutional affiliation. No external contributor is assumed to endorse this project. Report vulnerabilities privately per SECURITY.md.
