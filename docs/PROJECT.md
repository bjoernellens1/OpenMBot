# GitHub project management

[ROADMAP.md](../ROADMAP.md) owns goals; [CONTRIBUTING.md](../CONTRIBUTING.md) owns the validation policy. Keep one current release goal, one issue queue and at most two substantive implementation PRs/workstreams. Group dependent work into coherent main-based PRs and land promptly. Keep the board simple: Status (Todo / In Progress / Done), milestone, gate labels and assignee. Use Discussions for non-binding proposals; no duplicate plan.

The initial owner setup was verified in #1. Run this only for a new repository or missing management configuration, not as routine development:

```sh
gh auth login
gh auth refresh -s project
bash scripts/setup-github.sh
```

Run from a clone using an account authorized for this repository. The script creates/locates one v0.1 milestone and one project, links the project, adds the existing issues, seeds missing statuses (preserving existing work), labels gates and enables Discussions and Wiki. It does not publish releases, message external maintainers, change repository visibility or modify protection rules. Review public Project contents before adding anything confidential. If a command fails, inspect the output and retry only the failed step.

After CI succeeds on main, configure a main ruleset in Settings: require PRs and the Host tests status check; block force pushes and deletion. Require independent review for critical changes when reviewers are available; avoid locking a solo maintainer out. Keep squash merge and delete merged branches enabled. Enable Dependabot/secret scanning as available; do not add untrusted secrets. Use GitHub Releases only for actually qualified tags, with changelog and supported hardware.

The initial board and ruleset evidence is in #1; no recurring setup audit is required. Link PRs with Fixes #N only when acceptance is met, otherwise Refs #N. Record each result once; link rather than copy evidence. Close superseded PRs only after their changes are accounted for. Do not close an issue without its acceptance evidence.

## Wiki

The wiki is a navigation and onboarding layer, not a second copy of the architecture, roadmap or contribution rules. Source pages are in `docs/wiki/` and link to canonical version-controlled documents. GitHub requires one initial Home page in the browser before its wiki Git repository can be cloned. Open [Wiki](https://github.com/bjoernellens1/OpenMBot/wiki), create the default Home page, then run:

```sh
bash scripts/setup-wiki.sh
```

This owner-run script seeds missing pages and replaces only the exact default Home text. It preserves any existing non-default pages and never force-pushes. It uses local GitHub CLI credentials for the wiki remote; ensure Git commit identity is configured. The main setup script calls it after board setup. Check all pages and links afterward.
