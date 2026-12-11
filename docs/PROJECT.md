# GitHub project management

ROADMAP.md is authoritative; issues, milestone and Project board reflect its gates. One active release milestone (v0.1), one current gate, at most two substantive workstreams. Use GitHub Discussions for non-binding proposals. Keep the Project board simple: built-in Status (Todo / In Progress / Done), milestone, gate labels and assignee; no parallel planning system.

The GitHub connector cannot create Projects, milestones, custom labels, Discussions settings or branch protections. The repository owner can finish initial setup with the GitHub CLI:

```sh
gh auth login
gh auth refresh -s project
bash scripts/setup-github.sh
```

Run from a clone using an account authorized for this repository. The script creates/locates one v0.1 milestone and one project, links the project, adds the existing issues, labels gates and enables Discussions. It does not publish releases, message external maintainers, change repository visibility or modify protection rules. Review public Project contents before adding anything confidential. If a command fails, inspect the output and retry only the failed step.

After CI succeeds on main, configure a main ruleset in Settings: require PRs and the Host tests status check; block force pushes and deletion. Require independent review for critical changes when reviewers are available; avoid locking a solo maintainer out. Keep squash merge and delete merged branches enabled. Enable Dependabot/secret scanning as available; do not add untrusted secrets. Use GitHub Releases only for actually qualified tags, with changelog and supported hardware.

Verify the project board is linked, issues are assigned to v0.1, gate labels show, Discussions is enabled, and ruleset protects main. See #1. Link PRs with Fixes #N only when all issue criteria are met; otherwise use Refs #N. Update status/evidence at each gate. Do not close an issue without its acceptance evidence.
