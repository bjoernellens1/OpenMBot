# Community and upstream collaboration

OpenMBot should be useful to existing projects as independently reusable libraries, not another all-in-one competitor. No collaboration or endorsement is assumed.

## Discovery gate (three engineering days)

Evaluate [openbricks](https://github.com/1e0ng/openbricks) for runtime/driver reuse, [Rocky](https://github.com/zakandrewking/rocky) for native CyberPi board support and recovery, [mbot_ruvector](https://github.com/Hulupeep/mbot_ruvector) and [mbot_python](https://github.com/DrorSh/mbot_python) for host transports, [CyberPi Uploader](https://weare2plus3.github.io/cyberpi-uploader/) for deployment/test fixtures, [mbuild](https://github.com/ChokunPlayZ/mbuild) for peripheral evidence, [PerfecXX/mBot2](https://github.com/PerfecXX/mBot2) for hardware examples, and [Solaria Hub](https://github.com/edcheng1010/solaria-hub) for future visual programming. Verify current code/license before reuse. Record a short reuse/extend/adapter decision; prefer upstream contributions. No blanket port.

## Invitation and release sequence

- Now: [founding contributor issue](https://github.com/bjoernellens1/OpenMBot/issues/9); invite maintainers personally to shape shared fixtures and interfaces. Do not assign anyone without consent. Request documentation from Makeblock without implying affiliation.
- **G2** Publish a 60–90 s simulator demo of exploration, the live map, manual stop and replay. Include installation steps, tested environments and capability limits. Invite independent software reproduction. Share according to the community rules. [MicroPython Show and Tell](https://github.com/orgs/micropython/discussions/categories/show-and-tell) · [Hackaday.io](https://hackaday.io/)
- G3: [Open Robotics Discourse](https://discourse.openrobotics.org/) when ROS/RViz is verified; [Embedded Rust](https://rust-embedded.org/) when the native slice is qualified. Ask targeted technical questions and share reproducible tests.
- G4: versioned release, changelog, supported hardware, recovery and demo; [Show HN](https://news.ycombinator.com/showhn.html) when outsiders can try it. Relevant maker and educator groups, no mass posting.

GitHub Discussions and issues are the communication center. No separate Discord or website initially. Good first issues: protocol fixtures, regression scenario, cross-platform installation, docs and accessory measurement. Credit and maintainership through contributions.

First-month targets after preview: three independent installations, two hardware test reports, one merged external contribution. These are goals, not commitments or star targets. Keep claims matched to demonstrated capabilities.
