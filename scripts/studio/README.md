# OpenMBot Studio — prototype

A small programming view in the existing OpenMBot Drive web server. The first
increment uses upstream Blockly and the Python editor configuration adapted
from [ViperIDE](https://github.com/vshymanskyy/ViperIDE/tree/6bbfb5036248312b8b2b4e7d81735acedaa8c9b6)
(`src/editor.js`, MIT, see VIPERIDE-LICENSE). It also uses the exact upstream
MicroPython WebAssembly package used by that revision. This is **not the full
ViperIDE application**: its device transports, file manager, REPL and compiler
tools are not yet integrated.

## Build and try

From the repository root, with Node.js 22+ and Python:

```sh
cd scripts/studio
npm ci
npm run build
cd ../..
python scripts/teleop_web.py --sim-only
```

Open the normal Drive address printed by the server, then select **Studio**.
The build output is local and ignored by git; ordinary Drive does not require
Node.js or Studio assets. All Studio assets are served by the existing server;
no CDN is required at runtime.

- Drag blocks from the dark, categorized toolbox. Python updates live until
  manually edited; the generated code remains separately visible and the draft
  is preserved. Use **Use blocks as Python** to explicitly restore the preview.
- **Run Blocks** executes current generated code without replacing the Python
  draft; **Run Python** executes the editor contents. Both use a fresh browser
  MicroPython VM, not the robot. The output console identifies the run source.
  **Stop** terminates the worker and stops its simulator motion. The existing
  controller lease and deadman remain in force.
- The **Simulator view** is the existing Drive 3D renderer without the Drive
  control script. Drag the dividers (or focus them and use arrow keys) to resize
  the Blocks, Python, Simulator and Output panes. Collapse or expand the panes
  using their heading buttons; a run automatically expands Output. Use `--sim-only` for motion: this
  starts just the simulation backend, with no configured real robot or address
  switching. Ordinary Drive servers still support read-only Python preview.
- Workspace and Python draft are saved locally; **Download .py** exports code.

## Simulator API

Use SI units and explicit top-level `await` in the browser VM:

```python
import robot

for _ in range(10):
    distance = await robot.range_m()
    print(distance)
    if distance is None:
        break
    if distance < 0.30:
        await robot.move(0, 0.8, 0.8)
    else:
        await robot.move(0.15, 0, 0.5)
```

`robot.range_m()` reads the latest valid dashboard snapshot (metres, or
`None` if no echo/stale); `robot.move(linear_m_s, angular_rad_s, seconds)`
uses the existing Drive velocity limits, controller lease and finite command
expiry. A motion segment lasts at most 30 seconds; Stop and page hide end the
program. Motion is refused on servers that have a switchable/real backend.
The async browser API is an experimental simulator adapter, not yet the
on-robot Python API or a promise of source compatibility with CyberPi.

Run only trusted code. The worker isolates responsiveness, not hostile code
or the browser origin. No physical deployment, on-robot program selection,
native Xtensa WASM toolchain, ELF loader, or firmware changes in this slice.
These remain later stages of #145. The robot control page is separate so
editing and running code does not invoke its keyboard or gamepad handlers.
