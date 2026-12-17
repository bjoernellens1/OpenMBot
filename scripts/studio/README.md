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
python scripts/teleop_web.py --sim
```

Open the normal Drive address printed by the server, then select **Studio**.
The build output is local and ignored by git; ordinary Drive does not require
Node.js or Studio assets. All Studio assets are served by the existing server;
no CDN is required at runtime.

- Drag blocks, then select **Blocks → Python** to replace the editor contents.
  The editor is independently editable; there is no Python-to-block roundtrip.
- **Run Python** executes in a fresh browser MicroPython VM, not the robot.
  **Stop** terminates the worker, including a busy loop.
- The example prints the latest dashboard range snapshot (metres, or `None`
  when no recent sample is available). It reuses the authenticated
  `/telemetry` SSE stream and the dashboard's token query helper. No robot
  commands, new endpoint, or additional connection are introduced.
- Workspace and Python draft are saved locally; **Download .py** exports code.

Run only trusted code. The worker isolates responsiveness, not hostile code
or the browser origin. No physical deployment, on-robot program selection,
native Xtensa WASM toolchain, ELF loader, or firmware changes in this slice.
These remain later stages of #145. The robot control page is separate so
editing and running code does not invoke its keyboard or gamepad handlers.
