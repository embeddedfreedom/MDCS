# MDCS Furuta Visualisers — Reverse-Engineering Notes

## `furuta_animation.py` and `furuta_telemetry.py`, with notes on the shared MDCS visualiser pattern

| Item | Value |
|---|---|
| Files examined | `models/rotary_inverted_pendulum/visualiser/furuta_animation.py` (209 lines) and `furuta_telemetry.py` (296 lines) |
| Also examined | `framework/common/mdcs_config.py`, `scripts/socat_bridges.sh`, `models/rotary_inverted_pendulum/run_sim.py`, `requirements.txt` |
| Reference model | Furuta / rotary inverted pendulum |
| Other models compared | Pendulum, flywheel, furnace visualisers (architecture only) |
| Document type | MarkText-ready Markdown |
| Math delimiters | Single `$` only — no double-`$` blocks |
| Repository changes | Documentation only. No source files were modified. |

> **What these programs are.** They are *observers*. Neither closes a control loop, influences the simulator, or decodes an encoder. They open one end of a socat pseudo-terminal, parse a line of six numbers produced by the C simulator at 1 kHz, and display it. The animation shows two of those numbers as a 3D mechanism at 60 fps. The telemetry app shows all six as a scrolling strip-chart at 50 Hz. Everything interesting — and everything fragile — is in the plumbing between those two facts.
>
> **New to pygame or Qt?** §3.2 and §4.2 explain the two toolkits from zero, including what a window, an event loop, a signal, and a plot actually are. §3.3 and §4.3 then trace each program from process start to shutdown: what is initialised, in what order, where the threads are spawned, and what drives the display.
>
> **Family note — the remaining visualisers follow the same logic.** The pendulum, flywheel, and furnace visualisers reuse the same config bootstrap, PTY reader, 600 s ring buffer, 10 s view, 50 Hz refresh, unit toggle, and CSV export. Only the channel count, labels, scene geometry, and number of plots change; the furnace is the one that splits its six channels into three separate plots. §6 maps the model-by-model differences.
>
> **Companion document.** `furuta_sim.md` covers the C simulator that produces this telemetry; it follows the same “one reference implementation, model-specific variations” pattern on the plant side.

---

## 0. Quick verdict

| Question | Short answer |
|---|---|
| What produces the data? | `furuta_sim.c`, once per 1 ms control boundary, as one ASCII line |
| How does it reach Python? | A pair of socat PTYs: `sim_3d` / `sim_3d_in` and `sim_graph` / `sim_graph_in` |
| What does the animation show? | The true arm and pendulum angles, 60 fps, with a two-line HUD |
| What does the telemetry show? | Six channels into a 600 s ring buffer, 10 s visible, 50 Hz refresh |
| Is the time axis real? | No. It is `sample_index × 0.001 s`, not arrival time |
| Are the displayed angles the controller's estimate? | No. They are the true plant state, not the decoded encoder |
| Does either app affect the control loop? | Not directly; only through CPU contention |
| What is the biggest hidden assumption? | The producer is exactly 1 kHz and no lines are dropped |
| What is the biggest UI trap? | Units are converted when samples arrive, so toggling mid-run mixes units |
| What is the biggest performance trap? | The full 600 s ring is copied and masked every 20 ms once it is full |

---

## 1. Two consumers, one telemetry stream

### 1.1 Byte path

```
furuta_sim.c  (1 kHz, same 50-byte line)
     |
     +-- write(sim_3d_in) ---> socat ---> sim_3d ---> furuta_animation.py  (60 fps, 2 angles)
     |
     +-- write(sim_graph_in) -> socat ---> sim_graph -> furuta_telemetry.py (50 Hz, 6 channels)
```

The C simulator opens both `*_in` paths with `O_WRONLY | O_NONBLOCK` and, at every 1 kHz boundary, formats one line and writes the same bytes to both. The two Python programs open the matching `sim_3d` and `sim_graph` paths with pyserial. Socat owns the two PTY pairs and copies bytes between the master and slave sides.

The split is by **consumer**, not by content. Both streams carry the identical line. The animation wants a low-latency, low-complexity feed for a 60 fps OpenGL view. The telemetry app wants a complete, ordered feed for a 1 kHz ring buffer. Keeping them separate means a stalled plot cannot slow the animation, and the animation's aggressive buffer flushing cannot drop plot samples.

### 1.2 Why socat, and why the baud number is fiction

`socat PTY,raw,echo=0,link=A PTY,raw,echo=0,link=B` creates two pseudo-terminal slaves and bridges their masters. Both `A` and `B` are character devices. Writing to one appears on the other. There is no UART, no line discipline, and no real bit rate.

Both Python programs call `serial.Serial(path, 115200, ...)`. On a PTY the kernel accepts the termios request but does not clock bytes at 115200. The number is a formality inherited from the serial API.

That matters because the actual stream is about 50 bytes per line at 1 kHz:

$R_{\mathrm{line}} \approx 6 \times 7 + 5 + 3 = 50\ \mathrm{B}$

$R_{\mathrm{stream}} \approx 50 \times 1000 = 50\ \mathrm{kB/s}$

A real 115200 8N1 link carries $115200 / 10 = 11520\ \mathrm{B/s}$. The telemetry stream is roughly **4.3 times too fast** for that link. The PTY is not a convenience here; it is what makes the design work at 1 kHz. If either program were pointed at a real UART at 115200, it would see a permanently overflowing stream.

### 1.3 The both-bridges condition

The simulator writes only when **both** descriptors are valid:

```c
if (sim_3d_in >= 0 && sim_graph_in >= 0) {
    snprintf(buf, 192, "<%.4f\t%.4f\t%.4f\t%.4f\t%.4f\t%.4f>\n", ...);
    write(sim_3d_in, buf, n);
    write(sim_graph_in, buf, n);
}
```

This is easy to miss. If the `sim_graph` bridge is missing but `sim_3d` exists, the animation still receives nothing, because the simulator never enters the block. The two streams are logically independent but operationally coupled. Start both bridges, always.

### 1.4 One reader per PTY

A PTY slave is a byte stream, not a broadcast bus. If two instances of the animation open `sim_3d`, the kernel distributes bytes between them; each reader gets a fragment of the lines, and both parsers reject most of what they see. Run one animation and one telemetry app, not two of either.

### 1.5 Who starts what

`run_sim.py` builds the model, optionally flashes the MCU for HIL, creates the bridges if the four paths are absent, starts the simulator, then starts both visualisers as separate processes. On Ctrl+C it terminates the children and runs `pkill -9 socat`, which kills **all** socat processes on the machine, not just this model's. Manual launch is useful for debugging, but the launcher is the intended path.

### 1.6 One sample's journey

Assume the control loop has just completed a 1 ms boundary at simulated time $T$.

| Step | Where | What happens | Approx. wall time |
|---:|---|---|---|
| 1 | C simulator | Formats `<...>` and writes it to both `*_in` PTYs | $T$ |
| 2 | PTY / socat | Bytes appear on `sim_3d` and `sim_graph` | $T + 0.1$ ms |
| 3a | Animation thread | `readline` returns, parses the first two floats, updates the globals | $T + 0.1$ ms |
| 3b | Telemetry worker | `read` returns a chunk, the line is split, six floats are emitted as a signal | $T + 0.1$ ms |
| 4a | Animation render | The next 60 fps frame draws the latest pair | $T + 0$ to $16.7$ ms |
| 4b | Telemetry GUI | The queued signal appends the sample at `tick × 0.001` | $T + 0.1$ ms to a few ms |
| 4c | Telemetry plot | The next 20 ms timer redraws the visible curves | $T + 0$ to $20$ ms |

The important mismatch is between step 4b and real time. The telemetry does not store $T$ or the arrival time. It stores $k \times 0.001$, where $k$ is the count of received samples. If the producer is exactly 1 kHz and nothing is dropped, the two agree. Otherwise they diverge, and the plot cannot tell.

The animation stores no time at all. It is a latest-value display; the notion of “when” exists only in the frame at which the value happened to be sampled.

---

## 2. Shared plumbing

### 2.1 The config bootstrap

Both scripts begin with the same walk-up:

```python
_HERE = os.path.dirname(os.path.abspath(__file__))
for _ in range(8):
    _CAND = os.path.join(_HERE, "framework", "common")
    if os.path.isdir(_CAND):
        sys.path.insert(0, _CAND)
        break
    _HERE = os.path.dirname(_HERE)
from mdcs_config import MDCS_PTY_SIM_3D   # or MDCS_PTY_SIM_GRAPH
```

From `models/rotary_inverted_pendulum/visualiser`, the candidates are tried in this order:

| Iteration | `_HERE` | Candidate |
|---:|---|---|
| 1 | `.../visualiser` | `.../visualiser/framework/common` |
| 2 | `.../rotary_inverted_pendulum` | `.../rotary_inverted_pendulum/framework/common` |
| 3 | `.../models` | `.../models/framework/common` |
| 4 | `.../MDCS` | `.../MDCS/framework/common` — found |

The eight-iteration bound allows the script to be moved a few directories deeper without editing the loop. Two details are worth knowing:

- `abspath` does not resolve symlinks. If the script is launched through a symlink whose target lives elsewhere, the walk follows the symlink path, not the real path. Launching `python3 visualiser/furuta_animation.py` from the model directory works; launching a symlink to the script from an unrelated directory may not.
- If the directory is never found, the loop simply ends and the `import` raises `ModuleNotFoundError`. There is no friendly diagnostic.

`mdcs_config.py` is generated from `framework/common/mdcs_config.h` by `scripts/gen_mdcs_config.py`. The paths are therefore single-sourced; the visualisers do not contain hard-coded PTY names.

### 2.2 The paths are configuration, not code

Neither script contains a path literal. Both import a name and pass it straight to `serial.Serial`. The value comes from the generated `mdcs_config.py`, whose single source is `framework/common/mdcs_config.h`.

| Constant | Role | Opened by |
|---|---|---|
| `MDCS_PTY_SIM_3D` | 3D stream, simulator → animation | `furuta_animation.py` |
| `MDCS_PTY_SIM_3D_IN` | 3D stream, write end | C simulator |
| `MDCS_PTY_SIM_GRAPH` | graph stream, simulator → telemetry | `furuta_telemetry.py` |
| `MDCS_PTY_SIM_GRAPH_IN` | graph stream, write end | C simulator |
| `MDCS_SERIAL_BAUD` | pyserial argument, cosmetic on a PTY | both scripts |
| `MDCS_HIL_BAUD` | HIL link, not used by these scripts | none |

The four PTY entries are socat-created links; their names and directory are whatever `mdcs_config.h` declares. Relocating the repo, changing user, or renaming the links is an edit to the header plus a re-run of `scripts/gen_mdcs_config.py` — no Python file changes, and no Python file ever sees the path text. That is why no visualiser in the tree carries a machine-specific absolute path, and why this document does not need to quote the current values.

### 2.3 The stream grammar

One line per control boundary:

```
<theta1	theta2	theta1_dot	theta2_dot	torque	command_voltage>\n
```

The fields are tab-delimited in the C code, wrapped in angle brackets, terminated by a newline, and formatted with `%.4f`.

| Index | Field | Unit | Meaning |
|---:|---|---|---|
| 0 | `theta1` | rad | Arm angle, normalised to $[-\pi, \pi]$ |
| 1 | `theta2` | rad | Pendulum angle, 0 = down, $\pi$ = up |
| 2 | `theta1_dot` | rad/s | Arm angular velocity |
| 3 | `theta2_dot` | rad/s | Pendulum angular velocity |
| 4 | `torque` | N·m | Motor torque from the final RK4 stage |
| 5 | `command_voltage` | V | Effective voltage **after** the dead zone |

Three properties matter for the visualisers:

- **The angles and velocities are the true plant state.** They are not the decoded encoder angles. The torque and voltage are model diagnostics from the final RK4 stage, but they are computed from the same plant model. The animation can look perfectly smooth while the controller is reacting to a noisy, quantised estimate. That is by design; the telemetry shows the plant, not the controller's view.
- **`command_voltage` is post-dead-zone.** It is not `pwm × Vmax`; it is the voltage the motor model actually applied after the dead-zone subtraction. A zero command can therefore show zero even when the compensator asked for a small non-zero duty.
- **There is no timestamp, sequence number, checksum, or unit metadata.** The only framing is the angle brackets and the newline. Both parsers are tolerant of extra whitespace and ignore extra fields, but neither can detect a missing line except indirectly, through the rate indicator.

The text resolution is $10^{-4}$ rad, about $0.0057^\circ$. That is finer than the 4096-count encoder's $0.0879^\circ$, so the telemetry is not the limiting quantiser; it is showing motion the encoder cannot resolve.

---

## 3. `furuta_animation.py` — the 3D view

### 3.1 At a glance

| Property | Value |
|---|---|
| Toolkit | pygame + PyOpenGL (fixed-function OpenGL, GLU) |
| Window | 1200 × 800, resizable, double-buffered |
| Frame cap | 60 fps via `pygame.time.Clock.tick(60)` |
| Data source | `MDCS_PTY_SIM_3D`, pyserial at 115200 |
| Data used | First two floats only: arm angle, pendulum angle |
| Update model | Serial thread updates two globals; the render loop samples them |
| HUD | Two lines of text over a translucent black bar |
| Controls | Left-drag orbit, right-drag zoom, `T` toggles rad/deg |
| Lighting | None; colours are baked per object |
| Persistence | None; no history or trail |

### 3.2 From zero: what pygame is actually doing

This subsection assumes no prior contact with pygame, SDL, or OpenGL. If you have used them, skip to §3.3.

**pygame is a thin Python wrapper around SDL.** SDL is a C library that talks to the operating system: it opens windows, delivers keyboard and mouse events, creates an OpenGL context, and provides a millisecond clock. pygame adds 2D drawing, fonts, and image loading on top. It is not a game engine. It has no scene graph, no physics, no object model, and no retained state. You call functions, they draw into the current buffer, and the next frame starts from a clean slate.

**PyOpenGL is a separate wrapper around the GPU driver.** `from OpenGL.GL import *` provides the `gl*` functions; `OpenGL.GLU` provides the utility library used here for perspective, cylinders, and disks. `from pygame.locals import *` supplies the constants used by `set_mode` and the event loop: `OPENGL`, `DOUBLEBUF`, `RESIZABLE`, `QUIT`, `VIDEORESIZE`, `KEYDOWN`, and `K_t`. pygame owns the window and the context; OpenGL does the 3D drawing inside it.

| Term | Meaning in this file |
|---|---|
| Display | The window's pixel buffer. With the `OPENGL` flag, OpenGL owns it; pygame's 2D blitter cannot touch it. |
| Context | The GPU state machine bound to the window. `set_mode` creates it; every `gl*` call acts on it. |
| Event | A queued record: key press, mouse motion, resize, quit. `pygame.event.get()` drains the queue. |
| Frame | One iteration of the `while True` loop: drain events, draw, present. |
| Double buffer | Drawing goes to a back buffer; `display.flip()` swaps it to the front. Requested by `DOUBLEBUF`. |
| Projection | The matrix that maps camera space to the screen; set by `gluPerspective`. |
| Model-view | The matrix that maps model coordinates to camera space; built by `glTranslatef` and `glRotatef`. |
| Immediate mode | Drawing by issuing vertices between `glBegin` and `glEnd` every frame, with no vertex buffers or shaders. |
| Quadric | A GLU helper object that emits cylinder and disk geometry. |

**The smallest pygame program.** Every pygame application has the same skeleton:

```python
import pygame

pygame.init()                        # start SDL subsystems
pygame.display.set_mode((640, 480))  # create the window
while True:
    for event in pygame.event.get():
        if event.type == pygame.QUIT:
            pygame.quit()
            raise SystemExit
    # ... draw here ...
    pygame.display.flip()            # present the frame
```

`furuta_animation.py` is this skeleton with four additions: the `OPENGL` flag, a clock, a serial thread, and the drawing calls. `pygame.init()` is at line 139, `set_mode` at 141, the event loop at 154, `flip` at 205, and the clock at 151 and 206.

**There is no model to initialise.** This is the sentence that matters most if you come from a game engine or a CAD tool. The file never constructs an arm object, a pendulum object, a base object, or a scene. The dimensions are module-level constants (lines 39–44). The mechanism is rebuilt from scratch on every frame by `glRotatef`, `glTranslatef`, `gluCylinder`, and `gluDisk` calls inside `main()`. The only state that survives from one frame to the next is the pair of angles, the unit flag, the connection flag, and the local display, camera, and mouse variables.

Consequences:

- There is no model file and no scene description to inspect. The model *is* the draw code.
- Changing a dimension means editing a constant and restarting the program; there is no reload.
- Nothing is cached or culled. The scene is roughly 500 triangles plus 62 grid lines, so this does not matter.
- The “scene graph” is the OpenGL matrix stack. `glPushMatrix` saves the current transform, `glPopMatrix` restores it, and nested `glTranslatef`/`glRotatef` calls compose onto it. §3.6 traces the chain.

**How the matrix stack works.** OpenGL has one current matrix per mode. `glTranslatef` and `glRotatef` multiply the current matrix by a new transform; they do not set it. When a vertex is issued, it is transformed by the current matrix. The practical rule is that the *last* transform specified is the *first* one applied to the vertex. The code uses this to spin the pendulum about its pivot and then move the pivot to the arm tip: `glTranslatef` is specified first, so the vertex is rotated first and translated last.

**The loop is the program.** After setup, `main()` enters `while True` and stays there. There is no callback, no idle handler, and no application object. The serial thread is the only code that runs outside the loop, and it communicates by assigning two module globals.

**What the clock does.** `clock.tick(60)` at the bottom of the loop sleeps until $1/60$ s has elapsed since the previous call. It is a ceiling, not a schedule: if a frame takes longer than 16.7 ms, `tick` returns immediately and the loop runs as fast as it can. Without it, the loop would spin at hundreds or thousands of frames per second, waste CPU, and compete with the serial thread for the GIL.

**What `flip` does.** With `DOUBLEBUF`, all drawing goes to the back buffer and `flip()` presents it atomically. Remove the call and the window shows an old or partially drawn frame.

### 3.3 The program from start to finish

This is the linear trace: what runs, in what order, and what exists after each step. Read it once before the detailed subsections; each step points to the subsection that expands it.

**Short answer.** There is no model object to initialise: the geometry is a set of module constants and the scene is redrawn every frame. The only thread is spawned at line 150. The program then runs a single `while True` loop that drains events, draws, and waits for the next frame.

**Initialisation order.**

| # | What runs | Creates or changes | State after it |
|---|---|---|---|
| 1 | Imports (19–37) | pygame/OpenGL bindings, `threading`, `serial`; `sys.path` entry | No window, no thread |
| 2 | Module constants and globals (39–49) | Geometry numbers; `theta_arm = 0`, `theta_pend = 0`, `use_degrees = False`, `serial_connected = False` | A valid “hanging at zero” pose exists as numbers |
| 3 | `main()` entry (137–148) | Local `display`, camera, and mouse state | Nothing drawn yet |
| 4 | `pygame.init()` (139) | SDL video, font, and event subsystems | A window can be created |
| 5 | `set_mode(..., OPENGL)` (141) | Window and GL context | `gl*` calls are legal from here on |
| 6 | `glClearColor`, `glEnable` (143–144) | Global GL state | Background and depth test set for every frame |
| 7 | `Thread(...).start()` (150) | The serial thread | PTY reader running; may be retrying |
| 8 | `Clock()` (151) | Frame pacer | — |
| 9 | `while True` (153) | The frame loop | Program runs until QUIT |

**Step 1 — imports and config (19–37).** Python imports pygame, the OpenGL bindings, `math`, `threading`, and `serial`. The walk-up loop then searches the script's directory and up to seven parents for `framework/common`, inserts it at the front of `sys.path`, and imports `MDCS_PTY_SIM_3D`. Importing pygame does not open a window. If the walk-up fails, the `from mdcs_config import ...` line raises before any GUI exists, so the failure appears as a terminal traceback, not a dialog.

**Step 2 — module state (39–49).** Ten geometry constants and four globals. The angles start at zero, which the renderer interprets as the pendulum hanging down and the arm at its reference position. The first frame therefore shows a valid pose even if no data has arrived. `use_degrees` and `serial_connected` are plain module globals; the HUD reads them directly.

**Step 3 — `main()` begins (137–148).** `main` declares `global use_degrees`, then creates a local `display` list, the camera angles `view_rot_x`, `view_rot_y`, `zoom`, and the mouse latch `mouse_down`/`last_mouse_pos`. These are locals of `main`; the serial thread cannot see them, and the event handlers mutate them directly because they run in the same function's scope.

**Step 4 — SDL and the window (139–142).** `pygame.init()` initialises the SDL subsystems. `pygame.display.set_mode(display, DOUBLEBUF | OPENGL | RESIZABLE)` creates a 1200 × 800 resizable window with a double-buffered OpenGL context and makes that context current. The returned surface is discarded; the code keeps its own `display` list because the resize handler mutates it. `set_caption` sets the title bar text. From this point until `pygame.quit()`, `gl*` calls are valid.

**Step 5 — global GL state (143–144).** `glClearColor` sets the light grey background used by every `glClear`. `glEnable(GL_DEPTH_TEST)` turns on the depth buffer so nearer surfaces hide farther ones. These are the only GL settings made outside the frame loop; everything else is set per frame.

**Step 6 — the thread spawn (150).** This is the only `threading.Thread` in the file. `daemon=True` means the thread will not keep the process alive at exit. The target is `serial_worker`; it begins executing immediately, potentially before the first frame is drawn. It opens the PTY, loops forever reading lines, and writes `theta_arm`, `theta_pend`, and `serial_connected`. It never touches the window, the GL context, or the camera. On failure it sets the flag false and sleeps 2 s using `pygame.time.wait`, then retries. §3.8 covers the loop in detail.

**Step 7 — the clock (151).** `pygame.time.Clock()` creates the frame pacer. It has no thread and no callback; it is just an object that remembers the last `tick` call.

**Step 8 — the frame loop (153–206).** Each iteration runs the same ten operations:

1. Drain the event queue (154–168). `QUIT` calls `pygame.quit()` and returns from `main`. `VIDEORESIZE` updates `display` and calls `glViewport`. `KEYDOWN` with `K_t` flips `use_degrees`. Mouse down/up/motion update `mouse_down`, the camera angles, and `zoom`.
2. Clear colour and depth (170).
3. Set the projection: `gluPerspective(45, aspect, 0.1, 100)` (171–172).
4. Set the model-view: translate by `(0, -3, zoom)`, rotate by `view_rot_x` about $x$, then `view_rot_y` about $y$ (173–174).
5. Draw the floor grid (176–181).
6. Draw the base (183).
7. Draw the assembly (185–200): push, rotate by the arm angle, draw shaft and riser, draw the arm, place and rotate the pendulum, pop.
8. Draw the HUD (202–203): switch to a pixel-space orthographic projection, draw the bar and two text surfaces, restore the matrices and state.
9. `pygame.display.flip()` (205).
10. `clock.tick(60)` (206).

**Step 9 — exit.** `QUIT` is the only exit. `pygame.quit()` shuts down the SDL subsystems, `main` returns, the module ends, and the interpreter tears down. The daemon thread is killed wherever it happens to be, with no `join`, no port close, and no final frame. If the thread is inside `pygame.time.wait(2000)`, that call may raise during teardown; at process exit it is harmless.

**The two threads.**

```text
main thread                              serial thread
-----------                              -------------
pygame.init()
set_mode()  -> window + GL context
Thread.start()  ---------------------->  serial_worker()
                                            serial.Serial(...)
clock = Clock()                             while True:
while True:                                   readline / parse
    event pump                                theta_arm = ...
    draw (reads theta_arm, theta_pend) <----  theta_pend = ...
    flip
    tick(60)
```

The arrow back is not a queue or a pipe. It is two ordinary global variable reads. There is no lock, no handshake, and no timestamp; the renderer simply uses whatever values are current when it reaches the draw calls.

**Where each object lives.**

| Object | Created at | Lifetime | Visible to the serial thread? |
|---|---|---|---|
| Window and GL context | `set_mode`, line 141 | until `pygame.quit()` | No |
| `theta_arm`, `theta_pend` | module import, line 47 | process exit | Yes — the only data channel |
| `use_degrees`, `serial_connected` | module import, lines 48–49 | process exit | `serial_connected` is written by it |
| Serial thread | line 150 | process exit (daemon) | — |
| Camera state | `main`, line 146 | `main` returns | No |
| `Clock` | line 151 | `main` returns | No |

**Startup-order consequences.**

- If `set_mode` fails (no display, no GL driver), the traceback appears before the serial thread exists.
- If the PTY is missing, the window still opens and renders the zero pose. The HUD shows `PORT NOT OPEN`; the thread retries every 2 s.
- If socat starts after the app, the first successful open flips the HUD to `CONNECTED` within 2 s, and the angles jump from zero to the current plant state.
- Data can arrive before the first frame. The first frame then shows a real sample rather than the zero pose; there is no ordering guarantee between the thread and the loop.

### 3.4 Source map

| Lines | Role |
|---|---|
| 1–17 | GPL header and a copied-in “1 kHz compensator / 20 kHz simulation” docstring |
| 19–25 | pygame, OpenGL, GLU, math, threading, serial imports |
| 27–37 | Walk-up config bootstrap; imports `MDCS_PTY_SIM_3D` |
| 39–44 | Display geometry constants |
| 46–49 | Global angles, unit flag, connection flag |
| 51–75 | `serial_worker()` — the only I/O thread |
| 77–85 | `draw_cyl()` — cylinder with two manual caps |
| 87–97 | `draw_motor_base()` — six coloured quads |
| 99–135 | `draw_ui_overlay()` — orthographic HUD |
| 137–209 | `main()` — window, events, camera, scene, loop |

The docstring is a copy-paste from the simulator/controller side. This file neither compensates nor simulates; it only renders. That is the first “vibe-coded” tell, and it is harmless.

### 3.5 Geometry constants are not plant parameters

| Constant | Value | Visible role |
|---|---:|---|
| `Lshaft` | 1.0 | Base collar height |
| `Rshaft` | 0.15 | Base collar radius |
| `L1` | 2.0 | Riser height |
| `R1` | 0.1 | Riser radius |
| `L2` | 4.0 | Arm length (the bar spans $\pm 2$) |
| `R2` | 0.1 | Arm radius |
| `L3` | 2.3 | Pendulum length |
| `R3` | 0.08 | Pendulum radius |
| `BaseS` | 2.0 | Base square side |
| `BaseH` | 0.6 | Base height |

Compare with the plant parameters in `furuta_sim.c`: $L_1 = 0.2$ m, $L_2 = 0.4$ m, $L_3 = 0.2$ m. The visual is roughly ten times larger, and the ratios are not exact:

| Quantity | Plant | Visual | Ratio |
|---|---:|---:|---:|
| Riser | 0.2 | 2.0 | 10.0 |
| Arm (pivot to pendulum) | 0.4 | 2.0 | 5.0 |
| Arm bar total | — | 4.0 | — |
| Pendulum | 0.2 | 2.3 | 11.5 |
| Tower top | 0.2 | 3.01 | 15.1 |

The visual is a schematic, not a scale model. In particular, the arm is drawn as a 4-unit bar **centred on the tower**, with the pendulum at its $+z$ end, 2 units from the axis. The plant's `L2` is the pivot-to-pendulum distance, so the visual's half-length (2.0) corresponds to `L2` (0.4), not the full bar. Do not read physical dimensions from the picture.

### 3.6 Scene graph and transform chain

World frame: $+x$ right, $+y$ up, $+z$ toward the default camera. The base sits on the $y = 0$ plane.

| Object | Translation | Rotation | Geometry |
|---|---|---|---|
| Base | none | none | box $2 \times 0.6 \times 2$ |
| Shaft | $(0, 0.01, 0)$ | $-90^\circ$ about $x$ | cylinder $r = 0.15$, length 1.0, spans $y \approx 0.01$ to $1.01$ |
| Riser | local $+z$ by 1.0 | same as shaft | cylinder $r = 0.1$, length 2.0, spans $y \approx 1.01$ to $3.01$ |
| Arm | $(0, 3.0, -2.0)$ | none | cylinder $r = 0.1$, length 4.0, spans $z = -2$ to $+2$ |
| Pendulum | $(0, 3.0, +2.0)$ | $\theta_2$ about $z$, then $+90^\circ$ about $x$ | cylinder $r = 0.08$, length 2.3, hangs down |

The shaft and riser use a local frame rotated $-90^\circ$ about $x$, which maps the cylinder's local $+z$ to world $+y$. The arm is drawn directly along world $+z$. The pendulum group is placed at the arm's far end; its first rotation is about the arm direction (local $z$), so the pendulum swings in the arm's vertical plane. The second $+90^\circ$ rotation tips the cylinder from $+z$ to $-y$, which is why $\theta_2 = 0$ hangs down and $\theta_2 = \pi$ points up.

At rest the pendulum tip is at $y \approx 0.7$, just above the base top at $0.6$. At $\theta_2 = \pi$ the tip is at $y \approx 5.3$. The base footprint is $x,z \in [-1, 1]$; the pendulum hangs at $z = 2$, outside the base, so there is no visual collision when the arm rotates.

### 3.7 The arm and pendulum rotations

The whole assembly is rotated first:

```python
glRotatef(math.degrees(-theta_arm), 0, 1, 0)
```

A positive rotation about world $+y$ is counter-clockwise when viewed from above. The unary minus therefore makes a positive plant `theta_arm` appear **clockwise** from above. The pendulum uses:

```python
glRotatef(math.degrees(theta_pend), 0, 0, 1)
```

with no negation, about the local arm axis pointing outward. A positive rotation about local $+z$ moves the hanging tip toward local $+x$, which is counter-clockwise when viewed from outside along $+z$.

So the two channels are not sign-treated identically: the arm is negated, the pendulum is not. If the plant convention is “counter-clockwise positive” for both, the rendered arm is mirrored while the pendulum is not. This may be an empirical correction for the camera or the motor polarity, or it may be an unnoticed inconsistency. It is worth a deliberate visual check with a known positive arm motion. See §3.12.

### 3.8 The serial thread

```python
def serial_worker():
    global theta_arm, theta_pend, serial_connected
    port_path = MDCS_PTY_SIM_3D
    while True:
        try:
            ser = serial.Serial(port_path, 115200, timeout=0.05)
            serial_connected = True
            while True:
                if ser.in_waiting > 500:
                    ser.reset_input_buffer()
                raw_line = ser.readline().decode('utf-8', errors='ignore').strip()
                if raw_line and '<' in raw_line and '>' in raw_line:
                    content = raw_line[raw_line.find("<")+1 : raw_line.find(">")]
                    parts = content.split()
                    if len(parts) >= 2:
                        try:
                            theta_arm = float(parts[0])
                            theta_pend = float(parts[1])
                        except ValueError:
                            continue
        except Exception:
            serial_connected = False
            pygame.time.wait(2000)
```

What it does, in order:

1. Opens the PTY with a 50 ms read timeout. On a PTY the baud is irrelevant; the timeout is what bounds a stalled `readline`.
2. Sets `serial_connected = True` as soon as `open()` succeeds. This does **not** mean data is arriving. If the simulator is stopped but socat is alive, the flag stays true and the angles freeze at their last values.
3. If more than 500 bytes are queued, flushes the entire input buffer. At roughly 50 B per line, that is about 10 lines, or 10 ms of data. This is a latency-control valve: when the consumer falls behind, it throws away stale samples rather than working through a backlog. For an animation that only needs the newest angles, that is the right trade.
4. Reads one line, decodes as UTF-8 with errors ignored, strips whitespace.
5. Requires the line to contain both `<` and `>`; extracts between the **first** `<` and the **first** `>`. It does not verify that `<` comes before `>`; a malformed fragment usually yields an empty or unparsable slice and is skipped.
6. Splits on **any whitespace**, not specifically tabs. This is robust to tabs, spaces, or mixed separators.
7. Parses only `parts[0]` and `parts[1]`. The other four channels are discarded as strings; they are never converted to float. This makes the animation's parse cheaper than the telemetry's.
8. On any exception — open failure, read error, device removal — sets `serial_connected = False` and waits 2 s before retrying. The retry loop is infinite; the thread is a daemon and dies with the process.

**Threading details.**

- `theta_arm` and `theta_pend` are module globals assigned in the worker and read in the render loop. Under the GIL each individual float store is atomic, but the **pair** is not. The worker can be preempted between the two assignments, so one frame can pair a new arm angle with an old pendulum angle. At 1 kHz updates and 60 fps rendering the window is tiny, but it is a real race. A tuple snapshot (`state = (arm, pend)`) would make the pair atomic.
- `serial_connected` is a bool; reads and writes are atomic enough for a status light.
- There is no queue, no lock, and no timestamp. The renderer simply reads the latest globals. That is the whole synchronisation design.
- Because the thread is a daemon and `main()` never signals it to stop, closing the window exits the process and the thread is killed. If the thread happens to be inside `pygame.time.wait(2000)` during `pygame.quit()`, that wait can raise in the daemon; at process exit it is harmless.

**Parsing edge cases.**

- A partial line that arrives without `>` is discarded.
- A line containing `nan` or `inf` parses successfully as a float. The model then receives a NaN transform and can disappear or produce undefined OpenGL behaviour. There is no finite-value check.
- If the stream merges two lines because a newline was lost, `readline` stops at the first newline, so the animation usually sees only the first line. The telemetry's buffer-based parser is more exposed to this; see §4.6.

### 3.9 The HUD

`draw_ui_overlay()` switches to a pixel-space orthographic projection, disables depth testing, enables alpha blending, and draws a 100 px translucent black bar at the top. It then renders two strings with pygame's font engine and blits them with `glDrawPixels`.

| Element | Content |
|---|---|
| Angle line | `PENDULUM: <p_val> <unit> ; ARM: <a_val> <unit>` in green-cyan |
| Status line | `SERIAL: CONNECTED` in green, or `SERIAL: PORT NOT OPEN` in red |
| Font | `pygame.font.SysFont('Consolas', 22, bold=True)` |
| Position | 30 px from the left; 40 px and 75 px below the top edge |
| Background | 100 px black bar at alpha 0.7 |

Details:

- The font is created **every frame**, inside `draw_ui_overlay`. On Linux, “Consolas” is usually absent, so pygame falls back to a default font. Creating a font object at 60 fps is wasteful; caching it once would be cheaper.
- `pygame.image.tostring(surf, "RGBA", True)` flips the surface vertically because OpenGL's pixel origin is bottom-left. The `True` argument is essential; without it the text is upside down.
- `glDrawPixels` is a legacy immediate-mode path. It works on a compatibility-profile context (the normal Linux Mesa setup) but not on a core profile. It also tends to synchronise the pipeline; for two small text surfaces at 60 fps it is fine.
- `glWindowPos2d` sets the raster position in window coordinates; the orthographic matrices are needed for the background quad, not for the pixel blit itself.
- The matrices are pushed and popped correctly, and depth test and blending are restored.
- The HUD converts at **render time**: `math.degrees(theta_arm)` if the unit flag is set, otherwise the raw radians. Toggling units therefore relabels the *entire* display immediately, with no mixed-unit history. This is the correct pattern, and it is the opposite of what the telemetry app does.
- The angles are the normalised plant angles, so the HUD wraps at $\pm 180^\circ$. A multi-turn arm rotation is not shown; the display jumps from $+180^\circ$ to $-180^\circ$.
- `T` toggles the unit flag. The same key in the simulator terminal means “disable the compensator”. The two meanings are separated only by window focus. If the terminal is focused and you press `T` to change units, you will switch the controller off instead.

### 3.10 Camera and interaction

The projection is a 45° perspective with near 0.1 and far 100. The model-view transform is:

```python
glTranslatef(0, -3, zoom)
glRotatef(view_rot_x, 1, 0, 0)
glRotatef(view_rot_y, 0, 1, 0)
```

Initial state: `view_rot_x = 20`, `view_rot_y = 45`, `zoom = -18`.

Because the translation is applied first in code and the rotations after it, the model is rotated about its own origin and then shifted. The orbit pivot is the model's base, not its centre of mass. Pitching the view therefore swings the tall tower through a wide arc, which is normal for a base-pivot turntable but can move the top out of frame.

| Input | Effect | Rate | Clamp |
|---|---|---|---|
| Left-drag horizontally | Yaw | 0.5° per pixel | None |
| Left-drag vertically | Pitch | 0.5° per pixel | None |
| Right-drag vertically | Zoom | 0.1 units per pixel | None |
| `T` | Toggle radians/degrees | — | — |
| Window resize | Update viewport and aspect | — | — |

Quirks:

- `mouse_down` is set by **any** mouse button and cleared by **any** button release. Holding left and right together and releasing one stops the drag even though the other is still down.
- The motion handler checks `pygame.mouse.get_pressed()` rather than the event's button, so the state is polled globally. A middle-button drag sets `mouse_down` but matches neither branch; it only updates `last_mouse_pos`.
- `zoom` is unbounded. It starts at $-18$; dragging down increases it toward 0, moving the camera into the model. Positive values put the camera behind the near plane. There is no clamp and no reset key.
- Pitch is unbounded; the model can be turned upside down.
- `last_mouse_pos` is updated only on motion. Re-entering the window with a button held can produce one large delta.
- The resize handler sets `display[0], display[1] = event.w, event.h` and calls `glViewport`. The perspective aspect is recomputed each frame. A zero-height resize would divide by zero in `gluPerspective`; SDL normally does not report zero, but minimising is an edge case.
- There is no pan and no view-reset shortcut.

### 3.11 The render loop

Each frame:

1. Drain pygame events (quit, resize, key, mouse).
2. Clear colour and depth.
3. Set the perspective and model-view.
4. Draw a 31 × 31 grid on the $y = 0$ plane, from $-15$ to $+15$ with spacing 1.
5. Draw the base box.
6. Push the arm rotation, draw shaft, riser, arm, and pendulum.
7. Draw the HUD.
8. `pygame.display.flip()`.
9. `clock.tick(60)`.

The loop is a **sample-and-hold** display. The serial thread may update the angles at 1 kHz, but the renderer reads them once per frame and draws that pair. There is no interpolation between samples and no motion blur. At 60 fps the motion is smooth enough for a human, but the displayed angle is always the latest sample, not the sample corresponding to a fixed frame time. If a frame is late, the next frame jumps to the newest angle; it does not replay the skipped samples.

The frame cap is a ceiling, not a guarantee. A slow GPU, a software rasteriser, or a loaded desktop can drop below 60 fps; `clock.tick(60)` then returns immediately and the loop runs as fast as it can. The serial thread is independent, so the data stays current even when rendering stutters; the picture simply updates less often.

### 3.12 Sign audit

This is the one part of the animation that cannot be verified from the source alone, because it depends on the physical sign convention of the plant. The facts are:

| Channel | Code | Axis | Apparent direction |
|---|---|---|---|
| Arm | `glRotatef(-degrees(theta_arm), 0, 1, 0)` | world $+y$ | Positive `theta_arm` appears clockwise from above |
| Pendulum | `glRotatef(+degrees(theta_pend), 0, 0, 1)` | local $+z$ (outward along arm) | Positive `theta_pend` follows the right-hand rule about the outward arm axis |

The MDCS convention is “clockwise = negative, counter-clockwise = positive”. If the plant's positive arm angle is counter-clockwise from above, then the arm's minus sign **mirrors** it. The pendulum has no minus sign, so the two channels do not share a handedness. A mirrored arm with an unmirrored pendulum is not a rigid-body mirror; the relative geometry is only correct at $\theta_1 = 0$ or $\theta_2 = 0$ or $\pi$.

Possible explanations:

1. The plant's positive arm angle is physically clockwise (motor polarity), and the minus sign corrects it. In that case the pendulum's positive direction may also be physically reversed, and the missing minus is the odd one.
2. The camera is intended to be viewed from the opposite side, and one sign was flipped empirically.
3. It is a vibe-coded inconsistency that happens to look plausible for small motions.

The safe check: command a small positive arm motion with the pendulum hanging down, and compare the rendered swing direction with the physical/plant convention. If they disagree, flip one sign and re-check both. Do not “fix” only the arm without checking the pendulum; the pair must be consistent.

### 3.13 Drawing details and resource quirks

`draw_cyl()` creates a new GLU quadric on every call:

```python
q = gluNewQuadric()
gluCylinder(q, r, r, l, 32, 1)
gluDisk(q, 0, r, 32, 1)
...
```

It never calls `gluDeleteQuadric(q)`. Four cylinders are drawn per frame (shaft, riser, arm, pendulum), so at 60 fps that is 240 quadric objects per second, 14,400 per minute, and about 864,000 per hour. Each is a small heap allocation; the leak is slow but real, and it is made worse by creating them inside the display loop instead of once at startup. The visual result is unaffected in a short run; a long-running kiosk display would grow.

Other drawing facts:

- The base is six quads with per-face colours. Fixed-function `glColor3f` inside `glBegin`/`glEnd` is legal, and with no lighting the baked colours are what give the box its 3D look.
- Lighting is never enabled. Normals are irrelevant; the cylinder caps can face the “wrong” way without visual consequence.
- Backface culling is never enabled, so all faces render. With the depth test on, the nearest surface wins.
- The grid and the base bottom are coplanar at $y = 0$. The base's top and sides hide the interior from above, so z-fighting is not usually visible; orbiting below the floor can expose it.
- The cylinder caps are drawn manually with `gluDisk`. `gluCylinder` supplies the side surface; the two disks close it. The top disk is translated to $z = l$; the bottom disk is at $z = 0$.
- The scene is roughly 500 triangles plus 62 grid lines. Geometry is not the bottleneck; per-frame object creation and `glDrawPixels` are more expensive than the mesh.
- `pygame.image.tostring` is deprecated in pygame 2.2+ in favour of `tobytes`; the call still works, but it is on the deprecation path.

### 3.14 Failure modes

| Symptom | Likely cause | What is actually happening |
|---|---|---|
| `PORT NOT OPEN` in red | socat not running, wrong path, permissions | `serial.Serial()` is raising; the thread retries every 2 s |
| `CONNECTED` but the model is frozen | PTY open, simulator not writing | The flag only means `open()` succeeded |
| Model at zero, no motion | Simulator not started, or both bridges not present | The sim writes only if both `*_in` fds are valid |
| Jerky motion | Rendering below 60 fps, or serial backlog flushing | The display is sample-and-hold; stale lines are dropped |
| Model disappears / flickers | A `nan` or `inf` reached the transform | No finite-value validation in the parser |
| Text upside down | `pygame.image.tostring(..., True)` changed/removed | The flip flag is required for OpenGL's bottom-left origin |
| Window resizes but image stretches | `VIDEORESIZE` not delivered by the backend | The viewport/aspect update depends on the event |
| `T` disables the controller | Terminal has focus, not the pygame window | The same key means different things in the two windows |
| Long-run memory growth | `gluNewQuadric` objects are never deleted | Four new quadrics per frame |

---

## 4. `furuta_telemetry.py` — the strip-chart

### 4.1 At a glance

| Property | Value |
|---|---|
| Toolkit | PySide6 (Qt 6) + pyqtgraph + NumPy |
| Window | 1200 × 750, one plot, one shared y-axis |
| Channels | 6: arm angle, pendulum angle, arm velocity, pendulum velocity, torque, effective voltage |
| Ingest | 1 kHz, one Qt signal per line |
| Buffer | 600 s ring, 600,000 samples per channel, float64 |
| Visible window | 10 s, auto-scrolling |
| Refresh | 20 ms QTimer, 50 Hz |
| Time base | Synthetic: `sample_count × 0.001 s` |
| Export | Full buffered CSV, 6 decimals, rebased to zero |
| Shutdown | No clean stop for the worker thread |

### 4.2 From zero: Qt, signals, and pyqtgraph

This subsection assumes no prior contact with Qt or pyqtgraph.

**Qt is an application framework, not a plotting library.** PySide6 is the official Python binding for Qt 6. A Qt program has exactly one `QApplication`. It represents the GUI thread, owns the event loop, and dispatches every event. Widgets are objects that paint themselves and receive events; they are arranged in a parent-child tree and sized by layouts. Nothing is visible until `show()`; nothing is dispatched until `app.exec()`.

**pyqtgraph is a widget library for live plots.** It is built on Qt's graphics scene, not on matplotlib. A `GraphicsLayoutWidget` is a Qt widget. `addPlot()` returns a `PlotItem`. `plot()` adds a `PlotDataItem`, which is one curve. `setData(x, y)` replaces that curve's points. The design goal is repeated updates at tens of hertz, which is why this app uses it instead of matplotlib.

| Term | Meaning in this file |
|---|---|
| `QApplication` | Owns the GUI thread and the event loop. One per process. |
| Widget | A rectangular object with paint and event handlers: window, label, button, checkbox, plot. |
| Layout | An invisible object that positions child widgets: `QVBoxLayout` (vertical), `QHBoxLayout` (horizontal). |
| Event loop | `app.exec()`: fetch events and dispatch them. Blocks until the application quits. |
| Signal | A typed notification declared on a class, e.g. `data_signal = Signal(np.ndarray)`. |
| Slot | A callable connected to a signal. |
| Emit | Send the signal. A direct connection calls the slot immediately; a queued connection posts an event. |
| Thread affinity | The thread a `QObject` belongs to. It decides where the object's slots run. |
| `QThread` | A thread handle, not a thread body. A worker object is moved onto it. |
| `QTimer` | A timer that emits `timeout` on its owner's event loop. |
| `SignalProxy` | A pyqtgraph helper that rate-limits a Qt signal. |

**The event loop is the program.** After construction, `app.exec()` runs and never returns until the last window closes. Everything afterwards is a reaction to an event: a click, a key, a timer expiry, a queued signal, a repaint request. The GUI code has no loop of its own; Qt owns the loop.

**Signals are how the serial thread talks to the GUI.** `SerialWorker` declares `data_signal = QtCore.Signal(np.ndarray)`. The worker emits an array from its own thread; the window's `update_buffers` slot is connected. Because the worker object lives in the worker thread and the window lives in the GUI thread, Qt uses a queued connection: `emit` packages the argument into an event and posts it to the GUI thread's queue. The slot runs later, on the GUI thread, between other events. No lock is needed because the worker does not mutate the array after emitting it.

The connection is made in the constructor, before `app.exec()` starts. Any emission during that window is queued and delivered once the loop runs. In practice the constructor takes milliseconds while opening the PTY takes longer, so little is queued.

**`QThread` is not what it looks like.** In many languages you subclass `Thread` and override `run()`. In Qt you normally create a plain `QThread`, create a worker `QObject`, call `worker.moveToThread(thread)`, connect `thread.started` to `worker.run`, and call `thread.start()`. The thread starts, emits `started`, and `run` is invoked in that thread. If `run` returned, the thread would then enter its own event loop. Here `run` contains an infinite `while`, so it never returns and the event loop never gets control. That is why `quit()` would not stop it; see §4.14.

**`QTimer` drives the redraw.** `self.timer.start(20)` asks Qt to emit `timeout` every 20 ms on the GUI thread. It is not a real-time timer: under load it fires late, and missed intervals collapse into one. The 50 Hz refresh is a target, not a guarantee.

**Widgets are single-threaded.** Every widget access and every array write happens on the GUI thread. The worker only reads the serial port and emits. That is the central design rule of the file.

**The smallest Qt program.** Every Qt application has the same skeleton:

```python
import sys
from PySide6 import QtWidgets

app = QtWidgets.QApplication(sys.argv)
win = QtWidgets.QMainWindow()
win.show()
sys.exit(app.exec())
```

`furuta_telemetry.py` follows it exactly: `app` at line 293, `TelemetryDash` (a `QMainWindow` subclass) at 294, `show` at 295, `exec` at 296.

**pyqtgraph in four calls.**

```python
widget = pg.GraphicsLayoutWidget()   # the Qt widget
plot = widget.addPlot()              # one PlotItem
curve = plot.plot(pen=...)           # one PlotDataItem
curve.setData(x, y)                  # replace its points
```

`init_ui` wraps these and adds a legend, a grid, axis labels, two `InfiniteLine` crosshair items, a `TextItem` tooltip, and a `SignalProxy` that throttles mouse-move handling to 60 Hz.

### 4.3 The program from start to finish

This is the linear trace for the telemetry app. It is longer than the animation's because the window is built from many widgets and because two independent event sources feed it.

**Short answer.** The graph is built in `init_ui()` (lines 112–172): one `PlotItem` and six curves. The worker thread is spawned at line 106; the 20 ms refresh timer starts at line 110. After `app.exec()` (line 296), everything is event-driven: queued samples, timer ticks, and user input all arrive on the GUI thread.

**Initialisation order.**

| # | What runs | Creates or changes | State after it |
|---|---|---|---|
| 1 | Imports (19–36) | NumPy, PySide6, pyqtgraph, `serial`, `sys.path` entry | No app, no window |
| 2 | Module constants (38–43) | `CHANNELS = 6`, `FS = 1000`, `HISTORY_SEC = 600`, `VIEW_SEC = 10`, `MAX_SAMPLES = 600000` | Buffer size fixed |
| 3 | `QApplication(sys.argv)` (293) | GUI thread and event loop object | Widgets can be created |
| 4 | `TelemetryDash(...)` (294) | Window object; runs the constructor | Nothing shown or dispatched yet |
| 5 | `np.zeros` ×2 (82–83) | 4.8 MB + 28.8 MB of buffers | Ring exists, filled with zeros |
| 6 | `init_ui()` (99) | Central widget, plot, six curves, controls | Dashboard tree complete |
| 7 | Worker and `QThread` (101–106) | Worker object, thread, connections | PTY reader starts |
| 8 | `QTimer.start(20)` (108–110) | Timer | Fires only once the loop runs |
| 9 | `win.show()` (295) | Native window mapped | First paint requested |
| 10 | `app.exec()` (296) | Event loop | Runs until the window closes |

**Step 1 — imports and constants (19–43).** Nothing is allocated yet. `MAX_SAMPLES` is computed once as an integer; the arrays that use it are created later, in the constructor.

**Step 2 — `QApplication` (293).** It must exist before any widget. Creating it records the current thread as the GUI thread; every widget created afterwards belongs to that thread.

**Step 3 — the constructor (77–110).** `TelemetryDash.__init__` runs synchronously on the GUI thread before the window is shown. In order:

1. `super().__init__()` sets up the `QMainWindow`.
2. `setWindowTitle` and `resize(1200, 750)`.
3. `np.zeros(MAX_SAMPLES)` and `np.zeros((CHANNELS, MAX_SAMPLES))` allocate the ring buffer. This is 33.6 MB and typically takes a few milliseconds.
4. Counters and flags: `ptr`, `tick`, `last_t`, rate counters, `auto_scroll`, `use_degrees`.
5. Labels and colours.
6. `init_ui()` builds the visible dashboard.
7. The worker thread is created and started.
8. The refresh timer is created and started.

The order matters. The arrays exist before the worker can emit into them. `init_ui` exists before any slot that touches the plot can run. The timer starts last so that the first refresh cannot fire before the plot exists.

**Step 4 — `init_ui` (112–172).** This is where the graph is initialised. In order:

1. A central `QWidget` and a `QVBoxLayout` are created and installed on the window.
2. A `QLabel` for the rate and buffer statistics is added, right-aligned.
3. `pg.GraphicsLayoutWidget()` is created and added to the layout.
4. `addPlot()` creates the single `PlotItem`; grid, legend, and bottom axis label are configured.
5. X auto-range is disabled and the initial range is set to $[-10, 0]$ s.
6. Two `InfiniteLine` objects and a `TextItem` form the crosshair; all three are added to the plot.
7. Six curves are created in a list comprehension, one per channel, each with its colour and label.
8. The control row is built: six checkboxes, the unit button, the LIVE button, Export CSV, and Clear Buffer.
9. A `SignalProxy` on `scene().sigMouseMoved` is created with a 60 Hz rate limit.

When `init_ui` returns, the widget tree is complete and the plot holds six empty curves. Nothing has been drawn yet.

**Step 5 — the worker thread (101–106).** Six statements, in order:

1. `self.worker_thread = QtCore.QThread()` creates the thread handle.
2. `self.worker = SerialWorker(port)` creates the worker object. Its `__init__` stores the path and sets `running = True`; it does not open the port.
3. `self.worker.moveToThread(self.worker_thread)` changes the worker's thread affinity from GUI to worker.
4. `self.worker.data_signal.connect(self.update_buffers)` creates the queued connection.
5. `self.worker_thread.started.connect(self.worker.run)` arranges for `run` to be called when the thread starts.
6. `self.worker_thread.start()` starts the OS thread. `run` opens the PTY and enters its read loop.

The serial port is opened inside `run`, not in the constructor and not on the GUI thread. That is why a missing PTY does not prevent the window from appearing; the worker simply retries every second.

**Step 6 — the timer (108–110).** `QtCore.QTimer()` is owned by the window, so it lives on the GUI thread. `timeout` is connected to `refresh_plot` and `start(20)` arms it. The first timeout is delivered only after `app.exec()` begins.

**Step 7 — show and exec (295–296).** `show()` maps the window and schedules a paint event. `exec()` enters the event loop. From this point the constructor is over and every action is a reaction to an event.

**The three event streams.** Once `exec()` is running, the program is driven by three independent sources:

| Source | Nominal rate | Delivered as | Handler | Runs on |
|---|---:|---|---|---|
| Serial data | 1 kHz | queued signal | `update_buffers` | GUI thread |
| Refresh timer | 50 Hz | timer event | `refresh_plot` | GUI thread |
| User input | as needed | widget events / proxy | button and checkbox slots, `mouse_moved` | GUI thread |

The worker thread runs no Qt event loop and touches no widgets. It only reads bytes and emits.

**What happens on the first sample.** The worker parses a line, builds a six-element float64 array, and emits. Qt posts an event. The GUI thread eventually calls `update_buffers`, which writes at `ptr = 0` with `t = 0`, then advances `ptr` and `tick`. If `refresh_plot` ran before that, it returned immediately at `tick == 0`. Within 20 ms the first point appears at $x = 0$; the view is $[-10, 0]$, so the point sits at the right edge and the trace grows leftwards as time advances.

**Shutdown.** Closing the window ends `app.exec()`. `sys.exit` raises `SystemExit`, the interpreter tears down, and the `TelemetryDash` object is destroyed. Its `QThread` child is destroyed while the worker is still running. Depending on the Qt build, that produces a “QThread: Destroyed while thread is still running” warning or an abort. There is no `closeEvent`, no stop flag, and no `wait()`. §4.14 analyses the consequences.

**The two threads.**

```text
GUI thread                                worker thread
----------                                -------------
QApplication
TelemetryDash.__init__
  np.zeros x2
  init_ui()  -> plot + 6 curves
  QThread.start()  -------------------->  run()
                                            serial.Serial(...)
  QTimer.start(20)                          while running:
app.exec()                                    read / parse
  <---- data_signal (queued) ----------------- emit(array)
  update_buffers()
  timeout every 20 ms
  refresh_plot() -> setData()
```

**Where each object lives.**

| Object | Created at | Thread affinity | Lifetime |
|---|---|---|---|
| `QApplication` | `__main__`, line 293 | GUI | process |
| `TelemetryDash` | `__main__`, line 294 | GUI | until close |
| `time_data`, `y_data` | `__init__`, lines 82–83 | GUI | window |
| `PlotItem`, six curves | `init_ui`, lines 121–139 | GUI | window |
| `SerialWorker` | `__init__`, line 102 | moved to worker thread | process (never stopped) |
| `QThread` | `__init__`, line 101 | handle on GUI | window, but still running at teardown |
| `QTimer` | `__init__`, line 108 | GUI | window |
| `serial.Serial` | `run`, line 56 | worker | until exception or process exit |

**Startup-order consequences.**

- Creating a widget before `QApplication` is a hard error; the file creates the app first.
- If `np.zeros` fails (out of memory), the constructor raises before any window is shown.
- If the PTY is missing, the window still opens and the plot stays empty; the worker retries every second.
- If data arrives before `exec()`, it is queued, not lost. The queue is effectively unbounded (limited only by memory), so a long constructor would delay but not drop samples.
- The first `refresh_plot` may fire before the first sample and returns at `tick == 0`; the plot stays blank until data arrives.

### 4.4 Source map

| Lines | Role |
|---|---|
| 1–17 | GPL header and the same copied-in docstring |
| 19–25 | sys, math, serial, time, NumPy, PySide6, pyqtgraph |
| 27–36 | Config bootstrap; imports `MDCS_PTY_SIM_GRAPH` |
| 38–43 | Channel count, sample rate, history, view, buffer size |
| 45–74 | `SerialWorker` — read, buffer, parse, emit |
| 76–110 | `TelemetryDash.__init__` — state, arrays, worker, timer |
| 112–172 | `init_ui` — plot, crosshair, curves, controls |
| 174–176 | `toggle_units` |
| 178–187 | `toggle_live_mode` |
| 189–195 | `clear_buffer` |
| 197–212 | `update_buffers` — the ingest slot |
| 214–222 | `mouse_moved` — crosshair |
| 224–255 | `refresh_plot` — the 50 Hz render |
| 257–290 | `save_data` — CSV export |
| 292–296 | `main` |

### 4.5 Configuration and memory budget

```python
CHANNELS = 6
FS = 1000
HISTORY_SEC = 600
VIEW_SEC = 10
MAX_SAMPLES = FS * HISTORY_SEC
```

| Array | Shape | Bytes |
|---|---|---:|
| `time_data` | 600,000 float64 | 4.8 MB |
| `y_data` | 6 × 600,000 float64 | 28.8 MB |
| Total persistent buffers | — | 33.6 MB |

That is a modest allocation for a desktop, but it drives the performance behaviour in §4.11: once the ring is full, every refresh copies all 33.6 MB unless the code is careful. It is not careful.

| Channel | Label | Colour | Unit | Converted to degrees? |
|---:|---|---|---|---|
| 0 | `Theta` | cyan | rad | Yes |
| 1 | `Alpha` | magenta | rad | Yes |
| 2 | `T_dot` | orange-red | rad/s | Yes |
| 3 | `A_dot` | green | rad/s | Yes |
| 4 | `Torque` | yellow | N·m | No |
| 5 | `Cmd_V` | white | V | No |

The names are inherited from an earlier version and are easy to misread:

- `Alpha` is the **pendulum angle** $\theta_2$, not angular acceleration.
- `T_dot` is the **arm angular velocity** $\dot{\theta}_1$, not a torque derivative.
- `A_dot` is the **pendulum angular velocity** $\dot{\theta}_2$, not an acceleration.
- `Cmd_V` is the **effective voltage after the dead zone**, not the raw PWM command.

None of the labels carries a unit. The y-axis label says only “Time” on the x-axis; there is no y-axis label at all. The legend gives names, not units. This becomes important when exporting.

### 4.6 The serial worker

```python
class SerialWorker(QtCore.QObject):
    data_signal = QtCore.Signal(np.ndarray)

    def run(self):
        while self.running:
            try:
                ser = serial.Serial(self.port, 115200, timeout=0.001)
                buffer = ""
                while self.running:
                    if ser.in_waiting:
                        raw = ser.read(ser.in_waiting).decode('utf-8', 'ignore')
                        buffer += raw
                        while "\n" in buffer:
                            line, buffer = buffer.split("\n", 1)
                            clean = line.strip()
                            if clean.startswith("<") and clean.endswith(">"):
                                try:
                                    values = [float(x) for x in clean[1:-1].split()]
                                    if len(values) >= CHANNELS:
                                        data_arr = np.array(values[:CHANNELS], dtype=np.float64)
                                        self.data_signal.emit(data_arr)
                                except: pass
                    time.sleep(0.0001)
            except Exception:
                time.sleep(1.0)
```

The flow is different from the animation's `readline`:

1. Open the PTY with a 1 ms timeout.
2. If bytes are available, read **all** of them at once, decode, and append to a Python string buffer.
3. Split on newlines. The last partial line stays in `buffer` for the next read. This is a proper streaming parser; it survives reads that split a line in the middle.
4. Strip the line; require it to start with `<` and end with `>`.
5. Split the interior on whitespace, convert every token to float, require at least six values, take the first six, and emit a float64 array.
6. Sleep 0.1 ms and repeat. When idle, the loop polls at about 10 kHz; when data is flowing at 1 kHz, it reads roughly one line per iteration.

Properties and quirks:

- **The buffer prevents line tearing.** A read that ends mid-number is kept until the next chunk arrives. This is the main advantage over the animation's `readline` approach.
- **The `startswith`/`endswith` check is weak.** If a newline is lost and two records are concatenated, the combined string still starts with `<` and ends with `>`. The interior then contains an embedded `<`; the float conversion fails and the whole combined record is dropped. That fails safe for most corruptions, at the cost of losing both samples.
- **A bare `except: pass`** wraps the parse. It swallows every exception in that block, including unexpected ones. A malformed line is silently skipped; there is no counter or warning.
- **No finite-value check.** `nan` and `inf` parse and enter the buffer. Pyqtgraph may draw gaps or blow up the auto-range.
- **No timestamps.** The worker emits only the six numbers. The arrival time is discarded. Everything about the x-axis is reconstructed later from the sample count.
- **No sequence numbers.** A dropped line is indistinguishable from a slow line. The only clue is the measured packet rate.
- **Reconnect is 1 s.** Any exception in the inner loop unwinds to the outer `except`, sleeps 1 s, and reopens. The buffer is reset, so a partial line at the moment of failure is discarded.
- **`self.running` is never set to false.** There is no `stop()` method and no `closeEvent`. The worker thread runs until the process dies.
- **The inner loop never returns**, so the QThread's event loop never runs. `worker_thread.quit()` would not interrupt it even if it were called; only clearing `running` (and waiting for the current read/sleep) would.
- **The 115200 baud is cosmetic**, as in the animation. The PTY ignores it. A real UART at that rate could not carry the stream.
- **The 0.1 ms sleep is a poll interval, not a sample interval.** It bounds latency and CPU; it does not pace the data.
- **The signal carries a NumPy array by reference.** The worker does not mutate the array after emitting it, so the GUI receives a stable object. The array is small (6 float64), so the allocation cost is trivial.

### 4.7 The ring buffer and the synthetic time axis

`update_buffers` is the Qt slot that receives each array:

```python
t = self.tick * 0.001
self.time_data[self.ptr] = t
self.last_t = t
for i in range(CHANNELS):
    val = data[i]
    if self.use_degrees and i < 4:
        val = math.degrees(val)
    self.y_data[i, self.ptr] = val
self.ptr = (self.ptr + 1) % MAX_SAMPLES
self.tick += 1
self.pkts_since_last_update += 1
```

The time assigned to sample $k$ is:

$t_k = k \times 0.001\ \mathrm{s}$

where $k$ is `tick`, the number of **received** samples since the last clear. This is not the arrival time. It is a counter multiplied by the nominal control period.

Consequences:

- If the producer is exactly 1 kHz and every line arrives, the axis matches wall time.
- If the actual rate is 900 Hz, 100 s of wall time contains 90,000 samples, and the plot labels it 90 s. The x-axis runs 10% slow. The `Serial Rate` indicator shows 900 Hz, but the axis and the CSV do not.
- If lines are dropped during a GUI stall, `tick` counts only the survivors, so the axis compresses further. The gap is invisible: the samples before and after the gap are adjacent in the buffer, and pyqtgraph draws a line between them as if nothing happened.
- If the worker reconnects after a 1 s outage, `tick` continues smoothly; the outage leaves no mark.
- For frequency-domain analysis, the assumed sample rate is 1000 Hz. If the true rate differs, every frequency estimate scales by the ratio of true rate to 1000.

The ring mechanics are standard:

$p_{k+1} = (p_k + 1) \bmod N$

where $N = 600000$ and $p$ is `ptr`. `tick` is unbounded (a Python int), so the code can tell whether the ring has wrapped:

- If `tick < N`, the valid samples are `[0, ptr)`.
- If `tick >= N`, the valid samples are `[ptr, N)` followed by `[0, ptr)`, oldest first.

`refresh_plot` and `save_data` both use that rule. The concatenation is correct but expensive; see §4.11.

`last_t` is the synthetic time of the most recent sample. In live mode the view is `[last_t - 10, last_t]`. On the first sample, `last_t = 0`, so the view is $[-10, 0]$ and the first point sits at the right edge.

**A concrete example.** Suppose the true stream is 950 Hz for 60 s. The worker receives 57,000 samples. The plot's x-axis spans 57 s, not 60 s. A 2 Hz oscillation in the data appears at $2 \times 1000/950 = 2.105$ Hz if you analyse the CSV with $F_s = 1000$. The error is 5%. This is small for a qualitative view and significant for identification.

### 4.8 The UI

`init_ui()` builds a single `GraphicsLayoutWidget` with one `PlotItem`, a legend, a grid, and a bottom axis labelled “Time” in seconds. Six `PlotDataItem` curves are created with the colours in §4.5.

The crosshair is two `InfiniteLine` objects and a `TextItem` tooltip. A `SignalProxy` limits mouse-move handling to 60 Hz. On a move inside the plot, the code maps the scene position to view coordinates and sets both lines and the tooltip to $(x, y)$.

**The tooltip is a cursor readout, not a data probe.** It prints the mouse's y coordinate, not the value of any curve at that time. With three curves visible and different units, “Value: 1.234” is ambiguous; it is simply where the cursor is. It does not snap to a curve, list all channels, or interpolate a sample. Treat it as a coordinate display.

The control row contains:

| Control | Behaviour |
|---|---|
| Six checkboxes | Show/hide a curve; default on for Theta, Alpha, Torque (0, 1, 4) |
| `Radians` / `Degrees` | Checkable button; text shows the *current* unit, not the action |
| `LIVE` / `PAUSED` | Checkable; controls auto-scroll and x-axis mouse panning |
| `Export CSV` | Saves the whole buffer; requires PAUSED |
| `Clear Buffer` | Zeroes the arrays and resets the counters |

The default hides the two velocities and the voltage. That keeps the first view readable, because all six channels share one y-axis. The trade-off is scale: angles are $\pm 3.14$, torque is roughly $\pm 0.6$, and voltage is $\pm 12$. A single axis cannot show all three well. The furnace telemetry solves this with three separate plots; the Furuta app does not.

Checkbox changes take effect at the next 20 ms refresh, not immediately. That is imperceptible.

### 4.9 Units: converted at arrival, not at display

This is the most important UI bug in the file.

```python
if self.use_degrees and i < 4:
    val = math.degrees(val)
self.y_data[i, self.ptr] = val
```

The conversion happens **when the sample arrives**, using the current value of `use_degrees`. The buffer stores whatever unit was active at that moment. If the user toggles the button mid-run:

- Samples before the toggle are in radians.
- Samples after the toggle are in degrees.
- The plot reads one continuous array and draws both.
- The y-axis has no unit label to reveal the change.
- The CSV exports the mixed array.

The jump is a factor of $180/\pi \approx 57.2958$. A pendulum angle near $1$ rad becomes $57.3$; on the same axis, that looks like a huge discontinuity. The effect persists until the whole 600 s ring has been overwritten, which takes another 10 minutes.

The animation does the opposite: it stores raw radians globally and converts at render time. Toggling there is instant and consistent. The telemetry app should use the same pattern: keep SI in the buffer, convert in `refresh_plot` and `save_data`.

Channels 4 and 5 (torque and voltage) are never converted, correctly. But the labels do not say so, and `Cmd_V` is already a voltage, so “degrees” has no meaning for it.

### 4.10 LIVE, PAUSED, and what “pause” really means

`toggle_live_mode(checked)` sets `auto_scroll`, changes the button text and colour, and enables or disables x-axis mouse interaction:

- **LIVE:** the refresh forces the x range to `[last_t - 10, last_t]`; mouse x panning is disabled.
- **PAUSED:** the x range is left alone; the user can pan and zoom x. New samples continue to arrive.

Pausing **does not stop acquisition**. The worker keeps reading, the ring buffer keeps filling, and `tick` keeps increasing. “PAUSED” means “the view no longer follows the newest sample”, not “the data is frozen”.

Three consequences:

1. If you pause at wall time $T$ and wait 30 s, then resume, the view jumps to the newest sample and the 30 s of data collected during the pause is already in the buffer. You did not lose it; you simply were not looking at it.
2. If you pause and then export, the CSV contains the **entire** buffer, including the samples collected after the pause. The pause does not define an export window.
3. If you pause and scroll back, the plot continues to update the curves in the visible range as new samples enter it. The view is static, but the data underneath is live.

The x-axis mouse interaction is also asymmetric: when paused, dragging pans; when live, x panning is disabled but y zoom remains. There is no keyboard shortcut and no “jump to now” button other than toggling LIVE.

### 4.11 The refresh path and its performance cliffs

`refresh_plot` runs every 20 ms. In the common case (buffer not yet full, 10 s view) it is cheap. In the long-run case it is not.

The code path:

1. Once per second, compute the measured packet rate and the buffer fill percentage.
2. If `tick == 0`, return.
3. If live, set the x range to the last 10 s.
4. Read the current view range.
5. Build `x_f` and `y_f`:
   - If not full: `time_data[:ptr]`, `y_data[:, :ptr]` — views, no copy.
   - If full: `np.concatenate((time_data[ptr:], time_data[:ptr]))` and the same for every channel — **full copies**.
6. Build a boolean mask over the whole array: `(x_f >= xmin - 0.5) & (x_f <= xmax + 0.5)`.
7. Fancy-index `x_f[mask]` and each `y_f[i][mask]`.
8. Send the visible subset to pyqtgraph for each checked curve.

**Cost when the ring is full.**

| Item | Size per refresh |
|---|---:|
| `x_f` concatenation | 4.8 MB |
| `y_f` concatenation | 28.8 MB |
| Mask temporaries | ~1.8 MB |
| Visible slices (10 s) | ~0.6 MB |
| Total memory touched | ~36 MB |

At 50 Hz that is about **1.8 GB/s** of copying and allocation, plus the mask scan over 600,000 samples. On a modern desktop this may still run, but it consumes a large fraction of the refresh budget and produces latency spikes. The GUI thread is also the thread that processes the 1 kHz signal events, so a slow refresh delays ingest processing and grows the Qt event queue.

**Cost when zoomed out.** If the user zooms the x-axis to the full 600 s, the mask selects every sample and pyqtgraph receives 600,000 points per checked curve. There is no downsampling and no `setClipToView`. `setData` with 600k points can take tens of milliseconds per curve; with three curves the refresh can exceed the 20 ms timer and the plot visibly lags.

**The 0.5 s margin.** The mask extends half a second beyond each edge so that line segments crossing the boundary are not clipped abruptly. At 1 kHz that is 500 extra samples per side, which is harmless for continuity but adds to the already-full scan.

**A better shape.** Use `np.searchsorted` on the monotonic time array to find the two index bounds, slice only the visible range, and handle the ring's two segments separately. That reduces the per-refresh work from 600k samples to about 10k. Enable pyqtgraph's `setDownsampling(auto=True, mode='peak')` and `setClipToView(True)` for the zoomed-out case. Neither is currently enabled.

**Why it is easy to miss.** The app is perfectly smooth for the first few minutes. The cliff appears only after the 600 s buffer fills, and it grows with the number of checked curves and the zoom level. A short demo never sees it.

### 4.12 CSV export

`save_data()` has three preconditions:

1. `auto_scroll` must be false. If it is true, a warning says “Pause the graph before exporting.”
2. `tick` must be greater than zero. If not, an information box says “Nothing to export.”
3. The user must choose a path in a non-native Qt file dialog.

The pause requirement is a UX convention, not a correctness requirement. Both `save_data` and `update_buffers` run on the GUI thread, so the arrays cannot be modified while `savetxt` is running. Pausing prevents the view from moving and makes the export feel deliberate, but it does not freeze the buffer.

The export path:

- The default name is `telemetry.csv`; the filter is CSV.
- If the user omits the extension, `.csv` is appended.
- If `tick < MAX_SAMPLES`, it uses `time_data[:ptr]` and `y_data[:, :ptr]`.
- Otherwise it concatenates the two ring segments in chronological order.
- It builds `np.vstack((x - x[0], y)).T`, so the first exported timestamp is always 0.
- The header is `Time_s,Theta,Alpha,T_dot,A_dot,Torque,Cmd_V`.
- `np.savetxt` uses `fmt="%.6f"` and `comments=''`, so there is no `#` prefix.

The resulting file has seven columns:

| Column | Content | Unit |
|---:|---|---|
| 1 | Time, rebased to the first exported sample | s |
| 2 | Arm angle | rad or deg, depending on the toggle |
| 3 | Pendulum angle | rad or deg, depending on the toggle |
| 4 | Arm velocity | rad/s or deg/s |
| 5 | Pendulum velocity | rad/s or deg/s |
| 6 | Motor torque | N·m |
| 7 | Effective voltage | V |

**Size and time.** Six hundred thousand rows at roughly 70 bytes per row is about 42 MB. `np.savetxt` is a Python-level writer; depending on the machine and disk, a full buffer can take several seconds to tens of seconds. The GUI thread blocks for the whole write, so the window appears frozen and the 1 kHz signal events queue up. The `%.6f` format is a deliberate size/speed compromise over NumPy's default `%.18e`; the comment says it is about 2.5× smaller, which is plausible.

**What is actually exported.**

- The **entire buffered history**, not the visible 10 s window. The current x range is ignored.
- All six channels, including channels whose checkboxes are unchecked.
- The stored units, which may be mixed if the unit button was toggled during the run.
- No sample rate, model name, date, build identifier, or unit metadata. The header is only the column names.

If you need a specific interval, the practical options are to clear the buffer first, pause promptly after the event of interest, or post-process the CSV by time. There is no “export visible range” command.

**Errors.** `OSError` is caught and shown in a critical dialog. Other exceptions from `savetxt` are not caught. A successful write shows an information dialog with the path. The non-native file dialog is intentional: the comment explains that the native GTK/portal chooser can block the GUI thread indefinitely on some Linux desktops, making the window look frozen. `DontUseNativeDialog` avoids that code path.

**A subtlety about pausing.** Because acquisition continues while paused, “pause, wait, export” exports data from after the pause as well. If you want the buffer to stop at the pause instant, you would need to stop the worker or clear the buffer after the event; neither is a UI action.

### 4.13 Clear Buffer

`clear_buffer()` does the following:

```python
self.time_data.fill(0)
self.y_data.fill(0)
self.ptr = 0
self.tick = 0
self.last_t = 0.0
self.plot.setXRange(-VIEW_SEC, 0, padding=0)
```

It does **not** reset:

- `pkts_since_last_update`
- `last_load_check`
- `current_hz`
- the curves themselves
- the stats label

Two visible consequences:

1. The rate display can be stale for up to one second, because the next rate window may have started before the clear.
2. If the stream has stopped, the old curves remain on screen. `refresh_plot` updates the stats, then returns early at `if self.tick == 0: return` **before** clearing or updating any curve. With no new samples, `tick` stays zero, so the old traces persist indefinitely even though the arrays are zeroed. If the stream is live, the next sample makes `tick = 1` and the next refresh redraws within 20 ms, so the stale image is a brief flicker.

The fix is one line in `clear_buffer` — clear each curve — or move the `tick == 0` check after the curve clear. The current behaviour is a genuine edge-case bug, most visible when debugging a stopped simulator.

### 4.14 Threading and shutdown

The worker is a `QObject` moved to a `QThread`:

```python
self.worker_thread = QtCore.QThread()
self.worker = SerialWorker(port)
self.worker.moveToThread(self.worker_thread)
self.worker.data_signal.connect(self.update_buffers)
self.worker_thread.started.connect(self.worker.run)
self.worker_thread.start()
```

This is the standard “worker object” pattern, but with a non-standard lifetime:

- `run()` is an infinite loop. Once the thread starts, it never returns, so the QThread's event loop never processes events. `quit()` would post a quit event that is never handled.
- `self.running` is set to `True` in `__init__` and never set to `False`. There is no `stop()` method, no `closeEvent`, and no `aboutToQuit` connection.
- On window close, `app.exec()` returns, `sys.exit` runs, and the process tears down. The QThread may still be running. Depending on the Qt/PySide version, this can produce “QThread: Destroyed while thread is still running” and, in some builds, an abort. At best it is an unclean exit; at worst it can crash on close.
- The signal is emitted from the worker thread and connected to a slot on the GUI-thread window. Qt uses a queued connection automatically. Each emission posts an event; the GUI thread drains them. If the GUI is blocked (large CSV write, heavy replot), the events accumulate. There is no drop-oldest policy and no bounded queue.
- The ring buffer itself is only touched on the GUI thread: `update_buffers`, `refresh_plot`, `clear_buffer`, and `save_data` all run there. That part is race-free. The only cross-thread object is the emitted array, which the worker does not mutate after emission.

A clean design would add a `stop()` that sets `running = False`, close the serial port, call `worker_thread.quit()` and `wait()`, and invoke it from `closeEvent`. None of that is present.

### 4.15 Failure modes

| Symptom | Likely cause | What is actually happening |
|---|---|---|
| Rate stays 0 Hz | No data, wrong bridge, simulator stopped | The worker is connected but `in_waiting` is always zero |
| Rate below 1000 Hz | CPU load, GUI stalls, PTY drops | Lines are being lost or the producer is slow; the x-axis hides it |
| Plot freezes but rate is normal | GUI thread blocked | A large refresh or modal dialog is delaying `update_buffers` |
| Curves jump by ~57× | Units toggled mid-run | The buffer contains both radians and degrees |
| Export takes a long time | 600k-row `savetxt` on the GUI thread | The window is blocked; events queue |
| Export contains unexpected data | Pause does not stop acquisition | The whole buffer, including post-pause samples, is written |
| Clear Buffer leaves old traces | Stream stopped; `tick == 0` early return | The curves are not cleared |
| Crash/warning on close | QThread destroyed while running | No shutdown path for the worker |
| Zoomed-out plot lags | 600k points per curve, no downsampling | Pyqtgraph is rendering the full history |
| Legend obscures data | Default top-left placement | It overlays the upper-left of the plot |

---

## 5. Cross-file and operational behaviour

### 5.1 Same stream, different decoders

| Property | Animation | Telemetry |
|---|---|---|
| PTY | `sim_3d` | `sim_graph` |
| Read style | `readline`, 50 ms timeout | `read(in_waiting)`, 1 ms timeout |
| Partial lines | Dropped if the timeout hits | Buffered until the next chunk |
| Fields required | 2 | 6 |
| Extra fields | Ignored | Ignored after the first 6 |
| Output | Two globals | One float64 array per line |
| Backlog policy | Flush input at >500 B | No flush; ordered stream |
| Time | None | Synthetic `tick × 0.001` |
| Rate | 60 fps render | 50 Hz plot |

The animation's flush policy is intentionally lossy; the telemetry's is intentionally complete. That is the main reason the two programs should not be merged into one reader with one policy.

### 5.2 Startup sequence

`run_sim.py` does the following, in order:

1. Build the model (`make` or `make -f Makefile_HIL`).
2. For HIL with flashing, check `st-flash`, probe the target, and flash `MDCS_HIL.bin`.
3. Check whether `sim_3d`, `sim_3d_in`, `sim_graph`, and `sim_graph_in` all exist. If not, kill stale socat processes, remove the paths, and start two socat bridges.
4. Start `furuta_sim` or `furuta_sim_hil`.
5. Start `python3 visualiser/furuta_animation.py` and `python3 visualiser/furuta_telemetry.py` with the model directory as cwd.
6. Wait for the simulator process; on Ctrl+C, terminate all children and `pkill -9 socat`.

The visualisers do not depend on cwd for their config, because the bootstrap uses `__file__`. They do depend on the four PTY paths existing before they start, or on their retry loops.

### 5.3 Rates and latency

| Stage | Nominal rate | Period | Notes |
|---|---:|---:|---|
| Plant physics | 20 kHz | 50 µs | Fixed-step RK4 |
| Control and telemetry write | 1 kHz | 1 ms | One line per control boundary |
| PTY transport | ~50 kB/s | — | No baud limit |
| Animation read | ~1 kHz | 1 ms | `readline` |
| Animation render | 60 Hz | 16.7 ms | Sample-and-hold |
| Telemetry poll | 10 kHz | 0.1 ms | `time.sleep(0.0001)` |
| Telemetry ingest | ~1 kHz | 1 ms | One signal per line |
| Telemetry plot | 50 Hz | 20 ms | QTimer |

End-to-end latency is dominated by the display cadence, not the serial read: roughly one sample interval plus one frame or timer period, so about 17 ms for the animation and 21 ms for the plot, plus OS scheduling. Neither program measures or displays latency.

The telemetry's `Serial Rate` is the only rate measurement. It is computed once per second from the number of received packets, so it reports the **received** rate, not the produced rate. A drop shows up as a lower number; the x-axis does not.

### 5.4 The visualisers do not influence the controller

They are separate processes reading PTYs. The simulator's writes are non-blocking and ignore errors, so a slow visualiser cannot block the control loop. It can, however, compete for CPU. A full CSV export or a zoomed-out 600k-point replot can load the machine enough to make the simulator's 20 kHz loop jitter; the simulator's own jitter alert is the place to look for that.

### 5.5 Terminal keys versus window keys

| Key | Simulator terminal | Animation window | Telemetry window |
|---|---|---|---|
| `S` | Enable compensator | — | — |
| `T` | Disable compensator | Toggle rad/deg | — |
| `Q` | Quit simulator | — | — |

The same `T` has two meanings. Focus decides which program receives it. If you press `T` while the terminal is focused, you disable the controller; if the pygame window is focused, you change units. This is a genuine operational hazard during a demo.

### 5.6 What is not shown anywhere

The visualisers are plant viewers, not controller scopes. They do not display:

- Encoder counts or decoded angles.
- The noise injected into the encoder path.
- Z-pulse detections or snaps.
- The compensator's internal state, setpoint, or mode.
- PWM duty and direction separately (only the post-dead-zone voltage).
- HIL link status, round-trip time, or checksum errors.
- Timing jitter or missed control deadlines.
- Dropped telemetry lines or the true arrival rate history.
- Multi-turn arm angle; the displayed value wraps at $\pm\pi$.
- Simulation time versus wall time.

This is the same caveat as the simulator document: the clean plotted angle is the plant, and the controller may be seeing something much noisier. To see the controller's view, you would need to log the decoded counts and the raw finite-difference velocities separately.

### 5.7 Two threading models, side by side

The two programs solve the same problem — move bytes from a PTY to a display without blocking the display — with different concurrency primitives. The difference follows from the toolkit, not from style.

| Property | Animation | Telemetry |
|---|---|---|
| Worker | `threading.Thread(target=serial_worker, daemon=True)` | `QThread` plus a `SerialWorker(QObject)` moved onto it |
| Created at | `main()`, line 150 | `TelemetryDash.__init__`, lines 101–106 |
| Loop | `while True` in `serial_worker` | `while self.running` in `SerialWorker.run` |
| Handoff | two module globals, `theta_arm` and `theta_pend` | `Signal(np.ndarray)`, one emission per line |
| Delivery | the render loop reads the globals once per frame | Qt queues the signal; `update_buffers` runs on the GUI thread |
| Locking | none; each float store is atomic under the GIL, the pair is not | none; the array is not mutated after emission |
| UI access | only the render loop touches the window; the worker never does | only the GUI thread touches widgets or arrays |
| Reconnect | `pygame.time.wait(2000)`, then reopen | `time.sleep(1.0)`, then reopen |
| Stop | daemon thread killed at process exit | no stop path; `running` stays true and the QThread is destroyed while running |
| Typical failure | stale angles, or `PORT NOT OPEN` | queued samples accumulate if the GUI blocks; warning or crash on close |

The animation can use a plain Python thread because it has no Qt event loop and no widgets with thread affinity. The render loop is the only code that touches the window, and the worker only writes two floats. The telemetry cannot do the same, because Qt widgets are not thread-safe: a worker that called `setData` or touched a checkbox from its own thread would corrupt the GUI. `Signal` plus a queued connection is Qt's supported way to move the data onto the GUI thread.

Conversely, the telemetry could use `threading.Thread` for the serial read, but it would still need a thread-safe handoff to the GUI. The signal is that handoff. The animation could use `QThread`, but it would gain nothing: there is no Qt object to protect and no event loop to feed.

Both workers are infinite loops and neither is joined. The difference is what happens at shutdown: the daemon dies with the process, while the QThread is destroyed while still running.

---

## 6. Cross-model comparison

The other MDCS models copy this pair of programs with different channel counts and scene geometry.

| Model | Animation | Telemetry channels | Labels | Plots | Degree conversion |
|---|---|---:|---|---|---:|
| Furuta | `furuta_animation.py` (209 lines) | 6 | Theta, Alpha, T_dot, A_dot, Torque, Cmd_V | 1 | channels 0–3 |
| Pendulum | `motor_and_pendulum_animation.py` (205 lines) | 4 | Theta, Theta_Dot, V_effective, Torque_Motor | 1 | channels 0–1 |
| Flywheel | `motor_and_flywheel_animation.py` (280 lines) | 4 | Flywheel Angle, Flywheel Velocity, V_effective, Torque_Motor | 1 | channels 0–1 |
| Furnace | `furnace_animation.py` (384 lines) | 6 | T1 (°C), T2 (°C), u1 (PWM), u2 (PWM), Q12 (W), Tamb (°C) | 3 | none |

Common skeleton:

- Same config bootstrap and `mdcs_config` import; no visualiser in the tree contains a PTY path literal, so all four models resolve their port through the generated config.
- Same `serial.Serial(..., 115200, ...)` despite the PTY.
- Same 600 s ring, 10 s view, 50 Hz refresh, `tick × 0.001` time.
- Same CSV export with `%.6f`.
- Same `use_degrees`-at-arrival pattern (except the furnace, which has no angles).
- Same missing shutdown path.

Differences worth noting:

- **The furnace uses three plots**, one each for temperature, PWM, and heat flow. That is the correct way to handle mixed units; the Furuta's six channels on one axis force the user to hide most of them.
- **The furnace labels include units**, e.g. `T1 (°C)`, which the Furuta labels do not.
- **The flywheel HUD shows both angle and velocity**, while the Furuta HUD shows only the two angles.
- **The flywheel animation is longer** because the wheel geometry and the extra HUD channel need more code. The Furuta is the simplest complete example.
- **The pendulum is the closest relative**: one encoder channel, one motor, one angle. Its animation is the Furuta with the arm removed.

If you understand the Furuta pair, the others are variations on the same data path. The main thing to check in a new model is the channel order and the number of fields; the parser takes the first `CHANNELS` values, so a changed order silently mislabels the plot.

---

## 7. Troubleshooting guide

| Symptom | Check first | Then |
|---|---|---|
| `PORT NOT OPEN` | Is socat running? Does the `MDCS_PTY_SIM_3D` link from `mdcs_config.py` exist? | Start `./scripts/socat_bridges.sh` and keep the terminal open |
| `CONNECTED` but frozen | Is the simulator running? Did you press `S`? | Check the simulator terminal for errors |
| No data in either app | Do all four PTY paths exist? | The simulator writes only if both `*_in` fds are valid |
| Rate below 1000 Hz | CPU load, other visualisers, large history | Close background apps; reduce `HISTORY_SEC` |
| Animation choppy | 60 fps cap not met, software rendering | Close the telemetry app; reduce the window size |
| Telemetry lag after 10 min | Full-ring copy at 50 Hz | Pause, export, clear; or reduce history |
| Zoomed-out plot lags | 600k points per curve, no downsampling | Keep the 10 s live view; avoid full-history zoom |
| Export takes forever | `savetxt` on 600k rows, GUI thread | Pause early, clear the buffer, export smaller spans |
| Units jump by 57× | Toggled units mid-run | Clear the buffer, choose units, then record |
| Clear leaves old traces | Stream stopped, `tick == 0` | Restart the stream or close/reopen the app |
| Crash on close | QThread still running | Close the terminal / kill the process; a clean stop is not implemented |
| Two animations fight | Same PTY opened twice | Run one instance of each visualiser only |

**Performance tips that require no code change:**

- Keep the live 10 s view rather than zooming out to 600 s.
- Leave the two velocities and `Cmd_V` unchecked unless needed.
- Clear the buffer before a long recording if you do not need the earlier data.
- Export before the buffer is full, or accept the larger wait.
- Do not run a large CSV export while demonstrating the controller; the CPU load can cause simulator jitter.

---

## 8. Suggested improvements, in priority order

### High value

1. **Store SI units in the buffer and convert at display/export time.** This eliminates the mixed-unit jump and makes the CSV self-consistent. It is a small change in `update_buffers`, `refresh_plot`, and `save_data`.
2. **Add a clean shutdown path.** Set `worker.running = False`, close the serial port, call `worker_thread.quit()` and `wait()` from `closeEvent` or `aboutToQuit`. This avoids the QThread destruction warning/crash.
3. **Use the measured rate or arrival timestamps for the x-axis.** At minimum, document that the axis assumes 1 kHz. At best, record `time.monotonic()` per sample and use it for plotting and CSV.
4. **Slice the ring instead of copying it.** Use `np.searchsorted` on the time array and handle the two ring segments separately. This removes the 1.8 GB/s full-buffer copy.
5. **Clear the curves in `clear_buffer`.** One line fixes the stale-trace edge case.

### Medium value

6. **Add a staleness indicator.** “CONNECTED” should mean “data received recently”, not “the port opened”. Track the last valid line time and show a warning after, say, 100 ms.
7. **Put units in the CSV header and add metadata.** `Theta_rad`, `Alpha_rad`, `T_dot_rad_s`, `A_dot_rad_s`, `Torque_Nm`, `Cmd_V`, plus a comment row with the sample rate and model name.
8. **Offer “export visible range” as well as “export all”.** The current behaviour is ambiguous.
9. **Clamp the animation zoom and add a view-reset key.** Prevent the camera from entering the model or flipping through the near plane.
10. **Reuse the GLU quadric and the font.** Create them once and delete the quadric at exit.
11. **Enable pyqtgraph downsampling and clip-to-view.** This makes full-history zoom usable.
12. **Snapshot the two animation angles as a tuple.** Avoid the torn-pair race.

### Low value / cleanup

13. Rename `Alpha` to `Theta2`, `T_dot` to `Theta1_dot`, and `A_dot` to `Theta2_dot`; rename `Cmd_V` to `V_eff`.
14. Replace `pygame.image.tostring` with `tobytes`.
15. Replace star imports with explicit names.
16. Add a finite-value check in both parsers.
17. Add a progress dialog or background thread for CSV export.
18. Remove the copied “1 kHz compensator / 20 kHz simulation” docstring from both visualisers.

---

## 9. Questions worth confirming

1. **Arm sign.** Is `-theta_arm` intentional? If the plant's positive arm angle is counter-clockwise from above, the render is mirrored while the pendulum is not.
2. **Pause semantics.** Should PAUSED freeze acquisition, or only the view? Today it only stops auto-scroll; the buffer keeps filling.
3. **Export scope.** Should Export CSV write the whole buffer or only the visible window? Today it writes everything.
4. **Time base.** Is the synthetic `tick × 0.001` acceptable for the intended use, or should the CSV carry arrival timestamps?
5. **Naming.** Are `Alpha`, `T_dot`, `A_dot`, and `Cmd_V` intentional, or leftovers from an earlier channel layout?
6. **Visual scale.** Is the 10× schematic scale intentional? The arm bar is drawn centred on the tower, and the pendulum is at half the bar length.
7. **Unit toggle.** Should toggling units convert the existing buffer, or is a clear-and-restart acceptable?
8. **Shutdown.** Is a clean worker stop desired, or is process exit sufficient for this tool?

---

## Appendix A — Symbols and units

| Symbol | Meaning | Unit |
|---|---|---|
| $\theta_1$ | Arm angle | rad |
| $\theta_2$ | Pendulum angle, 0 = down, $\pi$ = up | rad |
| $\dot{\theta}_1$ | Arm angular velocity | rad/s |
| $\dot{\theta}_2$ | Pendulum angular velocity | rad/s |
| $\tau$ | Motor torque | N·m |
| $V_{\mathrm{eff}}$ | Effective voltage after the dead zone | V |
| $f_s$ | Nominal sample rate | 1 kHz |
| $N$ | Ring-buffer length | 600,000 samples |
| $t_k$ | Synthetic time of sample $k$ | s |

## Appendix B — Numerical reference

| Quantity | Value |
|---|---:|
| Animation window | 1200 × 800 |
| Animation frame cap | 60 fps |
| Animation HUD bar | 100 px |
| HUD font | 22 px |
| Camera field of view | 45° |
| Camera near / far | 0.1 / 100 |
| Initial pitch / yaw / zoom | 20° / 45° / −18 |
| Grid extent | ±15, spacing 1 |
| Visual riser / arm half-length / pendulum | 2.0 / 2.0 / 2.3 |
| Plant riser / arm / pendulum | 0.2 / 0.4 / 0.2 m |
| Telemetry window | 1200 × 750 |
| Channels | 6 |
| Buffer | 600 s, 600,000 samples |
| Visible window | 10 s |
| Refresh | 50 Hz (20 ms) |
| Time tick | 1 ms nominal |
| `time_data` | 4.8 MB |
| `y_data` | 28.8 MB |
| Persistent buffers | 33.6 MB |
| Full-buffer refresh copy | ~36 MB per 20 ms |
| Full-buffer copy bandwidth | ~1.8 GB/s at 50 Hz |
| CSV rows | up to 600,000 |
| CSV columns | 7 |
| CSV approximate size | ~42 MB |
| Radian-to-degree factor | 57.2958 |
| Line length | ~50 B |
| Stream rate | ~50 kB/s |
| 115200 8N1 capacity | 11.52 kB/s |
| Stream-to-UART ratio | ~4.3× |
| 500 B animation flush | ~10 lines, ~10 ms |

## Appendix C — Line reference index

### `furuta_animation.py`

| Lines | Item |
|---|---|
| 1–17 | Header and docstring |
| 19–25 | Imports |
| 27–37 | Config bootstrap |
| 39–44 | Geometry constants |
| 46–49 | Globals |
| 51–75 | `serial_worker` |
| 57 | Serial open, 50 ms timeout |
| 60–61 | 500-byte flush |
| 63–72 | Line parse and two globals |
| 73–75 | Reconnect with 2 s wait |
| 77–85 | `draw_cyl` |
| 87–97 | `draw_motor_base` |
| 99–135 | `draw_ui_overlay` |
| 117 | Font creation |
| 125–126 | HUD strings |
| 129–133 | `glWindowPos2d` / `glDrawPixels` |
| 137–209 | `main` |
| 146 | Initial camera |
| 150 | Serial thread start |
| 153–168 | Event handling |
| 172 | Perspective |
| 174 | Model-view |
| 177–181 | Grid |
| 183 | Base |
| 186–200 | Assembly |
| 202–206 | HUD, flip, 60 fps cap |

### `furuta_telemetry.py`

| Lines | Item |
|---|---|
| 1–17 | Header and docstring |
| 19–25 | Imports |
| 27–36 | Config bootstrap |
| 38–43 | Configuration constants |
| 45–74 | `SerialWorker` |
| 56 | Serial open, 1 ms timeout |
| 60–70 | Read, buffer, parse, emit |
| 72 | 0.1 ms poll sleep |
| 73–74 | Reconnect with 1 s wait |
| 76–110 | `__init__` |
| 82–90 | Arrays and counters |
| 96–97 | Labels and colours |
| 101–106 | Worker thread setup |
| 108–110 | 20 ms QTimer |
| 112–172 | `init_ui` |
| 121–139 | Plot, crosshair, curves |
| 141–169 | Controls |
| 172 | SignalProxy |
| 174–176 | `toggle_units` |
| 178–187 | `toggle_live_mode` |
| 189–195 | `clear_buffer` |
| 197–212 | `update_buffers` |
| 199 | Synthetic time |
| 203–208 | Unit conversion at arrival |
| 210–212 | Ring advance |
| 214–222 | `mouse_moved` |
| 224–255 | `refresh_plot` |
| 227–232 | Rate and fill statistics |
| 236–237 | Live x range |
| 242–246 | Ring unwrap |
| 248–253 | Mask and curve update |
| 257–290 | `save_data` |
| 267–269 | Non-native dialog |
| 275–279 | Selection and unwrap |
| 280–286 | Rebase, header, `savetxt` |
| 292–296 | `main` |

## Appendix D — Stream grammar and parser behaviour

The producer's format:

```
<theta1 TAB theta2 TAB theta1_dot TAB theta2_dot TAB torque TAB command_voltage> LF
```

A compact regular expression for a well-formed line:

```
^<[-+0-9.eE]+([ \t]+[-+0-9.eE]+){5}>
```

The pattern is anchored at both ends; the trailing anchor is omitted here only to keep the example readable.

The animation's parser, in effect:

```
read a line
strip whitespace
if it contains '<' and '>':
    take the substring between the first '<' and the first '>'
    split on whitespace
    if at least 2 tokens:
        arm = float(token[0])
        pendulum = float(token[1])
```

The telemetry's parser, in effect:

```
append bytes to a string buffer
while the buffer contains a newline:
    take the first line
    strip whitespace
    if it starts with '<' and ends with '>':
        split the interior on whitespace
        convert every token to float
        if at least 6 values:
            emit the first 6
```

Neither parser checks the number of fields against a schema, verifies finite values, or validates a checksum. The framing is the angle brackets and the newline; the payload is trusted.

## Appendix E — Porting checklist for another model

1. Confirm the model's telemetry field order and count. The parser takes the first `CHANNELS` values; a changed order silently mislabels the plot.
2. Set `CHANNELS` and the labels/colours. Keep the labels and units honest.
3. Decide which channels are angles or angular velocities and belong in the degree toggle. The current rule is “first N channels”; verify it.
4. Update the HUD field indices. The animation uses only fields 0 and 1; a model with a different order needs a different mapping.
5. Update the scene geometry. Do not confuse display units with plant parameters.
6. Check the sign conventions. Render a known positive motion and compare.
7. Check the PTY path name (`MDCS_PTY_SIM_3D` versus a model-specific one).
8. Check the number of plots. If the channels have incompatible units, split the axes as the furnace does.
9. Run long enough to fill the ring, then check the refresh cost.
10. Test the unit toggle mid-run, the pause/export path, and closing the window.

## Appendix F — Reading guide

If you have never used pygame or Qt:

- §3.2 (pygame primer), §3.3 (animation flow), §4.2 (Qt/pyqtgraph primer), §4.3 (telemetry flow).

If you only need to operate the tools:

- §1.3 (both bridges), §2.2 (paths), §3.14 and §4.15 (failure modes), §7 (troubleshooting).

If you need to modify the animation:

- §3.5–§3.7 (geometry and signs), §3.8 (serial thread), §3.10 (camera), §3.13 (resources).

If you need to modify the telemetry:

- §4.5 (channels and memory), §4.6 (worker), §4.7 (time base), §4.9 (units), §4.11 (performance), §4.12 (export), §4.14 (threading).

If you need to compare the two threading models:

- §5.7 (worker, handoff, shutdown, and why the toolkits force different designs).

If you need to port to another model:

- §6 (comparison), Appendix E (checklist).

---

*End of document.*







