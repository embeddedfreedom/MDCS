# MDCS Simulator Reverse-Engineering Notes

## `furuta_sim.c` as the reference implementation — with generic notes for the pendulum, flywheel, and furnace models

| Item | Value |
|---|---|
| Source examined | `models/rotary_inverted_pendulum/simulator/furuta_sim.c` |
| Reference model | Furuta / rotary inverted pendulum |
| Also covered | `pendulum_sim.c`, `flywheel_sim.c`, `furnace_sim.c` at the architectural level |
| Document type | MarkText-ready Markdown |
| Math delimiters | Single `$` only, as requested — no double-`$` blocks |
| Repository changes | Documentation only. No source files were modified. |

> **Family note — the remaining simulators follow the same logic.** The Furuta simulator is the reference implementation for the whole MDCS family. `pendulum_sim.c`, `flywheel_sim.c`, and `furnace_sim.c` reuse the same skeleton: a fixed-step 20 kHz plant, sensor generation, a divide-by-20 1 kHz control boundary, an absolute-deadline sleep, 1 kHz telemetry, and an optional HIL transport. Only the plant equations, the encoder codec, the number of outputs, and the noise defaults change. §10 maps the model-by-model differences, and the same reading order works for every simulator.
>
> **Companion document.** `furuta_visualiser.md` covers the two Python visualisers that consume this telemetry; they follow the same “one reference implementation, model-specific variations” pattern on the display side.

---

## 1. At a glance

The simulator is a **fixed-step digital twin with a soft-real-time scheduler**. The plant owns simulated time. The controller is a periodic consumer of encoder edges, not a real-time task with its own clock.

| Property | Furuta implementation |
|---|---|
| Plant | 2-DOF Furuta pendulum, Lagrangian rigid-body model |
| Physics rate | 20 kHz, fixed $h = 50\,\mu s$ |
| Integrator | Classical fourth-order Runge–Kutta |
| Control rate | 1 kHz, exactly every 20 physics steps |
| Actuator | Normalised PWM magnitude plus direction, mean-value voltage model |
| Motor nonlinearities | Dead zone, back-EMF, optional coasting at zero command |
| Sensors | Two 4096-count quadrature encoders, Gray-state edge stream |
| Index | Z pulse at $0^\circ$ (down), used to snap accumulated count drift |
| Noise channels | PWM vibration, sensor jitter, missing pulses, encoder spikes |
| Noise defaults | PWM off; jitter, missing pulses, spikes on |
| Telemetry | 1 kHz ASCII, six values, true plant state |
| Timing | `CLOCK_MONOTONIC` absolute deadlines, ±5 % jitter alert |
| HIL | Same host plant and sensors; control law moved to STM32F411 |

### 1.1 Signal flow

```
                         compile-time noise switches
                                    |
                                    v
 pwm, dir ---> motor model ---> RK4 plant ---> theta1, theta2, omega1, omega2
                  ^                 |                       |
                  |                 |                       +----> 1 kHz telemetry
                  |                 v
                  |          encoder generation (20 kHz)
                  |                 |
                  |                 v
                  |        Gray-state queue (EncoderBus)
                  |                 |
                  |                 v
                  |          decoder (1 kHz) ---> Z-pulse snap
                  |                 |
                  |                 v
                  +---------- compensator (1 kHz) <--- noisy, quantised angles
```

The important split is:

- **20 kHz:** physics, encoder edge generation, noise injection, Z detection.
- **1 kHz:** decode the edge queue, Z correction, control law, telemetry, bus reset.

---

## 2. Source map and build variants

### 2.1 Source map

| Lines | Role |
|---|---|
| 1–16 | GPLv3 licence header |
| 18–29 | Includes: time, stdio, POSIX I/O, math, encoder codec, model types, compensator, keypress, central path config |
| 31–59 | `HIL_BUILD` serial port setup: raw 921600 baud, non-blocking, retry loop |
| 61 | Local `PI` definition |
| 63–72 | Noise toggles and noise parameters |
| 75–78 | `normalize_angle()` |
| 80–87 | `phase_to_gray[]`: phase index to Gray code |
| 89–90 | Global `runloop` flag |
| 92–177 | `compute_derivatives()`: motor model, inertia, mass matrix, RHS, Cramer solve |
| 181–201 | `rk4_step()`: four derivative evaluations, state update, angle normalisation |
| 204–206 | Global `EncoderBus bus` |
| 209–415 | `main()`: initialisation, super-loop, timing, keys, telemetry |
| 213–216 | Furuta parameter set |
| 218 | Initial state: all zero, pendulum down |
| 220–231 | Encoder initialisation and cumulative-angle setup |
| 233–241 | Physics step, PTY open, HIL serial open |
| 242–249 | Loop counters, direction, PWM, bus reset |
| 251–256 | Absolute timing setup |
| 258–282 | `S` / `T` / `Q` key handling |
| 284–289 | Advance the absolute deadline |
| 291–316 | 20 kHz physics step |
| 318–353 | Encoder generation, jitter, missing pulses, spikes |
| 354–366 | Z-pulse detection |
| 368–409 | 1 kHz timing check, compensator, telemetry, bus reset |
| 411–412 | Absolute sleep |

### 2.2 SIL and HIL

**SIL build**

- `Makefile` compiles `furuta_sim.c`, `compensator.c`, `encoder_decoder_logic.c`, `get_keypress.c`.
- The compensator is linked into the same process and called directly.
- Output: `build/furuta/furuta_sim`.

**HIL build**

- `Makefile_HIL` compiles the same simulator with `-DHIL_BUILD`, but replaces `compensator.c` with `compensator_hil.c`.
- It also builds the shared STM32F411 firmware with the model-specific MCU law `compensator_STM32F411.c`.
- The host still simulates the plant, the encoder, the noise, and the Z pulse.
- Only the control law moves to the MCU. Sensor angles are sent over USB CDC; the signed motor voltage comes back.
- Output: `build/furuta/furuta_sim_hil` plus `MDCS_HIL.out`, `MDCS_HIL.bin`, and `output.map`.

This is the central HIL idea: **the plant stays simulated; the controller becomes real firmware.**

### 2.3 Dependencies

| Module | Role |
|---|---|
| `furuta_types.h` | `FurutaState`, `FurutaParams`, `PI` |
| `encoder_decoder_logic.{c,h}` | `Encoder` / `Decoder`, plus `Encoder20` / `Decoder20` |
| `compensator.h` | `EncoderBus`, `EKF` placeholder, `run_compensator_cycle()` |
| `get_keypress.{c,h}` | Non-blocking single-character read |
| `mdcs_config.h` | PTY paths and HIL port, generated from the central config |

---

## 3. Program flow: start to finish

The simulator is one process and one thread. There is no worker thread, no timer thread, and no callback: `main()` initialises the model on the stack, enters an infinite super-loop, and leaves only when the user presses `Q`. The only concurrency is outside the process: socat, the Python visualisers, and, in HIL, the MCU.

### 3.1 Before the loop

Startup is a fixed sequence, all on the stack:

| # | Statement (line) | What it creates |
|---|---|---|
| 1 | `main()` entry (209) | `key`, `runloop = false` |
| 2 | `FurutaParams p = {...}` (213–216) | The plant parameter set: masses, lengths, friction, motor constants |
| 3 | `FurutaState s = {0}` (218) | The state at $t = 0$: pendulum down, arm at zero, all velocities zero |
| 4 | `encoder_init(&e_arm)`, `encoder_init(&e_pend)` (220–222) | The two encoder phase/accumulator objects |
| 5 | `start_t1`, `start_t2`, `cum_t1`, `cum_t2`, `prev_angle` (224–231) | The cumulative-angle baseline in degrees |
| 6 | `float dt = 0.00005f` (233) | The 20 kHz physics step |
| 7 | `open(MDCS_PTY_SIM_3D_IN, ...)`, `open(MDCS_PTY_SIM_GRAPH_IN, ...)` (235–236) | Two non-blocking telemetry descriptors |
| 8 | `hil_serial_open()` (237–241, HIL only) | The USB CDC link; aborts `main` on failure |
| 9 | `i`, `dir`, `pwm` (242–244) | Loop counters and the initial actuator command |
| 10 | `bus.n_arm = 0`, `bus.n_pend = 0`, `bus.z_arm = false`, `bus.z_pend = false` (246–249) | An empty encoder bus |
| 11 | `clock_gettime(CLOCK_MONOTONIC, &next_step)` (251–255) | The absolute-deadline baseline |
| 12 | `while (1)` (258) | The super-loop |

Notes:

- **There is no model object graph.** The “model” is `FurutaParams p`, `FurutaState s`, and two `Encoder` structs. There is no heap allocation, no registration step, and no factory.
- **The compensator starts disabled.** `runloop = false` is the first assignment. The plant still integrates, but `pwm` stays 0 until `S`. This is why the pendulum hangs still at startup even though the physics loop is already running.
- **The initial state is all zeros.** `theta1 = theta2 = 0` means the arm is at its reference and the pendulum hangs down. `cum_t1`, `cum_t2`, and both `prev_angle` values are seeded from that state so the first encoder edges are continuous rather than a jump from an uninitialised accumulator.
- **The PTY opens are unchecked.** A missing bridge yields `-1`; §9.1's `if (sim_3d_in >= 0 && sim_graph_in >= 0)` then skips telemetry, but the simulation runs. This is different from the visualisers, which retry their open forever.
- **HIL adds one abort point.** `hil_serial_open()` retries 20 times at 250 ms (about 5 s) and `main` returns 1 if it fails. In SIL, no serial port is opened at startup; the compensator is linked into the same process.
- **Timing is seeded before the first step.** `clock_gettime(CLOCK_MONOTONIC, &next_step)` sets the first absolute deadline, and `last_comp_time` is set to the same instant, so the first jitter measurement covers the first 20 physics steps.

The first control boundary is reached after 20 physics steps, about 1 ms of simulated time. The first telemetry line is written there; the compensator is called at that boundary only if `runloop` has already been enabled with `S`.

### 3.2 One iteration, in execution order

The super-loop is a single thread. A single pass does the following:

1. **Read a key** with `get_keypress()`.
2. **Handle `S`, `T`, or `Q`.**
   - `S` sets `runloop = true`; in HIL it also tries to reopen the serial port if needed.
   - `T` sets `runloop = false`.
   - `Q` prints and breaks out of the loop.
3. **Advance the absolute deadline** by $50\,\mu s$, carrying nanoseconds into seconds.
4. **Build the actuator command** `active_pwm`, optionally adding PWM noise.
5. **Integrate the plant** with one RK4 step of $h = 50\,\mu s$.
6. **Convert the true angle change to a cumulative encoder angle.**
7. **Generate arm encoder edges** from the cumulative arm angle.
8. **Generate pendulum encoder edges** from the cumulative pendulum angle plus jitter.
9. **Drop some pendulum edges** with the missing-pulse probability.
10. **Inject a random pendulum edge** with the encoder-spike probability.
11. **Check the true angles for Z crossings** and latch the bus flags.
12. **Increment the loop counter.**
13. **If the counter reaches 20:**
    - measure the wall-clock interval since the previous control entry;
    - print a jitter alert if outside $[0.95, 1.05]$ ms;
    - call the compensator if `runloop` is true, otherwise force `pwm = 0`;
    - write telemetry to both PTYs;
    - clear the encoder bus, the Z flags, and the counter.
14. **Sleep until the absolute deadline** with `clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, ...)`.

The order matters. The control call happens **after** the twentieth physics step and **before** the sleep to that step's deadline. The encoder bus therefore contains exactly the edges generated during the twenty steps that define the 1 ms control interval, provided the loop is not overloaded.

A subtle but important consequence: the compensator is not scheduled by a timer. It is scheduled by the counter. The 1 kHz rate is a property of the fixed-step simulation, not of the wall clock.

### 3.3 After the loop

`Q` prints `Exiting...` and breaks out of `while (1)`. `main` then returns 0. There is no cleanup: the PTY descriptors are not closed, the encoders are not torn down, and no signal handler runs. The OS closes the descriptors when the process exits. In HIL, the MCU keeps running its own firmware until it is reset or unplugged; the host does not send a stop command.

---

## 4. Plant model

### 4.1 State and conventions

The state is

$x = [\theta_1, \theta_2, \dot{\theta}_1, \dot{\theta}_2]^T$

where:

- $\theta_1$ is the arm angle about the vertical axis.
- $\theta_2$ is the pendulum angle in the arm's rotating vertical plane.
- $\theta_2 = 0$ is the stable down position.
- $\theta_2 = \pi$ is the unstable up position.
- Clockwise motion is negative; counter-clockwise is positive, consistent with the MDCS convention.

The code stores two additional diagnostics in `FurutaState`:

- `command_voltage`: the effective motor voltage after the dead zone.
- `torque`: the motor torque at the final RK4 evaluation.

These two fields are **not integrated**. They are copied from the fourth RK4 stage for telemetry. In other words, the reported voltage and torque correspond to the last intermediate state, not to a fresh evaluation at the final state.

The physical angles are normalised to $[-\pi, \pi]$ after every RK4 step:

$\theta \leftarrow \theta - 2\pi$ while $\theta > \pi$

$\theta \leftarrow \theta + 2\pi$ while $\theta < -\pi$

This is legal because all plant terms use $\sin\theta$ and $\cos\theta$, which are periodic. The multi-turn information is not kept in the plant state; it is reconstructed separately in the encoder's cumulative angle.

The initial state is all zeros: arm at $0^\circ$, pendulum hanging down at $0^\circ$, both velocities zero.

### 4.2 Parameters

| Symbol | Code field | Value | Unit | Meaning |
|---|---|---:|---|---|
| $M_1$ | `M1` | 0.12 | kg | Vertical riser mass |
| $M_2$ | `M2` | 0.15 | kg | Horizontal arm mass |
| $M_3$ | `M3` | 0.05 | kg | Pendulum mass |
| $L_1$ | `L1` | 0.20 | m | Vertical riser length |
| $L_2$ | `L2` | 0.40 | m | Horizontal arm length |
| $L_3$ | `L3` | 0.20 | m | Pendulum length |
| $r_1$ | `r1` | 0.01 | m | Riser radius |
| $r_2$ | `r2` | 0.01 | m | Arm radius |
| $r_3$ | `r3` | 0.01 | m | Pendulum radius |
| $r_s$ | `shaft_radius` | 0.005 | m | Motor shaft radius |
| $m_s$ | `shaft_mass` | 0.06 | kg | Motor shaft mass |
| $b_1$ | `b1` | 0.008 | N·m·s/rad | Arm viscous friction |
| $b_2$ | `b2` | 0.001 | N·m·s/rad | Pendulum viscous friction |
| $g$ | `g` | 9.81 | m/s² | Gravity |
| $k_t$ | `kt` | 0.12 | N·m/A | Motor torque constant |
| $k_b$ | `kb` | 0.12 | V·s/rad | Back-EMF constant |
| $V_{\max}$ | `Vmax` | 12.0 | V | Maximum motor voltage |
| $R$ | `R` | 2.5 | Ω | Motor resistance |
| $d$ | `deadzone` | 0.4 | V | Motor dead zone |
| — | `motor_coast_on_zero` | true | — | Coast instead of electrically brake at zero command |

The values are hard-coded in `main()`. Changing them changes both the plant and, indirectly, how well the fixed gains work.

### 4.3 Actuator: PWM to torque

The compensator returns a **normalised duty magnitude** and a separate **direction**:

- `pwm` ∈ $[0, 1]$
- `dir` ∈ $\{-1, +1\}$

The simulator first reconstructs the requested voltage:

$V_{\mathrm{req}} = \mathrm{pwm} \cdot V_{\max} \cdot \mathrm{dir}$

Then it applies the dead zone:

$V_{\mathrm{eff}} = \begin{cases} V_{\mathrm{req}} - d, & V_{\mathrm{req}} > d \\ V_{\mathrm{req}} + d, & V_{\mathrm{req}} < -d \\ 0, & \lvert V_{\mathrm{req}} \rvert \le d \end{cases}$

This is a **continuous** dead-zone model, not a jump: at the threshold the effective voltage is zero, and it grows from there. It represents the voltage a real motor needs before it produces useful torque.

The motor torque is

$\tau_m = \frac{k_t}{R}\left(V_{\mathrm{eff}} - k_b \dot{\theta}_1\right)$

unless the motor is coasting. The code checks:

`if (fabsf(V_effective) < 0.001f && p->motor_coast_on_zero) tau_motor = 0.0f;`

So:

- With `motor_coast_on_zero = true`, a zero or dead-zone command produces **no electrical damping**. The arm coasts, subject only to viscous friction.
- With `motor_coast_on_zero = false`, a zero command still produces the back-EMF braking term $-(k_t k_b / R)\dot{\theta}_1$.

The default is `true`, which matches a typical H-bridge that floats the motor when the PWM is zero.

Two numerical consequences:

- The motor model is a **mean-value model**. There is no PWM switching, no inductance, no current loop, and no dead time. The 20 kHz plant sees the average voltage.
- The actuator command is updated at 1 kHz, so the plant sees a **zero-order hold** for 20 physics steps. The optional PWM noise is the only thing that changes the command inside that window.

The effective gains are:

- Torque per volt: $k_t / R = 0.048$ N·m/V.
- Back-EMF damping: $k_t k_b / R = 0.00576$ N·m·s/rad.
- Maximum stall torque at 12 V: $0.576$ N·m before the dead zone, about $0.557$ N·m after it.

### 4.4 Inertia and Lagrangian constants

The code computes four rigid-body inertias:

$J_{\mathrm{shaft}} = \frac{1}{2} m_s r_s^2$

$J_{\mathrm{rod1}} = \frac{1}{2} M_1 r_1^2$

$J_{\mathrm{rod2}} = \frac{1}{12} M_2 L_2^2 + \frac{1}{4} M_2 r_2^2$

$J_{3,\mathrm{com}} = \frac{1}{12} M_3 L_3^2 + \frac{1}{4} M_3 r_3^2$

Interpretation as written:

- The shaft and vertical riser are treated as cylinders rotating about their own axes.
- The horizontal arm and pendulum are treated as cylinders rotating about a transverse axis through their centres.
- The pendulum's own inertia about its pivot is then increased by the parallel-axis term.

The four Lagrangian constants are:

$\alpha = J_{\mathrm{shaft}} + J_{\mathrm{rod1}} + J_{\mathrm{rod2}} + M_3\left(\frac{L_2}{2}\right)^2$

$\beta = M_3\left(\frac{L_3}{2}\right)^2$

$\gamma = J_{3,\mathrm{com}} + \beta$

$\delta = M_3\left(\frac{L_2}{2}\right)\left(\frac{L_3}{2}\right)$

With the checked-in values:

| Constant | Value | Meaning |
|---|---:|---|
| $\alpha$ | $4.0105 \times 10^{-3}$ kg·m² | Arm-side inertia including the pendulum mass at radius $L_2/2$ |
| $\beta$ | $5.0 \times 10^{-4}$ kg·m² | Pendulum mass-shift term |
| $\gamma$ | $6.6792 \times 10^{-4}$ kg·m² | Pendulum inertia about its own pivot |
| $\delta$ | $1.0 \times 10^{-3}$ kg·m² | Arm–pendulum cross-coupling |

A modelling caveat: the arm's $1/12$ term is the inertia of a cylinder about a transverse axis **through its centre**. If the physical arm is cantilevered from the shaft rather than centred on it, a parallel-axis correction would be needed. The code is the source of truth for this simulation; the comment "horizontal arm" alone does not settle the geometry.

### 4.5 Mass matrix and right-hand side

The mass matrix is

$A(\theta_2) = \begin{bmatrix} a_{11} & a_{12} \\ a_{12} & a_{22} \end{bmatrix}$

with

$a_{11} = \alpha + \beta \sin^2\theta_2$

$a_{12} = \delta \cos\theta_2$

$a_{22} = \gamma$

The generalised force vector is

$r_1 = \tau_m - b_1\dot{\theta}_1 - 2\beta\sin\theta_2\cos\theta_2\,\dot{\theta}_1\dot{\theta}_2 + \delta\sin\theta_2\,\dot{\theta}_2^2$

$r_2 = -b_2\dot{\theta}_2 + \beta\sin\theta_2\cos\theta_2\,\dot{\theta}_1^2 - M_3 g \frac{L_3}{2}\sin\theta_2$

Term by term:

- $\tau_m$ is the motor torque on the arm.
- $-b_1\dot{\theta}_1$ and $-b_2\dot{\theta}_2$ are viscous friction.
- The $\sin\theta_2\cos\theta_2$ terms are Coriolis and centrifugal coupling between arm and pendulum.
- The $\delta\sin\theta_2\,\dot{\theta}_2^2$ term is the arm reaction to pendulum rotation.
- The gravity term is the pendulum's restoring torque. It vanishes at $\theta_2 = 0$ and $\theta_2 = \pi$, but its linearisation around $\pi$ has the wrong sign for stability, which is why the up position is unstable.

The accelerations are obtained by Cramer's rule:

$\Delta = a_{11}a_{22} - a_{12}^2$

$\ddot{\theta}_1 = \frac{a_{22}r_1 - a_{12}r_2}{\Delta}$

$\ddot{\theta}_2 = \frac{a_{11}r_2 - a_{12}r_1}{\Delta}$

For the checked-in parameters, $\Delta > 0$ over the full range of $\theta_2$. If the parameters are changed drastically, $\Delta$ approaching zero is a numerical singularity to watch for.

### 4.6 RK4 integration

The derivative function is evaluated four times per physics step:

$k_1 = f(x_k)$

$k_2 = f\left(x_k + \frac{h}{2}k_1\right)$

$k_3 = f\left(x_k + \frac{h}{2}k_2\right)$

$k_4 = f\left(x_k + h k_3\right)$

$x_{k+1} = x_k + \frac{h}{6}\left(k_1 + 2k_2 + 2k_3 + k_4\right)$

with $h = 50\,\mu s$.

Only the four state components are integrated. The auxiliary voltage and torque fields are copied from $k_4$ after the update. The intermediate state `xt` is reused between stages, and its auxiliary fields are never read by `compute_derivatives()`.

The fixed step is central to the design:

- The step size never changes, even when the wall clock is late.
- A late step is still a 50 µs step.
- The solver sequence is deterministic for a given initial state and command sequence.

### 4.7 What the plant does not model

The following are outside the model:

- Motor inductance and current dynamics.
- PWM switching ripple.
- Gate-driver dead time.
- Gearbox backlash, compliance, or efficiency.
- Static friction / stiction; only viscous friction is present.
- Bearing play, structural flex, or sensor mounting dynamics.
- Thermal drift of motor constants.
- Supply sag or EMC.

These omissions are intentional. The simulator is a control-education bench, not a hardware qualification tool. The HIL tests validate the firmware and the link, not the plant fidelity.

---

## 5. Encoder and sensor chain

### 5.1 True state versus measured state

The controller never receives the true plant angles. It receives a stream of discrete encoder transitions. This is the most important architectural fact in the simulator.

- The plant state `s.theta1`, `s.theta2` is continuous and noise-free.
- The encoder sees a cumulative angle derived from the true angle.
- The pendulum encoder input additionally receives jitter, missing pulses, and spikes.
- The compensator decodes the edge stream into integer counts, then converts to radians.
- Telemetry writes the **true** plant state, not the decoded angle.

Consequently, the plotted angles can look clean while the controller is reacting to a noisy, quantised estimate. The control effort and the resulting motion show the noise indirectly.

### 5.2 Cumulative angle and unwrapping

The plant angles are normalised to $[-\pi, \pi]$ after every RK4 step, so a physical crossing of $\pm\pi$ appears as a jump. The encoder needs a continuous angle, so the simulator maintains a cumulative angle in degrees:

$\Delta\theta_{\mathrm{deg}} = (\theta_{\mathrm{new}} - \theta_{\mathrm{old}})\frac{180}{\pi}$

If $\Delta\theta_{\mathrm{deg}} > 180^\circ$, subtract $360^\circ$.

If $\Delta\theta_{\mathrm{deg}} < -180^\circ$, add $360^\circ$.

$\theta_{\mathrm{cum}} \leftarrow \theta_{\mathrm{cum}} + \Delta\theta_{\mathrm{deg}}$

This reconstructs the multi-turn angle from the normalised plant angle. The cumulative values are stored in `double` (`cum_t1`, `cum_t2`), but they are passed to the 4096-count encoder API as `float`. That detail matters for long runs; see §5.7.

### 5.3 The 4096-count encoder

The standard codec is a 4x quadrature encoder with **4096 counts per revolution**:

$q = \frac{360^\circ}{4096} = 0.087890625^\circ \approx 1.534 \times 10^{-3}\ \mathrm{rad}$

The encoder API works in **degrees**, despite the parameter name `angle`. The state is:

| Field | Meaning |
|---|---|
| `prev_angle` | Previous input angle, degrees |
| `remainder` | Sub-count angle carried to the next call, degrees |
| `quad_state` | Current quadrature phase, 0–3 |

The conversion is:

$n = \mathrm{trunc}\left(\frac{r}{q}\right)$

$r \leftarrow r - n q$

where $r$ is the accumulated remainder. The code uses C integer truncation toward zero, then handles the sign separately:

- If $n = 0$, no edges are emitted and the remainder is kept.
- If $n > 0$, the phase advances $n$ times.
- If $n < 0$, the phase retreats $\lvert n \rvert$ times.

The phase-to-Gray mapping is:

| Phase index | Gray code | Name |
|---:|---:|---|
| 0 | `00` | both low |
| 1 | `01` | B rises |
| 2 | `11` | both high |
| 3 | `10` | B falls |

For forward motion the emitted sequence is:

`00 → 01 → 11 → 10 → 00`

For reverse motion it is the reverse. Each emitted state is one quadrature count.

The decoder is a 4×4 state table:

```
          to 00  01  10  11
from 00      0  +1  -1   0
from 01     -1   0   0  +1
from 10     +1   0   0  -1
from 11      0  -1  +1   0
```

Valid adjacent transitions produce $\pm 1$. Invalid jumps produce 0. This is what makes the decoder reject some illegal transitions, but it also means that a missing edge or a spurious edge can desynchronise the state machine and lose counts.

The decoder count is wrapped to:

$c \in [-2048, 2047]$

so the decoded angle is always in $[-\pi, \pi)$:

$\theta = c \cdot \frac{2\pi}{4096}$

This matches the plant's normalised angle range.

### 5.4 The encoder bus

The encoder does not hand the controller a sampled angle. It hands over a **queue of Gray states** that occurred since the last control update.

`EncoderBus` contains:

| Field | Meaning |
|---|---|
| `arm_states[]`, `n_arm` | Arm edge queue and length |
| `pend_states[]`, `n_pend` | Pendulum edge queue and length |
| `z_arm`, `z_idx_arm` | Arm Z flag and index |
| `z_pend`, `z_idx_pend` | Pendulum Z flag and index |

At every 1 kHz boundary the compensator consumes the queue, applies the Z correction, and then the simulator clears the queue and flags. The decoder state itself persists across control cycles; the queue is only the new edges.

The queue size is a hard limit:

- Furuta: `MAX_BUS_STATES = 512` per channel.
- At 4096 counts/rev, 512 counts/ms is 512,000 counts/s, or **125 rev/s**.
- If the queue fills, further edges are silently dropped, which looks like encoder loss.
- The per-call edge limit is `MAX_ALLOWED_STATES = 2048`, which is far above any realistic Furuta speed.

The 20-bit flywheel uses a much larger queue; see §5.5.

### 5.5 The higher-resolution 20-bit codec

`encoder_decoder_logic` also provides a 20-bit codec, used by the flywheel:

| Property | `Encoder` / `Decoder` | `Encoder20` / `Decoder20` |
|---|---|---|
| Counts per revolution | 4096 | 1,048,576 |
| Angle per count | $0.087890625^\circ$ | $3.4332 \times 10^{-4\circ}$ |
| Angle state type | `float` | `double` |
| Max states per call | 2048 | 4096 |
| Decoder wrap | $\pm 2048$ | $\pm 524288$ |
| Typical bus size | 512 | 32,768 |
| Used by | Furuta, pendulum | Flywheel position, speed, HIL |

The 20-bit count is:

$q_{20} = \frac{360^\circ}{1{,}048{,}576} \approx 3.4332 \times 10^{-4\circ}$

$\theta = c_{20} \cdot \frac{2\pi}{1{,}048{,}576}$

with

$c_{20} \in [-524288, 524287]$

The flywheel's simulator selects the codec with `USE_ENCODER20`, driven by the profile macros. All three flywheel profiles use the 20-bit codec in the current tree. Even in HIL, the wire format still carries a **float angle in radians** to the MCU; the 20-bit resolution is a host-side encoder simulation detail, not a change to the 12-byte frame.

The much larger bus is necessary. At 1,048,576 counts/rev, a 512-entry queue would saturate at about **0.49 rev/s**. The flywheel uses `MAX_BUS_STATES = 32768`, which saturates at about **31.25 rev/s**. This is a useful sizing rule for any new high-resolution encoder model:

$\text{bus capacity in rev/s} = \frac{\text{bus states per control period} \times f_c}{\text{counts per rev}}$

where $f_c = 1$ kHz for the control period. More generally, size the queue for the maximum edge rate over one control interval, not for the average.

### 5.6 Quantisation and velocity resolution

The encoder is a quantiser. Sub-count motion is preserved in the remainder, so the position is not lost, but the **edge stream** is quantised to $q$.

At the 1 kHz control boundary, the raw velocity is a finite difference:

$v_k = \frac{\theta_k - \theta_{k-1}}{0.001}$

For the 4096-count encoder, one count per millisecond is:

$\frac{q}{0.001} = \frac{0.087890625^\circ}{0.001\,\mathrm{s}} = 87.89^\circ/\mathrm{s} = 1.534\ \mathrm{rad/s}$

So the raw velocity from the Furuta encoder has a **quantum of about 1.534 rad/s**. That is coarse. The compensator comment "Raw Velocity (No filtering to avoid Phase Lag)" is a deliberate trade-off: no filter means no phase lag, but the derivative is noisy.

For the 20-bit encoder, one count per millisecond is:

$\frac{3.4332 \times 10^{-4\circ}}{0.001} = 0.3433^\circ/\mathrm{s} = 5.992 \times 10^{-3}\ \mathrm{rad/s}$

That is 256 times finer. This is why the flywheel can use a much simpler velocity estimate, and why the later model applies only a mild first-order filter to the raw derivative.

A documentation trap: the root README table lists the Furuta "velocity quantum" as about $1.53 \times 10^{-3}$ rad. That number is the **position** quantum per count, not the velocity quantum at 1 kHz. The velocity quantum is $1.534$ rad/s, as above. The distinction matters when reasoning about derivative noise.

### 5.7 Long-run cumulative-angle precision

The Furuta cumulative angles are `double`, but the 4096-count encoder API takes `float`. The conversion loses precision as the cumulative angle grows.

Float has a 24-bit significand. Approximate ULP in degrees:

| Cumulative angle | Approximate float ULP | In encoder counts |
|---:|---:|---:|
| $10^5{}^\circ$ | $0.0078^\circ$ | 0.09 |
| $10^6{}^\circ$ | $0.0625^\circ$ | 0.71 |
| $10^7{}^\circ$ | $1.0^\circ$ | 11.4 |

At one revolution per second, $10^7$ degrees is about 7.7 hours. At ten revolutions per second, it is about 46 minutes. For long runs, the encoder input itself becomes coarser than one count, regardless of the remainder logic.

The flywheel avoids this by using `double` throughout the `Encoder20` API. A generic lesson: **if the cumulative angle can grow large, keep it and the encoder API in double.**

### 5.8 Z pulse and drift correction

The Z pulse is an ideal index mark at $0^\circ$ (down). It is derived from the **true** plant angle, not from the noisy encoder, so it is unaffected by jitter, missing pulses, or spikes.

The wrap calculation is:

$w = \mathrm{fmod}\left(\theta^\circ + 180^\circ, 360^\circ\right) - 180^\circ$

The condition is:

$\lvert w \rvert < 0.1^\circ$

For the arm, this occurs once per revolution. For the pendulum, it occurs each time the pendulum passes the down position. The bus flag is latched and the index is recorded:

`bus.z_arm = true; bus.z_idx_arm = bus.n_arm;`

The compensator, on the next 1 kHz call, snaps the decoder count to the nearest revolution multiple:

$c \leftarrow \mathrm{round}\left(\frac{c}{4096}\right) \cdot 4096$

Because the decoder count is normally in $[-2048, 2047]$, this usually forces $c = 0$, which is the correct count at the $0^\circ$ index. This is what removes the accumulated drift from missing pulses and spikes.

Behaviour and trade-offs of the Furuta/pendulum choice:

The Furuta and pendulum models deliberately use the simple, level-sensitive, unconditional form. The flywheel position model deliberately uses a one-shot, tolerance-gated form. Both are valid model-specific choices; the differences below are consequences of the choice, not defects.

- **Level-sensitive window.** `z_arm` / `z_pend` stay true for every 20 kHz step inside the $\pm 0.1^\circ$ window. If the mechanism remains in the window across a 1 kHz boundary, the compensator can snap again. For a fast crossing this is harmless; for a parked or slowly moving axis it can erase real motion. This is the chosen trade-off for Furuta/pendulum.
- **End-of-block snap.** The snap is applied after all edges in the 1 ms queue have been decoded. If the axis moved after the index crossing but before the control boundary, the snap can pull the count back to the boundary and discard that post-crossing motion. The queue records `z_idx_arm` / `z_idx_pend`, but the current Furuta compensator does not use the index to apply the correction at the exact edge.
- **Boundary edge case.** At $c = -2048$, `roundf(-2048 / 4096) = -1`, so the snap can produce $-4096$ rather than 0. The angle is equivalent modulo $2\pi$, but the controller's finite-difference velocity can see a large jump. The flywheel handles this by wrapping the snapped count back into the valid decoder range.
- **Window versus speed.** The window is $0.2^\circ$ wide. At 20 kHz, a crossing is guaranteed to be sampled only if the axis is slower than $0.2^\circ / 50\,\mu s = 4000^\circ/\mathrm{s} \approx 11.1$ rev/s. A faster crossing can skip the window entirely.
- **Index available, not used.** `z_idx_*` is recorded but the current Furuta/pendulum compensator does not consume it. Applying the snap at the recorded edge would preserve post-index motion; this remains an optional refinement.

The flywheel position controller takes a more conservative approach, with three differences:

1. It makes the Z window **one-shot** per revolution with `z_prev_in_window`.
2. It accepts the coarse index only when the decoder count is within `Z_SNAP_TOL_COUNTS = 64` counts of a real boundary, so the $\pm 0.1^\circ$ window does not erase up to $0.1^\circ$ of real motion.
3. It wraps the snapped 20-bit count back into the valid decoder range.

The flywheel speed profile generates no Z pulse at all, because its velocity estimate is derived from pulse counts and does not need an absolute position reset.

---

## 6. Noise mechanisms

### 6.1 Overview

All noise is compile-time. The macros are at the top of `furuta_sim.c`:

| Macro | Furuta default | Injection point | Distribution / rate | Main effect |
|---|---:|---|---|---|
| `NOISE_PWM_VIBRATION` | 0 | Every 50 µs, on the duty command | Uniform $\pm 0.125$ duty | Actuator voltage fluctuation; torque disturbance |
| `NOISE_SENSOR_JITTER` | 1 | Every 50 µs, pendulum angle only | Uniform $\pm 0.05^\circ$ | Edge dither, velocity noise, count jitter |
| `NOISE_MISSING_PULSES` | 1 | Per emitted pendulum edge | 0.1 % per edge | Lost counts, directional drift |
| `NOISE_ENCODER_SPIKE` | 1 | Every 50 µs, pendulum queue | 0.05 % per step, 10/s | Spurious counts, state-machine desync |
| Quantisation | always | Per encoder edge | $0.0879^\circ$ per count | Position and velocity quantisation |

The **physical plant is deterministic**. Noise is injected at the actuator or sensor boundary, not into the integrator. There is no process noise inside `rk4_step()`.

### 6.2 General properties

- **Compile-time only.** `#if NOISE_*` removes the code entirely. There is no runtime switch. Changing a toggle requires a rebuild.
- **Unseeded `rand()`.** There is no `srand()` call. The C standard makes `rand()` behave as if seeded with 1, so every run produces the same noise sequence for the same sequence of calls. This is useful for reproducibility, but it means two runs are not statistically independent.
- **Calls are tied to simulated steps, not wall time.** The same simulated trajectory produces the same number of jitter and spike samples even if the wall clock stalls.
- **The arm is deliberately clean.** Jitter, missing pulses, and spikes are applied only to the pendulum path. The arm encoder sees only quantisation and the Z index. This is a design choice: the pendulum is the stressed channel and the arm is the clean reference.
- **The physical state is not disturbed.** Jitter is added to the encoder input, not to `s.theta2`. Missing pulses and spikes alter the edge queue, not the plant.
- **The RNG sequence is coupled across channels.** Jitter, missing-pulse decisions, and spikes all draw from the same generator. Enabling or disabling one channel changes the sequence seen by the others.

### 6.3 PWM vibration (disabled)

Code shape:

```c
float active_pwm = pwm;
#if NOISE_PWM_VIBRATION
if (runloop == true) {
    active_pwm += ((float)rand() / RAND_MAX - 0.5f) * PWM_NOISE_STRENGTH;
    if (active_pwm > 1.0f) active_pwm = 1.0f;
    if (active_pwm < 0.0f) active_pwm = 0.0f;
} else if (runloop == false) {
    active_pwm = 0;
}
#endif
```

The arithmetic is:

$\eta \sim \mathcal{U}(-0.125, +0.125)$

$u_{\mathrm{noisy}} = \mathrm{clamp}(u + \eta, 0, 1)$

Important details:

- The perturbation is intentionally in the **normalised duty domain**. `PWM_NOISE_STRENGTH = 0.25f` is the full-span strength, so the applied deviation is $\pm 0.125$ duty. At $V_{\max} = 12$ V that is $\pm 1.5$ V. The `"Volts"` comment is a legacy label; the duty-domain behaviour is intended.
- The noise is fresh every 50 µs, so it is a 20 kHz dither, not a 1 kHz command perturbation.
- Clamping at 0 and 1 truncates the distribution near the rails. At $u = 0$, the mean of the clamped noise is positive; at $u = 1$, it is negative. That can create a small bias near saturation.
- It is **off by default** "for SIL/HIL parity": the MCU does not add dither, so leaving it off makes the SIL and HIL actuator commands comparable.

A subtle side effect of compiling it out: the `else if (runloop == false) active_pwm = 0;` branch is also compiled out. The Furuta and flywheel therefore keep applying the last `pwm` for up to one control period after `T` is pressed. The pendulum, which enables PWM noise, zeroes the command immediately through that branch. The visible difference is small (at most 1 ms of torque), but it is a real behavioural difference between models.

### 6.4 Sensor jitter (enabled)

Code shape:

```c
float jitter = 0;
#if NOISE_SENSOR_JITTER
jitter = ((float)rand() / RAND_MAX - 0.5f) * JITTER_STRENGTH;
#endif

encoder_process_angle(&e_pend, cum_t2 + jitter, local_states, &n_local_pend);
```

The jitter is:

$j_k \sim \mathcal{U}(-0.05^\circ, +0.05^\circ)$

With `JITTER_STRENGTH = 0.1f` degrees, the range is $\pm 0.05^\circ$, i.e. $0.1^\circ$ peak-to-peak.

Because the encoder's `prev_angle` stores the **jittered** input, the effective encoder delta is not just the true delta:

$\Delta\theta_{\mathrm{enc},k} = \Delta\theta_{\mathrm{true},k} + (j_k - j_{k-1})$

So the jitter seen by the encoder is the first difference of a white uniform sequence. It is high-pass noise, not a slowly varying vibration.

Numbers:

- Jitter standard deviation: $0.1/\sqrt{12} = 0.0289^\circ$.
- First-difference standard deviation: $\sqrt{2} \times 0.0289 = 0.0408^\circ$.
- In 4096-count units: $0.0408 / 0.087890625 = 0.464$ count RMS.
- Peak-to-peak: $0.1 / 0.087890625 = 1.14$ counts.

Consequences:

- Even a stationary pendulum can generate spurious up/down counts when the jitter crosses a quantisation boundary.
- Real edges can be advanced or delayed, and occasionally masked.
- The decoder count performs a random walk, which the Z snap corrects at the next index crossing.
- The physical angle is unaffected; only the controller's estimate is disturbed.

The comment calls this "mechanical vibration (high freq)". It is a measurement disturbance, not a force applied to the plant.

### 6.5 Missing pulses (enabled)

Code shape:

```c
for (int j = 0; j < n_local_pend; j++) {
#if NOISE_MISSING_PULSES
    if ((rand() % 1000) == 0) continue;
#endif
    if (bus.n_pend < MAX_BUS_STATES) bus.pend_states[bus.n_pend++] = local_states[j];
}
```

The probability is **0.1 % per emitted edge**, not per physics step. The literal `1000` is hard-coded; unlike the spike probability, there is no named macro for it.

The rate therefore scales with speed:

| Pendulum speed | Edges/s | Expected drops/s |
|---:|---:|---:|
| 1 rev/s | 4096 | 4.1 |
| 5 rev/s | 20,480 | 20.5 |
| 10 rev/s | 40,960 | 41.0 |

What a dropped edge does to the decoder:

- The encoder's `quad_state` still advanced, but the corresponding Gray state is never pushed to the bus.
- The decoder's `prev_state` remains at the previous state.
- The next delivered state is therefore a two-step jump.
- The 4×4 table scores many such jumps as 0, so the decoder loses the skipped edge and may lose the following one as well.
- The net effect is a count loss of roughly **one to two counts per drop**, depending on which edge was dropped and the direction of travel.
- Repeated drops produce a directional drift in the decoded angle.

Worked example, forward motion `00 → 01 → 11 → 10 → 00`:

- Normal: four transitions, four counts.
- Drop `01`: the decoder sees `00 → 11` (invalid, 0), then `11 → 10` (+1), then `10 → 00` (+1). It counted 2 instead of 4.
- The shortfall is two counts, and the decoder's `prev_state` is now the later state, so subsequent edges continue from there.

This is exactly the kind of error the Z pulse is meant to remove. Between Z crossings, the controller sees a slowly growing angle offset.

### 6.6 Encoder spikes (enabled)

Code shape:

```c
#if NOISE_ENCODER_SPIKE
if ((rand() % SPIKE_PROBABILITY) == 0) {
    if (bus.n_pend < MAX_BUS_STATES) {
        bus.pend_states[bus.n_pend++] = phase_to_gray[rand() % 4];
    }
}
#endif
```

With `SPIKE_PROBABILITY = 2000` and one check per 50 µs physics step:

$P(\text{spike per step}) = \frac{1}{2000} = 5 \times 10^{-4}$

Rate:

$20{,}000 \times 5 \times 10^{-4} = 10\ \text{spikes/s}$

So a spike occurs about every 100 ms on average, independent of pendulum speed.

The injected value is a random **valid** Gray state from `{00, 01, 11, 10}`. It is appended after all real edges from that physics step. The decoder sees:

- a transition from the current `prev_state` to the random state;
- then, on the next real edge, a transition from the random state back into the real sequence.

Depending on the random state, the first transition can be:

- 0 if the random state equals the current state or is the opposite state;
- $+1$ or $-1$ if it is adjacent.

The second transition can add another count error. A single spike can therefore produce a count error of 0, $\pm 1$, or $\pm 2$, and it leaves the decoder's `prev_state` desynchronised until the next real edge. Unlike a missing pulse, a spike can produce a **wrong-direction** count.

The comment calls this "stray electrical pulses". In a real encoder, an electrical spike might produce an invalid code or a burst; here it produces one valid but out-of-sequence state, which is a deliberately simple stress model.

### 6.7 Quantisation noise (always on)

Even with all noise toggles off, the encoder quantises:

$q = 0.087890625^\circ$ for the 4096-count codec.

This is not a random channel, but it is a real measurement nonlinearity:

- Position is quantised to one count.
- Velocity from the 1 kHz finite difference steps by 1.534 rad/s per count.
- Near zero speed, the derivative can be zero or a full quantum depending on which side of a boundary the count lands.
- The controller's gains multiply this quantisation noise, so the control effort can chatter even in a clean simulation.

The 20-bit codec reduces the position quantum by a factor of 256 and the 1 kHz velocity quantum to $5.992 \times 10^{-3}$ rad/s. That is the main reason the flywheel can use a simpler velocity filter.

### 6.8 Z-pulse correction versus the noise channels

The Z pulse is not a noise channel; it is the countermeasure.

- Missing pulses and spikes cause count drift.
- Jitter causes count dither and can trigger spurious edges.
- At each true $0^\circ$ crossing, the Z snap resets the decoded count to the revolution boundary.
- Between crossings, the controller has no absolute reference; it sees only the corrupted count.

For the Furuta pendulum, the down position is crossed during every swing, so the Z correction is reasonably frequent. For the arm, the Z correction occurs once per revolution. For the flywheel position profile, the one-shot Z with tolerance is used; for the speed profile, no Z is used at all.

### 6.9 What is not modelled

The noise model is deliberately simple. It does not include:

- Gaussian white noise.
- Coloured or $1/f$ noise.
- Temperature-dependent encoder behaviour.
- Vibration with a physical frequency and amplitude.
- Supply sag correlated with motor current.
- EMC coupling.
- Quantisation of the ADC or current sensor.
- Random delays in the control path (except the OS scheduling jitter).

The furnace is different: its sensor noise is added at the 1 kHz control boundary, not at 20 kHz, and it is a single uniform temperature perturbation per channel per control cycle. Its comment says "Gaussian-like", but the code is uniform.

### 6.10 Reproducing noise experiments

Because the toggles are compile-time, a noise experiment means editing the macros and rebuilding. The document does not modify the repository; the following is only a reading guide.

Useful experiments:

1. **All noise off.** Set all four macros to 0. The controller should see only quantisation and Z correction. This isolates the control law from the noise injectors.
2. **Jitter only.** Enable jitter, disable the rest. Observe the control effort at standstill and the count dither.
3. **Missing pulses only.** Enable missing pulses, disable the rest. Observe directional drift between Z crossings.
4. **Spikes only.** Enable spikes, disable the rest. Observe occasional count jumps and recovery at the next Z.
5. **PWM noise only.** Enable PWM noise, disable the sensor channels. Observe torque disturbance and the effect of the [0, 1] clamp near saturation.
6. **Long run.** Watch the cumulative angle grow and compare the encoder behaviour after minutes; the float API's ULP grows with the cumulative angle.

For repeatable comparisons, keep `rand()` unseeded. For independent runs, add a seed; the current code does not.

---

## 7. The 1 kHz control boundary

### 7.1 What the controller receives

`run_compensator_cycle(&bus, &p, &dir)` receives:

- the accumulated arm and pendulum edge queues;
- the Z flags and indices;
- the parameter struct;
- a pointer to the direction output.

It returns a normalised PWM magnitude in $[0, 1]$ and writes the direction.

The SIL compensator in `compensator.c`:

1. Initialises two `Decoder` instances on first call.
2. Decodes every edge in both queues.
3. Applies the Z snap if the corresponding flag is set.
4. Converts counts to radians.
5. Computes raw velocities from the 1 ms difference.
6. Runs the LQR stabiliser near the up position, or the swing-up law otherwise.
7. Saturates the voltage, writes `dir`, and returns $\lvert u \rvert / V_{\max}$.

The velocity estimate is deliberately unfiltered:

$d_1 = \frac{t_1 - t_{1,\mathrm{prev}}}{0.001}$

$d_2 = \frac{t_2 - t_{2,\mathrm{prev}}}{0.001}$

The hard-coded `0.001` is only correct because the control interval is exactly 20 physics steps. This is the strongest reason the control loop is tied to the step counter rather than to a wall-clock timer.

### 7.2 The zero-order hold

The controller runs at 1 kHz, but the plant runs at 20 kHz. The command from one control call is held constant for the next 20 physics steps. The plant therefore sees a 1 kHz zero-order hold, not a continuous voltage.

The optional PWM noise is the only exception: when enabled, it perturbs the held command every 50 µs.

### 7.3 SIL versus HIL

In SIL, the compensator is a function in the same process. The call is fast and deterministic.

In HIL, the same `run_compensator_cycle()` symbol is provided by `compensator_hil.c`:

1. Decode the edge queues and apply the Z snap.
2. Send the two angles in a 12-byte frame over `/dev/ttyACM0` at 921600 baud.
3. Wait up to 3 ms for the reply.
4. Validate sync bytes and XOR checksum.
5. Extract the signed motor voltage, saturate it, and return $\lvert u \rvert / V_{\max}$.

The MCU runs the same control law in `compensator_STM32F411.c`. It computes velocity from the received angle difference over 1 ms and returns a signed voltage. The host's physics thread blocks during the exchange, so the plant does not advance while the MCU is computing. This is the lockstep design: simulated phase is preserved even if wall time is lost.

A practical HIL detail: the Furuta `main()` treats the initial serial open as fatal (`return 1` if it fails), while the pendulum, flywheel, and furnace simulators continue and let `S` retry. The HIL wrapper itself can reconnect after a fault when `S` is pressed again.

### 7.4 `runloop` is a controller gate, not a simulation stop

`runloop` controls only whether the compensator is called:

- `runloop = true`: the 1 kHz block calls the compensator.
- `runloop = false`: the 1 kHz block forces `pwm = 0`.

The physics, encoder, noise, Z detection, and telemetry continue either way. Pressing `T` does not freeze the simulation; it disconnects the controller and lets the plant coast or fall. Pressing `S` reconnects at the next 1 kHz boundary.

In HIL, `compensator_hil.c` can set `runloop = false` on a transport error. That is how a disconnect stops the controller without stopping the plant loop.

### 7.5 True state versus controller state

A recurring source of confusion:

| Signal | Used by controller? | Used by telemetry? |
|---|---|---|
| `s.theta1`, `s.theta2` | No | Yes |
| `s.theta1_dot`, `s.theta2_dot` | No | Yes |
| Decoded `t1`, `t2` from encoder | Yes | No |
| Raw finite-difference `d1`, `d2` | Yes | No |
| `s.torque`, `s.command_voltage` | No | Yes |

The telemetry stream is a view of the **plant**, not of the controller's estimate. If you want to see what the controller sees, you need to log the decoded counts separately. This is a useful enhancement for noise debugging, but it is not in the current simulator.

---

## 8. Timing architecture

### 8.1 Two rates, one thread

| Rate | Period | Work |
|---|---|---|
| 20 kHz | 50 µs | RK4 step, encoder generation, noise, Z check |
| 1 kHz | 1 ms | Decode, Z snap, control law, telemetry, bus reset |

The control rate is not generated by a timer. It is generated by the counter:

```c
i++;
if (i >= 20) {
    /* 1 kHz work */
    i = 0;
}
```

This is a deliberate choice. The controller consumes exactly the edges from 20 plant steps, so the control interval is defined in **simulation steps**, not in wall-clock time. The loop is a fixed-step simulation that is paced by a clock, not a real-time task that happens to simulate.

### 8.2 The absolute-deadline mechanism

At startup:

```c
struct timespec next_step, last_comp_time, current_time;
const long NS_PER_STEP = 50000; /* 50 us */
clock_gettime(CLOCK_MONOTONIC, &next_step);
last_comp_time = next_step;
```

At the top of every iteration:

```c
next_step.tv_nsec += NS_PER_STEP;
if (next_step.tv_nsec >= 1000000000L) {
    next_step.tv_nsec -= 1000000000L;
    next_step.tv_sec++;
}
```

At the bottom:

```c
clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next_step, NULL);
```

The key is `TIMER_ABSTIME`: the call means "sleep until this instant", not "sleep for this long". Work time is subtracted automatically:

- If the iteration costs 8 µs, the sleep is 42 µs.
- If it costs 30 µs, the sleep is 20 µs.
- If it costs 60 µs, the deadline is already in the past and the sleep returns immediately.

`CLOCK_MONOTONIC` is used instead of `CLOCK_REALTIME` because the latter can jump when NTP adjusts the system clock. A monotonic clock never goes backwards.

The deadline is advanced **before** the work, not after. The deadline for iteration $n$ is therefore the start time plus $n \times 50\,\mu s$, and the sleep at the end of the iteration targets that absolute instant.

### 8.3 Why not `usleep(50)`

A relative sleep has the wrong period:

$\text{period} = \text{work} + \text{sleep}$

If the work costs 8 µs, `usleep(50)` gives a 58 µs period, or 17.2 kHz, and the error accumulates without bound. Every timing diagram, every jitter measurement, and every telemetry timestamp slowly slides against the wall clock.

The absolute deadline removes the work time from the sleep and prevents cumulative drift. It does not make the loop hard real-time; it makes the average rate correct as long as the work fits.

### 8.4 Overload and catch-up

If a step takes longer than 50 µs, `next_step` is in the past when the sleep is reached. `clock_nanosleep` returns immediately, and the loop runs flat out until the backlog is cleared.

Three consequences:

- **The wall-clock step rate is not guaranteed.** The code asks for 20 kHz; the OS delivers whatever it can.
- **Per-step determinism is preserved.** `dt` is a compile-time constant, never measured from the clock. A late step is still a 50 µs step.
- **Simulation time and wall time diverge.** A long stall does not produce one giant integration step; it produces a burst of normal steps.

For the controller, the important part is that the **simulated** interval between control calls remains exactly 1 ms, because it is still 20 steps of 50 µs. The wall-clock interval may be longer, shorter during catch-up bursts, or both in sequence. The plant and controller stay consistent with each other; they do not necessarily stay consistent with the wall clock.

### 8.5 What the jitter alert measures

At every 1 kHz boundary, before the control call:

```c
clock_gettime(CLOCK_MONOTONIC, &current_time);
double elapsed_ms = (current_time.tv_sec - last_comp_time.tv_sec) * 1000.0 +
                    (current_time.tv_nsec - last_comp_time.tv_nsec) / 1000000.0;

if (elapsed_ms > 1.05 || elapsed_ms < 0.95) {
    printf("\rTiming Jitter Alert: Cycle took %.4f ms     \r", elapsed_ms);
    fflush(stdout);
}
last_comp_time = current_time;
```

In equation form:

$e = (t^{\mathrm{now}}_{\mathrm{sec}} - t^{\mathrm{last}}_{\mathrm{sec}}) \times 1000 + \frac{t^{\mathrm{now}}_{\mathrm{nsec}} - t^{\mathrm{last}}_{\mathrm{nsec}}}{10^6}$

Alert if:

$e > 1.05\ \mathrm{ms}$ or $e < 0.95\ \mathrm{ms}$

That is a ±5 % tolerance around 1 ms.

What it measures:

- The interval between **entries** to the 1 kHz block.
- It includes the previous control call's duration and the 20 physics steps.
- It does not include the current control call; that shows up in the next measurement.

What it does not measure:

- Per-step jitter inside the 20-step block.
- Worst-case latency of a single 50 µs iteration.
- The distribution of scheduling delays.
- Whether the controller's assumed 1 ms interval matches the simulated interval (it does by construction).

The alert is diagnostic only. It does not adjust the loop, change the gains, skip a cycle, or reset the timeline. In this file there is no throttle: every violating cycle does `printf` and `fflush`, which itself costs time and can make the next cycle worse. The general MDCS timing note describes a throttled variant; the Furuta file does not have that throttle.

The lower bound ($e < 0.95$ ms) is mostly defensive. Absolute deadlines do not let the loop get ahead of schedule under normal conditions. It can trigger during a catch-up burst, when several control entries occur closer together than 1 ms of wall time because the loop is working through a backlog.

### 8.6 HIL blocking and lockstep

In HIL, the 1 kHz control call is a blocking serial exchange:

- Write 12 bytes.
- Poll for up to 3 ms.
- Read 12 bytes.
- Validate sync and checksum.

The measured host→MCU→host round trip is about 0.4 ms (0.32–0.50 ms observed). That fits inside the 1 ms control period with margin. The exchange happens in the same thread as the plant, so the plant is frozen during the wait.

This is the lockstep property:

- The MCU has no independent control clock. It runs the law once per received frame.
- The host does not advance the plant until the frame completes.
- A host stall loses wall time but not simulated phase.
- A link failure is treated as a fault: the command is zeroed, `runloop` is cleared, and `S` is required to reconnect.

The guarantee is consistency between plant and controller, not a 1 kHz wall-clock guarantee. Under sustained host load, the whole simulation can run slower than real time while remaining internally consistent.

### 8.7 Sources of timing jitter

In rough order of likely impact:

1. **Desktop OS scheduling.** No `SCHED_FIFO`, no CPU isolation, no `mlockall`. A busy desktop can preempt the process for milliseconds.
2. **Kernel timer slack.** A non-RT task may have a default timer slack of tens of microseconds; `clock_nanosleep` can wake late by that amount. The ±5 % window (50 µs) accommodates some of this.
3. **`get_keypress()` every 50 µs.** It calls `tcgetattr`, `tcsetattr`, `fcntl`, and `read` on every iteration, 20,000 times per second. That is a lot of syscall overhead for a key check.
4. **Telemetry writes at 1 kHz.** They are non-blocking, but `snprintf` and two `write` calls still cost time.
5. **`printf` + `fflush` on every jitter violation.** This is diagnostic code inside the loop, and it perturbs what it measures.
6. **HIL serial exchange.** A blocking 0.4 ms call every 1 ms consumes a large fraction of the period, though it still fits.
7. **Cache and memory effects.** The 2048-entry local state arrays and the bus arrays are large enough to matter.
8. **Page faults and dynamic loader activity.** The program is small and mostly steady-state, but the first iterations can be noisy.

A useful measurement is a ring buffer of per-iteration timestamps at the top of the loop. The current jitter alert only measures the 1 kHz boundary, so a loop that is regular at 1 kHz can still stutter at 20 kHz.

### 8.8 The meaning of "flexible timing"

The timing is flexible in a specific, limited sense:

- It does **not** force each iteration to a fixed wall-clock duration with a relative sleep.
- It schedules against an **absolute monotonic timeline**, so work time is automatically absorbed.
- It lets the loop **catch up** after a late iteration by running flat out until the backlog is cleared.
- It keeps the **simulated** step and control intervals exact, even when wall time is not.
- It **reports** deviations outside ±5 % instead of trying to correct them dynamically.
- It treats the 1 kHz cadence as a divide-by-20 of the physics step, not as an independent timer.

So "close to 1 ms" means:

- exactly 1 ms of simulated time per control interval;
- approximately 1 ms of wall time when the host is not overloaded;
- a diagnostic alert when the wall-clock interval drifts outside ±5 %.

It is a soft-real-time design. It is not a hard-real-time guarantee, and it does not claim to be.

### 8.9 What would make it harder real-time

If the goal were tighter wall-clock behaviour, the usual tools would be:

- `SCHED_FIFO` or `SCHED_RR` with a suitable priority.
- `mlockall(MCL_CURRENT | MCL_FUTURE)` to avoid page faults.
- CPU isolation or `isolcpus` / `taskset`.
- A smaller or disabled timer slack via `prctl(PR_SET_TIMERSLACK, ...)`.
- Moving key handling and telemetry off the critical loop.
- Avoiding `printf` in the loop.
- A real-time kernel or a dedicated MCU for the plant.

None of these are in the current simulator. The design deliberately chooses portability and readability over hard real-time.

---

## 9. Telemetry and I/O

### 9.1 PTY telemetry

`main()` opens two write-only, non-blocking PTYs:

```c
int sim_3d_in    = open(MDCS_PTY_SIM_3D_IN,    O_WRONLY | O_NONBLOCK);
int sim_graph_in = open(MDCS_PTY_SIM_GRAPH_IN, O_WRONLY | O_NONBLOCK);
```

At every 1 kHz boundary, if both descriptors are valid, it writes the same line to both:

```c
snprintf(buf, 192, "<%.4f\t%.4f\t%.4f\t%.4f\t%.4f\t%.4f>\n",
         s.theta1, s.theta2,
         s.theta1_dot, s.theta2_dot,
         s.torque, s.command_voltage);
write(sim_3d_in, buf, n);
write(sim_graph_in, buf, n);
```

Format:

`<theta1  theta2  theta1_dot  theta2_dot  torque  command_voltage>\n`

All values are tab-delimited, wrapped in angle brackets, with four decimal places.

Important properties:

- The data is the **true plant state**, not the decoded encoder estimate.
- `theta1` and `theta2` are normalised to $[-\pi, \pi]$.
- `torque` and `command_voltage` come from the final RK4 stage, not a fresh evaluation.
- The write is non-blocking. If the PTY consumer is slow, writes can fail or be partial; the code ignores the return value.
- If either PTY is missing, neither stream is written (`if (sim_3d_in >= 0 && sim_graph_in >= 0)`). A missing socat bridge does not stop the simulation; it only removes telemetry.
- The nominal 115200 baud in `mdcs_config.h` is informational for the Python side. A PTY is not rate-limited like a real UART, but the consumer still has to keep up.

### 9.2 HIL serial

The HIL transport is hidden behind `run_compensator_cycle()` in `compensator_hil.c`. The simulator itself only knows that a function returns a PWM magnitude and a direction.

The frame format, checksum, sync bytes, and poll timeout are defined once in `hil/hil_STM32F4/hil_protocol.h` and shared by the host wrappers, the firmware transport, and the lockstep test. The simulator does not duplicate the protocol.

### 9.3 Key handling

`get_keypress()` is called every 50 µs. It:

1. Reads the current terminal attributes.
2. Disables canonical mode and echo.
3. Sets the descriptor non-blocking.
4. Reads one byte.
5. Restores the terminal attributes and flags.

This is functional, but it is not a low-overhead real-time input path. It is one of the reasons the absolute deadline matters: the work time is variable, and the scheduler absorbs it.

There is no signal handler. `Q` is the clean exit; closing the PTYs and the HIL descriptor is left to process termination.

---

## 10. Generalisation across the MDCS models

### 10.1 The common skeleton

Every model simulator in the current tree follows the same pattern:

1. Define model parameters and initial state.
2. Initialise one or more encoder codecs.
3. Open the two telemetry PTYs non-blockingly.
4. Optionally open the HIL serial port.
5. Set up an absolute monotonic deadline at 50 µs.
6. Loop:
   - read a key;
   - handle `S` / `T` / `Q`;
   - advance the deadline;
   - apply the actuator command (with optional noise);
   - integrate the plant with RK4 at 50 µs;
   - generate encoder edges or sensor samples;
   - apply sensor noise / missing pulses / spikes;
   - check Z or index conditions;
   - every 20 steps, run the timing check, control law, telemetry, and queue reset;
   - sleep until the absolute deadline.

The family resemblance is strong enough that the Furuta document can be used as a map for the others. The differences are in the plant equations, the sensor type, the number of outputs, and the noise defaults.

### 10.2 Model comparison

| Property | Furuta | Pendulum | Flywheel | Furnace |
|---|---|---|---|---|
| Plant | 2-DOF rotary inverted pendulum | 1-DOF inverted pendulum with DC motor | 1-DOF rotational flywheel | 2-zone thermal slab |
| State | 4 states | 2 states | 2 states | 2 temperatures + integrator states |
| Physics | RK4, 50 µs | RK4, 50 µs | RK4, 50 µs | RK4, 50 µs, `double` thermal state |
| Control | 1 kHz | 1 kHz | 1 kHz | 1 kHz |
| Sensor | 2× 4096-count quadrature | 1× 4096-count quadrature | 1× 20-bit quadrature | 2 temperatures |
| Sensor noise point | 20 kHz, pendulum only | 20 kHz | 20 kHz | 1 kHz, both channels |
| PWM noise | off | **on** | off | not applicable |
| Jitter | on | on | off | on |
| Missing pulses | on | on | off | not applicable |
| Encoder spikes | on | on | off | not applicable |
| Z pulse | level-sensitive, both axes | level-sensitive | one-shot position; none in speed | not applicable |
| Bus size | 512 per axis | 512 | 32,768 | no bus |
| Outputs | 1 PWM + direction | 1 PWM + direction | 1 PWM + direction | 2 PWM duties |
| HIL startup | fatal if port open fails | non-fatal, `S` retries | non-fatal, `S` retries | non-fatal, `S` retries |

### 10.3 Encoder codec family

The codec layer is deliberately generic. It has two families:

**4096-count family**

- `Encoder` / `Decoder`
- `float` angle and remainder
- 4096 counts/rev
- decoder wrap $\pm 2048$
- used by Furuta and the pendulum

**20-bit family**

- `Encoder20` / `Decoder20`
- `double` angle and remainder
- 1,048,576 counts/rev
- decoder wrap $\pm 524288$
- used by the flywheel position, speed, and HIL profiles

The 20-bit path is selected in the flywheel simulator by `USE_ENCODER20`. The flywheel's `EncoderBus` is enlarged to 32,768 entries because the edge rate is 256 times higher for the same angular speed. The HIL wire format is unchanged: the host still sends a float angle in radians to the MCU.

This is the main "later example" lesson: **resolution and bus sizing are coupled.** A high-resolution codec is not useful if the edge queue saturates before the plant reaches its operating speed.

### 10.4 Flywheel specifics

- All three profiles use the 20-bit codec in the current tree.
- The position profile uses a one-shot Z pulse with a count tolerance (`Z_SNAP_TOL_COUNTS = 64`) to avoid erasing real motion inside the coarse $\pm 0.1^\circ$ index window.
- The speed profile generates no Z pulse; it derives velocity from count differences and unwraps the decoder's $\pm 180^\circ$ rollover.
- The flywheel applies a first-order low-pass filter to the raw velocity (`0.80` old + `0.20` new), because the 20-bit codec makes the derivative much finer but still quantised.
- The noise toggles are all off in the current checked-in state, but the same injectors are present and can be enabled.
- The flywheel's `MAX_BUS_STATES` is 32,768, not 512.

### 10.5 Furnace specifics

The furnace is the clearest example of how the same skeleton adapts when the sensor is not an encoder:

- There is no `EncoderBus`. The sensor boundary is the 1 kHz control call.
- The plant state is `double`, because a 50 µs RK4 step moves the industrial thermal state by less than a float ULP near 75 °C. This is documented in the furnace source and the float-precision note.
- Jitter is added at 1 kHz to the measured temperatures, not at 20 kHz to an encoder input.
- The controller receives `measured_T1`, `measured_T2` and writes two PWM duties.
- The HIL MCU law uses `run_compensator_cycle_HIL_dual()` under `-DHIL_TWO_OUTPUTS`.
- The same absolute-deadline sleep and 20-step control boundary are used.

The furnace is a good reminder that "sensor noise" is not necessarily an encoder phenomenon. In the thermal model it is a direct measurement perturbation at the control boundary.

### 10.6 Pendulum specifics

The pendulum model is the closest relative to Furuta:

- One encoder instead of two.
- All four noise channels are enabled by default, including PWM noise.
- The same level-sensitive Z logic is used, by design; the flywheel is the model that uses the one-shot variant.
- The same 20 kHz physics and 1 kHz control boundary.
- One PWM output plus direction.

If you understand `furuta_sim.c`, `pendulum_sim.c` is mostly a deletion of the arm channel and a change of plant equations.

### 10.7 Checklist for reverse-engineering another simulator

When opening a new model, find these six landmarks in order:

1. **Noise toggles and parameters.** What is enabled, at what rate, and at which boundary?
2. **Plant step.** What is the state, the RK4 step, and the actuator model?
3. **Encoder or sensor generation.** Which codec family, how many counts, and how is the cumulative angle maintained?
4. **Z / index logic.** Is it level-sensitive or one-shot? Does it use a tolerance? Is the index consumed?
5. **20-step control boundary.** What is decoded, what is the control law, and what is reset?
6. **Absolute-deadline sleep.** Is it the same `clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, ...)` pattern? Is there any model-specific timing variation?

If those six match, the rest is model physics and tuning.

---

## 11. Caveats, code smells, and open questions

### 11.1 Observations with practical impact

| Observation | Impact |
|---|---|
| `rand()` is never seeded | Every run repeats the same noise sequence; runs are not statistically independent |
| Furuta's cumulative angle is `double` but the encoder API is `float` | Long runs lose sub-count precision as the cumulative angle grows |
| `PWM_NOISE_STRENGTH` is a duty-domain parameter; the "Volts" comment is a legacy label | Intentional: 0.25 full span gives ±0.125 duty, i.e. ±1.5 V at 12 V |
| PWM noise is off in Furuta and flywheel | Pressing `T` can take up to 1 ms to zero the command, because the immediate-zero branch is compiled out |
| Jitter, missing pulses, and spikes are applied only to the pendulum | By design: the pendulum is the stressed channel; the arm is a clean reference |
| Missing-pulse probability is a literal `1000` | It is not configurable through a named macro like the other channels |
| Z detection is level-sensitive in Furuta/pendulum, one-shot in flywheel | Model-specific choice; a parked axis can be re-snapped every 1 ms in the level-sensitive form |
| Furuta's Z snap is unconditional, unlike the flywheel's tolerance-gated snap | Model-specific choice; it can erase post-index motion inside the 1 ms block. `z_idx` is recorded but not used |
| Z snap at $c = -2048$ can produce $-4096$ | The angle is equivalent, but the controller's finite difference can see a jump |
| The $\pm 0.1^\circ$ Z window can be skipped above ~11.1 rev/s | Fast crossings may not set the index |
| `MAX_BUS_STATES = 512` | Saturates at ~125 rev/s for 4096 CPR; 20-bit needs 32,768 |
| Telemetry reports true state, not decoded state | Sensor noise is invisible in the plotted angles; only its effect on control is visible |
| `command_voltage` and `torque` are copied from $k_4$ | They are representative, not a fresh final-state evaluation |
| `get_keypress()` runs at 20 kHz with multiple syscalls | Significant timing overhead and jitter source |
| The jitter alert has no throttle in this file | Every violation does `printf` + `fflush`, perturbing the loop |
| `clock_nanosleep()` return value is ignored | An interrupted sleep is not retried; no signal handling |
| Furuta HIL exits if the initial serial open fails | The other models are non-fatal and allow `S` to retry |
| `phase_to_gray[]` is duplicated in the simulator | The local copy is used for spike injection; it must stay in sync with the codec |
| `PI` is defined in both `furuta_types.h` and `furuta_sim.c` | A redefinition hazard if the values ever diverge |
| `runloop` is a global `bool` shared with the HIL wrapper | Simple, but it couples the simulator and transport layers |

### 11.2 Author-confirmed design choices

The following points were confirmed after the first review:

- **PWM noise units.** `PWM_NOISE_STRENGTH = 0.25f` is intentionally a duty-domain strength, not a voltage in volts. The applied deviation is ±0.125 duty, i.e. ±1.5 V at $V_{\max} = 12$ V.
- **Arm noise.** Jitter, missing pulses, and spikes are intentionally applied to the pendulum only. The arm encoder is a clean reference channel.
- **Z policy.** Both behaviours are applicable per model: Furuta/pendulum use the level-sensitive, unconditional snap; the flywheel uses the one-shot, tolerance-gated snap. This is a model-specific design choice, not an inconsistency to fix.

### 11.3 Remaining questions

1. **Z index.** Should the compensator use `z_idx_*` to apply the snap at the exact edge rather than at the end of the 1 ms block?
2. **Long-run precision.** Is the Furuta float encoder API acceptable for typical run lengths, or should it be migrated to the `Encoder20`-style double path?
3. **Missing-pulse probability.** Should the hard-coded `1000` become a named macro, consistent with `SPIKE_PROBABILITY`?
4. **Telemetry.** Would it be useful to stream the decoded angles and counts as additional channels for noise debugging?
5. **Jitter alert.** Should the alert be throttled or deferred outside the control loop to avoid perturbing the measurement?

---

## Appendix A — Symbols and units

| Symbol | Meaning | Unit |
|---|---|---|
| $\theta_1$ | Arm angle | rad |
| $\theta_2$ | Pendulum angle, 0 = down, $\pi$ = up | rad |
| $\dot{\theta}_1$, $\dot{\theta}_2$ | Angular velocities | rad/s |
| $\tau_m$ | Motor torque | N·m |
| $V_{\mathrm{req}}$ | Requested motor voltage | V |
| $V_{\mathrm{eff}}$ | Effective voltage after dead zone | V |
| $k_t$ | Torque constant | N·m/A |
| $k_b$ | Back-EMF constant | V·s/rad |
| $R$ | Motor resistance | Ω |
| $b_1$, $b_2$ | Viscous friction coefficients | N·m·s/rad |
| $\alpha, \beta, \gamma, \delta$ | Lagrangian inertia constants | kg·m² |
| $q$ | Encoder angle per count | degrees |
| $h$ | Physics step | 50 µs |
| $f_c$ | Control rate | 1 kHz |

---

## Appendix B — Quick numerical reference

| Quantity | Value |
|---|---:|
| Physics step | 50 µs |
| Physics rate | 20 kHz |
| Control period | 1 ms |
| Control rate | 1 kHz |
| Physics steps per control update | 20 |
| 4096-count angle per count | 0.087890625° |
| 4096-count angle per count | $1.53398 \times 10^{-3}$ rad |
| 4096-count 1 kHz velocity quantum | 1.534 rad/s |
| 20-bit angle per count | $3.4332 \times 10^{-4}$ ° |
| 20-bit angle per count | $5.992 \times 10^{-6}$ rad |
| 20-bit 1 kHz velocity quantum | $5.992 \times 10^{-3}$ rad/s |
| 4096-count decoder wrap | ±2048 counts |
| 20-bit decoder wrap | ±524288 counts |
| Furuta bus capacity | ~125 rev/s |
| Flywheel bus capacity | ~31.25 rev/s |
| Jitter range | ±0.05° |
| Jitter first-difference RMS | 0.0408° |
| Jitter RMS in counts | 0.464 count |
| Missing pulse rate | 0.1 % per edge |
| Spike rate | 10/s |
| Z window | ±0.1° |
| Z window speed limit | ~11.1 rev/s |
| Jitter alert threshold | 0.95–1.05 ms |
| HIL round trip | ~0.4 ms |
| HIL poll timeout | 3 ms |

---

## Appendix C — Line reference index for `furuta_sim.c`

| Lines | Item |
|---|---|
| 63–67 | Noise toggles |
| 69–72 | Noise parameters |
| 75–78 | Angle normalisation |
| 80–87 | Gray-code table |
| 97–177 | Plant derivative function |
| 107–134 | Motor voltage, dead zone, torque |
| 136–153 | Inertia and Lagrangian constants |
| 155–174 | Mass matrix, RHS, Cramer solve |
| 181–201 | RK4 step |
| 213–216 | Furuta parameters |
| 233 | Physics step |
| 251–256 | Timing setup |
| 284–289 | Absolute deadline advance |
| 291–316 | Physics plus optional PWM noise |
| 321–334 | Arm and pendulum cumulative angles |
| 336–347 | Jitter and missing pulses |
| 349–353 | Encoder spikes |
| 354–366 | Z detection |
| 372–385 | Jitter measurement |
| 387–393 | Compensator call or zero command |
| 395–403 | Telemetry |
| 404–408 | Bus and counter reset |
| 411–412 | Absolute sleep |

---

## Appendix D — Build and run summary

These commands are included for orientation only. They describe the existing repository; this document does not change it.

| Task | Command |
|---|---|
| SIL build | `cd models/rotary_inverted_pendulum && make` |
| SIL run | `../../build/furuta/furuta_sim` |
| HIL build | `cd models/rotary_inverted_pendulum && make -f Makefile_HIL` |
| HIL run | `../../build/furuta/furuta_sim_hil` |
| Create PTY bridges | `./scripts/socat_bridges.sh` from the repo root |

Keys while running:

- `S` — connect / enable the compensator.
- `T` — disconnect / disable the compensator.
- `Q` — quit.

The socat bridges must exist before running, and only one model should run at a time. Those operational constraints are documented in the repository README and `AGENTS.md`.

---

*End of document.*
