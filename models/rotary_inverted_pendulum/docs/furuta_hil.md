# MDCS HIL — Host/MCU Split, Packet Flow, and the TinyUSB Wrapper Layer

## How the PC plant, the STM32 control law, and the wrapper code fit together

| Item | Value |
|---|---|
| Reference model | Furuta / rotary inverted pendulum |
| Also covered | Pendulum, flywheel (position and speed), furnace |
| Host plant | `models/rotary_inverted_pendulum/simulator/furuta_sim.c` |
| Host HIL wrapper | `models/rotary_inverted_pendulum/compensator/compensator_hil.c` |
| MCU law | `models/rotary_inverted_pendulum/compensator/compensator_STM32F411.c` |
| Shared firmware | `hil/hil_STM32F4/` |
| Frame definition | `hil/hil_STM32F4/hil_protocol.h` |
| Document type | MarkText-ready Markdown |
| Math delimiters | Single `$` only — no double-`$` blocks |
| Repository changes | Documentation only. No source files were modified. |

> **Family note — the remaining models follow the same logic.** Pendulum, flywheel, and furnace use the identical host/MCU split: the PC keeps the plant and the encoder emulation, the STM32 runs the control law, and the same six-function TinyUSB wrapper carries the bytes. Only the model's compensator file, the number of outputs, and the two payload values change. §8 and §13 map the differences.

> **Companion documents.** `furuta_sim.md` covers the plant, encoder, noise, and timing. `furuta_visualiser.md` covers the Python observers. This document covers the third path: the plant-to-MCU round trip.

---

## 0. Scope — what this document does and does not explain

The USB stack is treated as a **readymade byte pipe**. This document does not explain:

- How TinyUSB parses, serves, and sequences descriptors during enumeration.
- The CDC class implementation inside `tinyusb-master/`.
- The DWC2 host/peripheral controller registers.
- How `tusb_init()` or `tud_task()` work internally.

It does explain, in full:

- Which wrapper functions had to be written so the bare-metal code never includes `tusb.h`.
- Where each wrapper is called from.
- How the six-function wrapper set and the descriptor callbacks form the TinyUSB boundary.
- The exact callback that runs the control law, and the order of operations inside it.
- What the host-side compensator does differently from the SIL compensator.
- What crosses the link, model by model.
- The timing budget and what happens when it is missed.

The interface to the outside world is one sentence: the STM32 enumerates as a CDC device at `/dev/ttyACM0`, and both sides read and write **raw 12-byte records**. Everything below is about the code on either side of that sentence.

---

## 1. The idea in one picture

SIL and HIL run the **same plant**, the **same encoder model**, and the **same 1 kHz loop**. The only thing that moves is the control law.

### 1.1 SIL — everything in one process

```
furuta_sim.c (one process, one thread)
  |
  |  20 kHz
  v
plant RK4 ──> encoder model ──> bus (quadrature edges)
                                  |
                                  |  every 20th step, 1 kHz
                                  v
                            compensator.c
                              decode edges
                              Z-pulse snap
                              velocity
                              LQR / swing-up
                                  |
                                  v
                            duty + direction
                                  |
                                  v
                            motor model ──> plant
```

The law is a C function called inline. Sensor, controller, and actuator share the same address space and the same clock. There is no transport, no timeout, and no protocol.

### 1.2 HIL — the law moves out

```
STM32F411                                PC (furuta_sim_hil)
  |                                        |
  |                                   20 kHz plant
  |                                        |
  |                                   encoder model
  |                                        |
  |                                   compensator_hil.c
  |                                     decode edges
  |                                     Z-pulse snap
  |                                     pack 12 bytes
  |                                        |
  |  <---------  pos1, pos2  --------------+
  |                                        |
  |  run_compensator_cycle_HIL()           |
  |    velocity from pos1, pos2            |
  |    LQR / swing-up                      |
  |    signed volts                        |
  |                                        |
  +---------  out1, out2  ---------------->|
                                           |
                                       clamp, split
                                       duty + direction
                                           |
                                       motor model
                                           |
                                       20 kHz plant
```

The plant does not become real. The motor is still a model, the encoder is still a model, and the physics is still RK4 at 20 kHz. What becomes real is the **control law's execution environment**: a Cortex-M4F at 84 MHz, single-precision FPU, no operating system, no `libm`, and an interrupt-driven transport.

> **The compensator itself is unchanged.** This is the single most important thing to understand about the HIL design. The MCU runs *the same compensator as SIL* — the same equations, the same gains, the same thresholds, the same mode logic — simply brought out of the PC and placed on the target. Nothing is retuned, redesigned, or approximated for the MCU. Every difference described in this document is a mechanical consequence of moving the function: a plant pointer becomes compiled-in constants, a decoded angle becomes a received angle, a duty cycle becomes signed volts. The algorithm does not change.
>
> The one structural exception is the **furnace**, which is a 2-in/2-out MIMO law rather than a scalar one. Its MCU function therefore has a different signature (`_dual`, pointer outputs) even though it carries the same 2×2 gain matrices as its SIL original. §19.7 explains why the shape differs while the relocation principle does not.

### 1.3 Why this is a useful experiment

| Property | SIL | HIL |
|---|---|---|
| Law arithmetic | x86-64 double/SSE, compiler may reassociate | Cortex-M4F single precision |
| Law timing | inline, no transport | inside a USB interrupt |
| Sensor path | decode in the same function | decode on host, law on MCU |
| Actuator path | direct | host clamps and re-scales |
| Failure mode | none | timeout kills the loop |
| Code size | unbounded | flash and RAM limited |
| Debug | `printf` anywhere | USART2 console only |

The value is that the law is exercised under the constraints it will face on real hardware, while the plant stays in a form you can inspect, log, and reset instantly.

---

## 2. The code layers

The design keeps one hard rule: **TinyUSB stays behind exactly two files, and neither of them is application code**.

| Layer | File | Runs on | Includes `tusb.h`? |
|---|---|---|---|
| Plant and loop | `models/<model>/simulator/*_sim.c` | PC | No |
| Host compensator wrapper | `models/<model>/compensator/compensator_hil.c` | PC | No |
| Frame definition | `hil/hil_STM32F4/hil_protocol.h` | Both | No |
| Bare-metal application | `HIL_main.c`, `src/applications.c`, `src/handlers_STM32F411xe.c` | STM32 | No |
| USB adapter | `hil/hil_STM32F4/src/usb_cdc_adapter.c` | STM32 | **Yes** |
| USB descriptors | `hil/hil_STM32F4/src/usb_descriptors.c` | STM32 | **Yes** |

Two files, for two different reasons. The **adapter** calls `tud_*` functions and implements the TinyUSB callbacks, so it needs the stack's API. The **descriptor table** must use TinyUSB's descriptor types and macros (`tusb_desc_device_t`, `TUD_CONFIG_DESCRIPTOR`, `TUD_CDC_DESCRIPTOR`), so it needs the same header. Neither file is part of the control path's application side: `HIL_main.c`, `applications.c`, `handlers_STM32F411xe.c`, and the model law all compile without ever seeing a TinyUSB name.

That boundary is the whole point of the wrapper layer. The application code defines its own integer types, its own `bool`, and its own packet structs. It never sees a TinyUSB type, a TinyUSB header, or a TinyUSB function signature.

### 2.1 Why the bare-metal side cannot just include `tusb.h`

The firmware is built with:

```
-O0 -mcpu=cortex-m4 -g -mthumb -nostartfiles -mhard-float \
-mfpu=fpv4-sp-d16 -fno-exceptions -fno-unwind-tables
```

`-nostartfiles` means there is no C runtime **startup**: no `crt0`, no `__libc_init_array`, no constructor walk, and no syscall layer. It does not mean the linker omits the C library — see §17.2. The project supplies its own:

- `startup_gcc.c` — vector table and reset handler.
- `MDCS_HIL.ld` — linker script.
- `core_initialisation_STM32F411xe.h` — `uint32_t`, `int8_t`, `bool`, and register access macros.

TinyUSB is written for a hosted C environment. Pulling its headers into the application would drag in `<stdint.h>`, `<stdbool.h>`, and `<string.h>` assumptions that conflict with the project's own typedefs. The adapter file is the membrane: it is the one place where both worlds are allowed to meet.

### 2.2 The protocol header as the shared contract

`hil_protocol.h` is deliberately **libc-free**. It uses `unsigned char` for the one-byte fields instead of `uint8_t`, so the same header compiles in the bare-metal firmware and in the host's GCC build without a typedef clash. It provides:

| Item | Definition |
|---|---|
| `HIL_PACKET_SIZE` | 12 |
| Host-to-MCU sync | `0xAA 0x55` |
| MCU-to-host sync | `0x55 0xAA` |
| Commands | `STOP 0x00`, `RUN 0x01`, `RESET 0x02` |
| Status bits | `RUNNING (1 << 0)`, `TIMEOUT (1 << 1)` |
| `HostToMcuPacket` | `sync[2]`, `pos1`, `pos2`, `host_cmd`, `checksum` |
| `McuToHostPacket` | `sync[2]`, `output1`, `output2`, `mcu_status`, `checksum` |
| `hil_calculate_checksum()` | XOR over the first 11 bytes |

Both structs are `__attribute__((packed))`, and two `_Static_assert`s fail the build if either is not exactly 12 bytes. That is the guard against a compiler inserting padding that would silently shift every field.

**The structures, verbatim:**

```c
#pragma pack(push, 1)

/* Host -> MCU: sync(2) + pos1(4) + pos2(4) + cmd(1) + checksum(1) */
typedef struct __attribute__((packed)) {
    unsigned char sync[2];      /* 0xAA 0x55 */
    float         pos1;         /* decoded angle, or T1 for the furnace */
    float         pos2;         /* decoded angle, or T2 for the furnace */
    unsigned char host_cmd;     /* HIL_CMD_* — parsed, then ignored */
    unsigned char checksum;     /* XOR of bytes 0..10 */
} HostToMcuPacket;

/* MCU -> host: sync(2) + out1(4) + out2(4) + status(1) + checksum(1) */
typedef struct __attribute__((packed)) {
    unsigned char sync[2];      /* 0x55 0xAA */
    float         output1;      /* signed volts, or PWM1 */
    float         output2;      /* second output, or pos2 echo */
    unsigned char mcu_status;   /* HIL_STATUS_* */
    unsigned char checksum;     /* XOR of bytes 0..10 */
} McuToHostPacket;

#pragma pack(pop)

_Static_assert(sizeof(HostToMcuPacket) == HIL_PACKET_SIZE,
               "ERROR: HostToMcuPacket must be 12 bytes");
_Static_assert(sizeof(McuToHostPacket) == HIL_PACKET_SIZE,
               "ERROR: McuToHostPacket must be 12 bytes");
```

**Host to MCU, byte by byte:**

| Offset | Size | Field | Encoding |
|---:|---:|---|---|
| 0 | 1 | `sync[0]` | `0xAA` |
| 1 | 1 | `sync[1]` | `0x55` |
| 2 | 4 | `pos1` | IEEE-754 binary32, little-endian |
| 6 | 4 | `pos2` | IEEE-754 binary32, little-endian |
| 10 | 1 | `host_cmd` | `0x00` stop, `0x01` run, `0x02` reset |
| 11 | 1 | `checksum` | XOR of bytes 0–10 |

**MCU to host, byte by byte:**

| Offset | Size | Field | Encoding |
|---:|---:|---|---|
| 0 | 1 | `sync[0]` | `0x55` |
| 1 | 1 | `sync[1]` | `0xAA` |
| 2 | 4 | `output1` | IEEE-754 binary32, little-endian |
| 6 | 4 | `output2` | IEEE-754 binary32, little-endian |
| 10 | 1 | `mcu_status` | `HIL_STATUS_RUNNING` = `0x01`, `HIL_STATUS_TIMEOUT` = `0x02` |
| 11 | 1 | `checksum` | XOR of bytes 0–10 |

The two directions are byte-for-byte symmetric: 2 sync bytes, two 4-byte floats, one flag byte, one checksum byte. The sync patterns are deliberately reversed, so a frame read back in the wrong direction fails the sync check instead of being misparsed.

**Why the packing is declared twice.** `#pragma pack(push, 1)` covers compilers that honour the pragma; `__attribute__((packed))` covers GCC's per-type attribute. Both are present so the layout does not depend on which mechanism the toolchain respects. The `_Static_assert`s are the enforcement: if a future compiler or a header change inserts a pad byte, the build stops instead of producing a frame that fails the host's XOR.

**Two implicit assumptions worth stating.** The format assumes both ends agree on little-endian byte order and on IEEE-754 single precision. The Cortex-M4F is little-endian and uses IEEE-754, and every host the project targets (x86-64 Linux) matches, so the floats travel as raw bytes with no conversion. Neither property is asserted anywhere; they are properties of the platforms, not of the protocol.

Because the header is included by the firmware, all four host compensators, and the lockstep test, a change to the frame layout breaks all of them at compile time rather than at runtime.

---

## 3. The wrapper API

Six functions form the entire interface between the bare-metal application and TinyUSB. Five are implemented in `src/usb_cdc_adapter.c`; the sixth is the hardware bring-up that lives with the other peripheral code.

| Function | Defined in | Called from | What it hides |
|---|---|---|---|
| `usb_hardware_init()` | `core_initialisation_STM32F411xe.c` | `HIL_main.c` | GPIO, RCC, NVIC for the USB peripheral |
| `usb_cdc_init()` | `usb_cdc_adapter.c` | `HIL_main.c` | `tusb_init()` |
| `usb_cdc_task()` | `usb_cdc_adapter.c` | `HIL_main.c` idle loop | `tud_task()` |
| `OTG_FS_IRQHandler()` | `usb_cdc_adapter.c` | vector table | `tud_int_handler(0)` |
| `tusb_time_millis_api()` | `usb_cdc_adapter.c` | TinyUSB internals | the missing millisecond timebase |
| `tud_cdc_rx_cb()` | `usb_cdc_adapter.c` | TinyUSB, on receive | the whole control cycle |

### 3.1 How the application sees them

`HIL_main.c` declares the three bridge functions itself, right after its own includes:

```c
/* Bridge function declarations (no tusb.h needed) */
void usb_hardware_init(void);
void usb_cdc_init(void);
void usb_cdc_task(void);
```

There is no `#include "tusb.h"` anywhere in `HIL_main.c`, `applications.c`, or `handlers_STM32F411xe.c`. The application knows three function names and nothing else.

`core_initialisation_STM32F411xe.h` publishes the protocol-level functions instead:

```c
void Write_McuToHostPacket(uint8_t *, float, float, uint8_t);
bool Extract_HostToMcuPacket(const uint8_t *, float *, float *, uint8_t *);
void OTG_FS_IRQHandler(void);
float run_compensator_cycle_HIL(float t1, float t2);
void run_compensator_cycle_HIL_dual(float t1, float t2, float *out1, float *out2);
```

So the application header knows about packets, floats, and the compensator. It does not know about USB.

### 3.2 `usb_hardware_init()`

This is ordinary bare-metal bring-up, not USB protocol:

1. Enable the GPIOA and USB OTG FS clocks in `RCC->AHB1ENR` and `RCC->AHB2ENR`.
2. Put PA11 and PA12 into alternate-function mode, AF10, very-high output speed, no pull.
3. Set NVIC priority 5 for IRQ 67 and enable it in `NVIC->ISER[2]`.

After this call the peripheral can generate interrupts; nothing else about USB is configured here.

### 3.3 `usb_cdc_init()` and `usb_cdc_task()`

```c
void usb_cdc_init(void) { tusb_init(); }
void usb_cdc_task(void) { tud_task(); }
```

Two one-line wrappers. `tusb_init()` starts the stack and the device state machine. `tud_task()` services the stack's deferred work. Both are called from `main()`:

```c
int main(void) {
    PLL_Init_84MHZ();
    initialise_FPU();
    USART2_init();                 /* 115200 debug console */
    TIM3_PWM_Init(prescalar, auto_reload_value, duty_cycle);

    usb_hardware_init();
    usb_cdc_init();

    while (1) {
        asm volatile("wfi");
        usb_cdc_task();
    }
}
```

The idle loop is `wfi` plus `usb_cdc_task()`. There is **no control loop on the MCU**. The MCU sleeps until an interrupt arrives, services the stack, and sleeps again. All control work happens in the receive callback.

One detail: `usb_cdc_init()` ignores `tusb_init()`'s return value. If initialization fails — wrong clock, missing PHY power, a descriptor rejected by the stack — the device simply never enumerates, `tud_inited()` stays false, `tud_task()` returns immediately, and the host waits forever at `hil_serial_open()`. There is no error indication on the board and no diagnostic on the console.

Note what is commented out in `main()`:

```c
//enable_systick();
//configure_user_button();
//configure_EXTI0_PortA0();
```

Those three lines matter later. See §10.

### 3.4 `OTG_FS_IRQHandler()`

```c
void OTG_FS_IRQHandler(void) { tud_int_handler(0); }
```

This is the vector that the NVIC calls when the USB peripheral raises an interrupt. It forwards to TinyUSB with the peripheral index. Everything that follows — enumeration, receive, transmit complete — happens underneath this one call. The application never sees it.

The comment in `HIL_main.c` describes the intent: the core sleeps in `wfi` and wakes "within ~140 ns upon packet arrival". That is the latency claim for the wake-up path, before any protocol work.

### 3.5 `tusb_time_millis_api()`

```c
uint32_t tusb_time_millis_api(void) { return 0; }
```

TinyUSB expects a millisecond timebase from the platform. There is no SysTick running (it is commented out), so this stub returns zero forever. The stack only uses the value for timeouts and deferred scheduling; returning a constant means those timeouts never expire. In practice the CDC data path does not depend on them, but it is a stub, not an implementation.

If you ever enable the SysTick watchdog, this function should be wired to a real millisecond counter at the same time.

---

## 4. The callback that runs the control law

This is the centre of the HIL design. Everything else is plumbing around it.

### 4.1 The chain

```
USB packet arrives
   |
   v
OTG_FS_IRQHandler()                 adapter
   |
   v
tud_int_handler(0)                  TinyUSB
   |
   v
[ TinyUSB CDC receive path ]        hidden
   |
   v
tud_cdc_rx_cb(itf)                  adapter  <-- the application callback
   |
   +-- tud_cdc_available() / tud_cdc_read_char()   byte at a time
   |
   +-- sync state machine: HUNT0 -> HUNT1 -> COLLECT
   |
   +-- Extract_HostToMcuPacket()   verify sync + XOR, copy pos1/pos2/cmd
   |
   +-- hil_watchdog_counter = 0
   |
   +-- run_compensator_cycle_HIL(pos1, pos2)       <-- the model's law
   |      or run_compensator_cycle_HIL_dual(...)
   |
   +-- Write_McuToHostPacket()     fill out1/out2/status, compute XOR
   |
   +-- tud_cdc_write()             queue 12 bytes
       tud_cdc_write_flush()       push them out
```

The law is not called from `main()`. It is not called from a timer. It is called from inside the USB receive interrupt, once per received frame.

### 4.2 The code

```c
void tud_cdc_rx_cb(uint8_t itf) {
    (void) itf;

    while (tud_cdc_available()) {
        uint8_t byte = (uint8_t) tud_cdc_read_char();

        switch (parser_state) {
            case STATE_HUNT_SYNC0:
                if (byte == HIL_HOST_SYNC_BYTE0) {
                    rx_packet[0] = byte;
                    parser_state = STATE_HUNT_SYNC1;
                }
                break;

            case STATE_HUNT_SYNC1:
                if (byte == HIL_HOST_SYNC_BYTE1) {
                    rx_packet[1] = byte;
                    rx_idx = 2;
                    parser_state = STATE_COLLECT_PAYLOAD;
                } else if (byte == HIL_HOST_SYNC_BYTE0) {
                    rx_packet[0] = HIL_HOST_SYNC_BYTE0;
                } else {
                    parser_state = STATE_HUNT_SYNC0;
                }
                break;

            case STATE_COLLECT_PAYLOAD:
                rx_packet[rx_idx++] = byte;

                if (rx_idx == HIL_PACKET_SIZE) {
                    parser_state = STATE_HUNT_SYNC0;

                    float pos1 = 0.0f, pos2 = 0.0f;
                    uint8_t cmd = 0;

                    if (Extract_HostToMcuPacket(rx_packet, &pos1, &pos2, &cmd)) {
                        hil_watchdog_counter = 0;

#ifdef HIL_TWO_OUTPUTS
                        float out1 = 0.0f, out2 = 0.0f;
                        run_compensator_cycle_HIL_dual(pos1, pos2, &out1, &out2);
#else
                        float out1 = run_compensator_cycle_HIL(pos1, pos2);
                        float out2 = pos2;
#endif

                        Write_McuToHostPacket(tx_packet, out1, out2, HIL_STATUS_RUNNING);

                        tud_cdc_write(tx_packet, HIL_PACKET_SIZE);
                        tud_cdc_write_flush();
                    }
                }
                break;
        }
    }
}
```

### 4.3 Six properties worth noticing

**1. The host sets the control rate.** No MCU timer decides when the law runs. The arrival of a valid frame is the clock. If the host sends at 900 Hz, the law runs at 900 Hz. If the host stops, the law stops. The `0.001f` inside the law is an assumption about the host, not a measurement.

**2. The law runs in interrupt context.** There is no RTOS, no task, no scheduler. The compensator executes with interrupts at their current priority. A long law delays everything else on the MCU. All the laws here are a few dozen multiply-adds, so this is fine; a heavy filter or a `printf` would not be.

**3. Byte-at-a-time parsing.** `tud_cdc_read_char()` returns one byte per call. The state machine means the callback tolerates a frame split across several USB transfers, and it re-synchronises if a byte is lost. It does not tolerate a corrupted byte after the sync: that frame reaches `Extract_HostToMcuPacket`, fails the XOR, and is dropped.

**4. A bad frame produces no response.** If the sync or checksum fails, the code simply does not reply. The host is left polling, times out after 3 ms, and shuts the loop down. There is no negative acknowledgement and no retry.

**5. The response echoes `pos2` for single-output models.** `out2 = pos2` is the default. Furuta and pendulum use it as a pendulum-angle echo. Flywheel sends `0` in `pos2`, so the echo is `0`. Furnace overrides the whole path with `HIL_TWO_OUTPUTS`.

**6. `cmd` is parsed and discarded.** `Extract_HostToMcuPacket` writes the command byte into `cmd`, and the callback never looks at it. `HIL_CMD_STOP` and `HIL_CMD_RESET` have no effect on the firmware. Stopping means "stop sending", not "send STOP".

**7. The packet buffers are 4-byte aligned.** `rx_packet` and `tx_packet` are declared `__attribute__((aligned(4)))`, on the stated grounds of 32-bit DMA bus-master compliance. The full-speed OTG core here copies through the CPU rather than DMAing these buffers, so the alignment is precautionary rather than required — but it costs nothing and survives a future switch to a DMA-enabled path.

**8. The transmit return value is ignored.** `tud_cdc_write()` returns the number of bytes accepted. The callback ignores it and calls `tud_cdc_write_flush()` regardless. If the 64-byte TX FIFO were full, the frame would be silently truncated, the host would see a bad checksum, and the run would end with `CONNECTION ERROR`. At 12 bytes per millisecond the FIFO cannot fill in normal operation, so the unchecked return is a latent flaw rather than an active one.

---

## 5. The framing helpers

These live in `src/applications.c`, not in the adapter. They are protocol, not transport, so they stay on the bare-metal side of the membrane.

### 5.1 `Extract_HostToMcuPacket`

```c
bool Extract_HostToMcuPacket(const uint8_t *raw_buf,
                             float *pos1_out, float *pos2_out, uint8_t *cmd_out) {
    const HostToMcuPacket *pkt = (const HostToMcuPacket *)raw_buf;

    if (pkt->sync[0] != HIL_HOST_SYNC_BYTE0 ||
        pkt->sync[1] != HIL_HOST_SYNC_BYTE1) {
        return false;
    }

    uint8_t computed_cs = hil_calculate_checksum(raw_buf, HIL_PACKET_SIZE - 1);
    if (computed_cs != pkt->checksum) {
        return false;
    }

    *pos1_out = pkt->pos1;
    *pos2_out = pkt->pos2;
    *cmd_out  = pkt->host_cmd;
    return true;
}
```

Two checks, then three copies. The cast is safe because the struct is packed; the float loads are unaligned but the Cortex-M4 handles them.

The sync is checked twice: once by the state machine before collecting, and once here. That is deliberate redundancy. The state machine can complete a frame on a false sync if the 12 bytes happen to line up; the XOR is what actually rejects it.

### 5.2 `Write_McuToHostPacket`

```c
void Write_McuToHostPacket(uint8_t *tx_buf, float out1, float out2,
                           uint8_t status_flags) {
    McuToHostPacket *pkt = (McuToHostPacket *)tx_buf;

    pkt->sync[0] = HIL_MCU_SYNC_BYTE0;
    pkt->sync[1] = HIL_MCU_SYNC_BYTE1;
    pkt->output1 = out1;
    pkt->output2 = out2;
    pkt->mcu_status = status_flags;

    pkt->checksum = hil_calculate_checksum(tx_buf, HIL_PACKET_SIZE - 1);
}
```

Note the order: the checksum is computed **after** every other field is written, over the same buffer that is about to be transmitted. There is no separate staging copy to get out of step.

### 5.3 The checksum

```c
static inline unsigned char hil_calculate_checksum(const unsigned char *buf,
                                                   unsigned len) {
    unsigned char cs = 0;
    for (unsigned i = 0; i < len; i++) cs ^= buf[i];
    return cs;
}
```

A plain byte-wise XOR. It detects any single-byte error and any odd number of bit flips. It does **not** detect two bytes swapping, a burst with an even number of bit errors, or a frame that is a valid frame from a different moment. For a short USB bulk link inside a shielded cable, that is a reasonable trade: it is cheap, branch-free, and catches the realistic failure (a dropped or duplicated byte shifting the frame).

`len` is always `HIL_PACKET_SIZE - 1`, so the checksum byte itself is excluded. Both sides use the same helper, from the same header, so they cannot disagree.

---

## 6. The host-side wrapper

Each model ships two compensator files:

| File | Used by | Contents |
|---|---|---|
| `compensator.c` | SIL `Makefile` | decoder, Z-snap, velocity, full law, duty |
| `compensator_hil.c` | `Makefile_HIL` | decoder, Z-snap, transport, clamp, duty |

Both export the **same function name and signature**:

```c
float run_compensator_cycle(EncoderBus *bus, ModelParams *p, int *motor_dir);
```

The simulator calls `run_compensator_cycle(...)` and does not know which one it got. The build decides. That is the seam: `Makefile` compiles `compensator.c`, `Makefile_HIL` compiles `compensator_hil.c`, and the simulator source is identical.

For the furnace the shared name is `run_thermal_compensator_cycle(measured_T1, measured_T2, &p, &u1, &u2)`, with the same substitution.

### 6.1 `hil_serial_open()`

The port is opened once at startup and again on demand:

```c
static int hil_serial_open(void) {
    if (serial_fd >= 0) { close(serial_fd); serial_fd = -1; }

    int retries = 20;
    while (retries-- > 0) {
        serial_fd = open(MDCS_HIL_PORT, O_RDWR | O_NOCTTY | O_NONBLOCK);
        if (serial_fd >= 0) {
            struct termios tty;
            if (tcgetattr(serial_fd, &tty) == 0) {
                cfmakeraw(&tty);
                cfsetispeed(&tty, B921600);
                cfsetospeed(&tty, B921600);
                tcsetattr(serial_fd, TCSANOW, &tty);
                return 0;
            }
            close(serial_fd);
            serial_fd = -1;
        }
        usleep(250000);
    }
    return -1;
}
```

Points to note:

- **20 retries at 250 ms is a 5 s window.** If the board has not enumerated by then, the host gives up. In `furuta_sim.c` this is fatal: `hil_serial_open()` failing in `main()` returns 1 and the process exits. In the flywheel it is non-fatal and you can press `S` later.
- **`O_NONBLOCK` is set on the file descriptor.** The later `poll()` provides the wait; the descriptor itself never blocks.
- **`cfmakeraw` + `B921600` is a formality on CDC.** A USB CDC ACM device does not clock bits at 921600. The kernel accepts the termios request, the device ignores it, and the actual transfer rate is the USB Full-Speed bulk rate (up to 1 MB/s). The number is copied from the UART design and kept for compatibility.
- **There is no `tcflush` after opening.** Any stale bytes in the kernel buffer from a previous session are read by the first `read()` and rejected by the checksum. One wasted cycle, not a hang.

The symbol comes from `mdcs_config.h`, which is generated from `framework/common/mdcs_config.h`:

```c
#define MDCS_HIL_PORT   "/dev/ttyACM0"
#define MDCS_HIL_BAUD   921600
```

### 6.2 The exchange

Furuta's host wrapper, stripped to the essentials:

```c
if (serial_fd >= 0) {
    HostToMcuPacket tx_pkt;
    tx_pkt.sync[0]  = HIL_HOST_SYNC_BYTE0;
    tx_pkt.sync[1]  = HIL_HOST_SYNC_BYTE1;
    tx_pkt.pos1     = t1;
    tx_pkt.pos2     = t2;
    tx_pkt.host_cmd = HIL_CMD_RUN;
    tx_pkt.checksum = hil_calculate_checksum((const unsigned char *)&tx_pkt,
                                             HIL_PACKET_SIZE - 1);

    ssize_t written = write(serial_fd, &tx_pkt, sizeof(HostToMcuPacket));
    if (written != (ssize_t)sizeof(HostToMcuPacket)) {
        simulation_shutdown();
        return 0.0f;
    }

    struct pollfd pfd = { .fd = serial_fd, .events = POLLIN };
    int ret = poll(&pfd, 1, 3);                 /* 3 ms timeout */
    if (ret <= 0 || !(pfd.revents & POLLIN)) {
        simulation_shutdown();
        return 0.0f;
    }

    McuToHostPacket rx_pkt;
    ssize_t bytes_read = read(serial_fd, &rx_pkt, sizeof(McuToHostPacket));
    if (bytes_read != (ssize_t)sizeof(McuToHostPacket)) {
        simulation_shutdown();
        return 0.0f;
    }

    uint8_t rx_chk = hil_calculate_checksum((const unsigned char *)&rx_pkt,
                                            HIL_PACKET_SIZE - 1);
    if (rx_pkt.sync[0] != HIL_MCU_SYNC_BYTE0 ||
        rx_pkt.sync[1] != HIL_MCU_SYNC_BYTE1 ||
        rx_pkt.checksum != rx_chk) {
        simulation_shutdown();
        return 0.0f;
    }

    rx_pos1 = rx_pkt.output1;
    rx_pos2 = rx_pkt.output2;
}
```

Five properties:

1. **The write is a single 12-byte `write()`.** On a non-blocking descriptor, a short write is treated as fatal. That is the correct conservative choice: a partial frame would desynchronise the MCU parser for the next frame.
2. **The poll timeout is 3 ms.** That is three control periods. A single missed response does not degrade the loop; it ends it. This is a liveness detector, not a latency budget.
3. **The read is a single 12-byte `read()`.** If the kernel returns fewer bytes, the code treats it as fatal. With `poll()` having signalled readable and a 12-byte record, a short read is genuinely abnormal.
4. **Validation is sync plus XOR.** No sequence number, no timestamp, no length. A delayed response from the previous cycle would pass all three checks and be applied as if it were current. In practice the request/response pairing is enforced by the single outstanding frame, so a stale response cannot accumulate.
5. **The result is clamped and split.**

```c
if (rx_pos1 > p->Vmax)  rx_pos1 = p->Vmax;
if (rx_pos1 < -p->Vmax) rx_pos1 = -p->Vmax;

*motor_dir = (rx_pos1 >= 0) ? 1 : -1;
return fabsf(rx_pos1) / p->Vmax;
```

The MCU sends **signed volts**. The simulator wants **duty in $[0, 1]$ plus a direction**, because its motor model applies a dead zone and a direction. The wrapper converts between the two interfaces.

### 6.3 `simulation_shutdown()`

```c
static void simulation_shutdown(void) {
    printf("CONNECTION ERROR >> COMPENSATOR DISCONNECTED PRESS 'S' TO RESTART SIMULATION\n");
    if (serial_fd >= 0) { close(serial_fd); serial_fd = -1; }
    runloop = false;
}
```

Three effects, in order:

1. Print a message on the host console.
2. Close the descriptor and set it to `-1`. This is what makes the next `S` press reopen the port rather than reuse a dead one.
3. Clear `runloop`, a global owned by the simulator. That stops the compensator from being called and forces `pwm = 0` on the next 1 kHz boundary.

The wrapper reaching into the simulator's global is a deliberate coupling. It is how a transport failure becomes a safe actuator command. The alternative — returning an error code — would require changing the shared signature and therefore every call site.

### 6.4 What the plant keeps doing after a shutdown

This is easy to miss. Clearing `runloop` does **not** stop the physics:

```c
if (runloop == true) {
    pwm = run_compensator_cycle(&bus, &p, &dir);
} else if (runloop == false) {
    pwm = 0;
}
```

The 20 kHz block above this runs unconditionally. So after a `CONNECTION ERROR` the pendulum keeps swinging, the arm keeps coasting, and the furnace keeps cooling. The display keeps updating. Only the control effort is gone.

That matters for recovery, because the MCU's `t1_prev` and `t2_prev` are frozen at the moment of the failure. See §11.3.

---

## 7. SIL versus HIL — the actual difference in the compensator

This is the part that is easiest to get wrong when reading the tree, because the two files have the same name, the same signature, and the same first thirty lines.

### 7.1 Side by side

| Stage | SIL `compensator.c` | HIL host `compensator_hil.c` | HIL MCU `compensator_STM32F411.c` |
|---|---|---|---|
| Decode 20 quadrature samples | Yes | Yes | No |
| Z-pulse snap | Yes | Yes | No |
| Count to radians | Yes | Yes | No |
| Velocity by finite difference | Yes | **No** | Yes |
| LQR / swing-up / LQI law | Yes | **No** | Yes |
| Gains | Host constants | — | MCU constants |
| Saturation | `p->Vmax` | `p->Vmax` after reply | own `VMAX` |
| Output | duty + direction | duty + direction | signed volts |
| Drive TIM3 PWM | No | No | Yes |
| Knows about `serial_fd` | No | Yes | No |

The host HIL wrapper is a **sensor gateway and actuator translator**. It contains no control law at all. The `extern int serial_fd`, the packet build, the poll, the checksum, and the clamp are the whole file.

This table is written for the three SISO models. The furnace keeps the same division of labour but has a different function shape because it is 2-in/2-out MIMO: `run_thermal_compensator_cycle` on the host and `run_compensator_cycle_HIL_dual` on the MCU, with pointer outputs instead of a single return value. §19.7 covers that variation.

### 7.2 Where the law actually lives

Furuta's MCU file:

```c
float run_compensator_cycle_HIL(float t1, float t2) {
    float d1 = (t1 - t1_prev) / 0.001f;
    float d2 = (t2 - t2_prev) / 0.001f;
    t1_prev = t1;
    t2_prev = t2;

    float angle_err = t2 - PI;
    wrap_angle(&angle_err);
    float u = 0;

    if (fabsf(angle_err) < 0.45f) {
        float k1 = -101.01f, k2 = -12.41f, k3 = 10.00f, k4 = 7.33f;
        u = (k1 * angle_err) + (k2 * d2) + (k3 * t1) + (k4 * d1);
        if (fabsf(angle_err) < 0.03f) u *= 0.7f;
    } else {
        float swing_volts = Vmax * 0.85f;
        if (fabsf(d2) < 0.5f) {
            u = (t1 > 0) ? -swing_volts : swing_volts;
        } else {
            u = (d2 > 0) ? -swing_volts : swing_volts;
        }
        u -= 12.0f * t1;
    }

    if (u >  Vmax) u =  Vmax;
    if (u < -Vmax) u = -Vmax;

    TIM3_Set_DutyCycle((fabsf(u) / Vmax) * 999U);
    return u;
}
```

Compare with the SIL `compensator.c`. Apart from the decode block and the `p->` prefixes, the arithmetic is **the same law**. That is the design intent: the compensator is not rewritten for the MCU, it is brought out to it. The equations, gains, thresholds, mode selection, softening, and saturation limits are the same statements; only the surrounding code differs.

### 7.3 The four real differences — all mechanical

None of these change what the law computes. Each changes what the law reads or writes.

**1. The MCU does not decode.** It receives an angle that the host already decoded, snapped, and converted. Encoder quantisation, missing pulses, spikes, and Z-snapping all happen on the host. The MCU sees the *result*, not the edges. So HIL exercises the law, not the codec.

**2. The MCU differentiates.** The host sends position only. The MCU computes `d = (t - t_prev) / 0.001f`. This is the same finite difference the SIL law uses, but the numerator now crosses a USB link. Any jitter in arrival time does not change the divisor, so a late packet under-reports velocity and an early one over-reports it.

**3. `Vmax` is duplicated.** The host clamps with `p->Vmax`, which comes from the plant parameters. The MCU clamps with its own `#define VMAX 12.0f`. If someone changes the plant's `Vmax` to 9 V and forgets the MCU, the MCU will still command up to 12 V, the host will clip it to 9, and the law's saturation behaviour will no longer match SIL.

**4. The gains are duplicated.** The SIL file and the MCU file each carry their own copy of `k1..k4`. Nothing checks that they agree. A gain retune in one file silently produces a different controller in the other mode. The furnace host wrapper is explicit about this:

```c
(void)p; /* Host-side HIL: gains live on the MCU, parameters unused here */
```

That comment is the honest description of the whole host-side HIL layer.

### 7.4 Leftovers from the copy

The furuta host wrapper still defines:

```c
static void wrap_angle(float *a) {
    while (*a >  M_PI) *a -= 2.0f * M_PI;
    while (*a < -M_PI) *a += 2.0f * M_PI;
}
```

and never calls it. In the SIL file the same helper wraps `angle_err`; in the HIL file that job moved to the MCU. The function is dead code kept from the copy. The `t1_prev`/`t2_prev` statics are also declared in the host wrapper and never used, because velocity moved to the MCU.

Harmless, but it is the kind of thing that makes a reader think the host is still doing control.

---

## 8. What crosses the link, model by model

Only **sensor values** go up. Only **actuator commands** come down. No velocities, no states, no setpoints, no gains.

| Model | `pos1` | `pos2` | `output1` | `output2` | MCU law |
|---|---|---|---|---|---|
| Furuta | arm angle, $\pm\pi$ | pendulum angle, $\pm\pi$ | signed volts | echo of `pos2` | LQR + swing-up |
| Pendulum | pendulum angle, $\pm\pi$ | 0 | signed volts | echo of `pos2` = 0 | LQR + integral, energy swing-up |
| Flywheel | flywheel angle, $\pm\pi$ | 0 | signed volts | echo of `pos2` = 0 | position LQI or speed PI |
| Furnace | $T_1$, °C | $T_2$, °C | PWM 1, $[0,1]$ | PWM 2, $[0,1]$ | 2×2 LQI |

### 8.1 Why the MCU differentiates instead of receiving velocity

Three reasons:

1. **It keeps the frame at 12 bytes.** Two floats fit; four would not.
2. **It moves the differentiation to the place where it belongs.** On real hardware the encoder is wired to the MCU, so the MCU would compute velocity from counts anyway. Sending position-only makes the HIL law structurally identical to the eventual embedded law.
3. **It makes the link's timing assumption explicit.** The MCU divides by `0.001f`. If the host is not exactly 1 kHz, the velocity is wrong, and the wrongness is visible in the behaviour rather than hidden in a host-computed number.

The cost is that the derivative is now taken across a transport. On the host, the sample interval is the control boundary; across USB, the *arrival* interval varies by tens of microseconds even when the send interval is perfect. A pure differentiator amplifies that jitter. The pendulum and flywheel laws add a first-order filter:

```c
d_filt = (0.80f * d_filt) + (0.20f * d_raw);
```

The furuta law does not filter. That is a deliberate difference, not an oversight: the furuta gains were tuned against the unfiltered derivative on the host, and adding a filter on the MCU would break SIL/HIL parity.

### 8.2 The $\pm\pi$ wrap seam

The 4096-count decoder normalises its count to $[-2048, 2047]$, so every angle it produces is in $[-\pi, \pi)$. That is true in SIL and HIL alike. The difference is that in HIL the wrapped angle is the **only** representation the MCU ever sees.

If the angle crosses the seam between two samples, the raw difference is:

$\Delta\theta \approx -2\pi$

and the MCU's unfiltered derivative becomes:

$\dot\theta = \dfrac{-2\pi}{0.001} \approx -6283\ \mathrm{rad/s}$

For one cycle, the velocity term dominates the law and the output saturates.

Which models are exposed:

| Model | Host sends | MCU derivative | Seam handled? |
|---|---|---|---|
| Furuta | wrapped $\pm\pi$ | `(t1 - t1_prev)/0.001` | **No** |
| Pendulum | wrapped $\pm\pi$ | `(t1 - t_prev)/0.001` | **No** |
| Flywheel | wrapped $\pm\pi$ | `wrap_pi(t1 - theta_prev)/0.001` | **Yes** |
| Furnace | temperatures | none | Not applicable |

The flywheel is the only one that unwraps the delta:

```c
float d_theta = wrap_pi(t1 - theta_prev);
theta_prev = t1;
float d_raw = d_theta / 0.001f;
```

For the furuta the seam sits at $\theta_2 = \pi$, which is **the balance point**. The controller's angle error handles it — `angle_err = t2 - PI` is wrapped — but the velocity term does not. A pendulum hovering at upright with a fraction of a degree of noise will cross the seam repeatedly, and each crossing produces a one-cycle saturation kick. This is present in SIL as well, because the SIL law uses the same wrapped `t2`; HIL does not create the bug, it only makes it easier to attribute.

The fix, if you ever want one, is one line in the MCU law:

```c
float d2 = wrap_angle(t2 - t2_prev) / 0.001f;
```

and the same in the SIL compensator, so the two stay in parity.

### 8.3 `output2` is mostly an echo

For single-output models the adapter sets `out2 = pos2`. That costs nothing and gives the host a way to verify that the MCU received the frame it thinks it sent. None of the current host wrappers check it. Furuta reads it into `rx_pos2` and never uses it. The furnace is the exception: `HIL_TWO_OUTPUTS` replaces the default with a genuine second command.

---

## 9. Timing

### 9.1 The nominal budget

| Segment | Nominal | Notes |
|---|---:|---|
| Control period | 1.000 ms | 20 plant steps of 50 µs |
| Host wrapper compute | a few µs | decode 20 edges, pack, checksum |
| USB write + MCU wake | ~0.1 ms | interrupt-driven |
| MCU law | ~10 µs | a few dozen FPU operations |
| USB reply + host wake | ~0.1 ms | |
| **Measured round trip** | **~0.4 ms** | 0.32–0.50 ms observed on the bench |
| Slack before deadline | ~0.6 ms | |
| Host poll timeout | 3 ms | 3× the period |
| Lockstep test timeout | 5 ms | test harness only |

The measured 0.4 ms leaves roughly 60% of the period unused. That is workable but not generous. Anything that adds latency — a hub, a busy host, a debugger, a second CDC read — eats into it.

### 9.2 What happens when the round trip overruns

The host loop uses absolute deadlines:

```c
next_step.tv_nsec += 50000;
if (next_step.tv_nsec >= 1000000000L) { next_step.tv_nsec -= 1000000000L; next_step.tv_sec++; }
...
clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next_step, NULL);
```

If the 1 kHz block takes 0.4 ms, eight 50 µs deadlines pass while it is blocked. The next eight `clock_nanosleep` calls return immediately, and the plant integrates eight steps back-to-back. The mean rate stays correct — absolute deadlines do not accumulate error — but the instantaneous rate is a burst followed by a quiet stretch.

Two consequences:

1. **The plant's time is right on average, wrong locally.** A controller that assumes uniform sampling sees a burst of eight samples at one instant and then none for 0.4 ms. The physics is still RK4 at 50 µs, so the integration is accurate; the *sampling* is not uniform.
2. **The jitter alert will fire.** `last_comp_time` is sampled at the top of the 1 kHz block, before the wrapper runs. The next block's elapsed time therefore includes the previous round trip. At 0.4 ms it lands near 1.0 ms and stays quiet; at 0.7 ms it exceeds the 1.05 ms threshold and prints `Timing Jitter Alert`. In HIL, that alert is a link-latency indicator as much as a scheduling one.

### 9.3 The timeout is a liveness check, not a deadline

The 3 ms `poll` is three periods. A single dropped response does not produce a retry or a degraded mode; it calls `simulation_shutdown()`, closes the port, and stops the compensator. The design chooses a clean stop over a partial loop.

That is defensible for a bench tool: a control law running on stale data is worse than no control law. It does mean that a transient USB hiccup costs you the run.

### 9.4 Where the time actually goes

The dominant terms are not the law. They are:

- **Host scheduling.** The wrapper runs in the simulator thread, which is also doing 20 kHz physics. If the desktop preempts it, the packet is late before it is even written.
- **USB frame quantisation.** Full-Speed USB schedules transfers in 1 ms frames. A 12-byte bulk transfer can wait for the next frame depending on the host controller's arbitration. That alone can add up to ~1 ms, which is why 0.4 ms is a good result and 1.2 ms is entirely possible on a loaded machine.
- **The consumer's wake-up.** The host is in `poll()`, so it wakes promptly. The MCU is in `wfi`, so it wakes promptly. Neither side adds an event-loop delay.

That is why the same firmware can measure 0.4 ms on an idle laptop and stutter when a browser is compiling in the background.

---

## 10. The safety layer that exists but is not running

The firmware source contains a complete failsafe design. Almost none of it is active in the current build. This matters because a reader who sees `hil_watchdog_counter` and `HIL_STATUS_TIMEOUT` will assume they are protecting the loop.

### 10.1 What is declared

| Symbol | Declared in | Intended role |
|---|---|---|
| `hil_watchdog_counter` | `HIL_main.c` | counts SysTick ticks since the last valid frame |
| `compensator_enabled` | `HIL_main.c` | 1 = law may run, 0 = powered down |
| `compensator_synced` | `HIL_main.c` | forces a re-sync after a timeout to avoid a velocity spike |
| `HIL_STATUS_RUNNING` | `hil_protocol.h` | status bit 0, reported to the host |
| `HIL_STATUS_TIMEOUT` | `hil_protocol.h` | status bit 1, reported to the host |

### 10.2 What is actually wired

`HIL_main.c`:

```c
//enable_systick();
//configure_user_button();
//configure_EXTI0_PortA0();
```

All three are commented out. Therefore:

- **SysTick never fires.** `SysTick_Handler` — the only place that increments `hil_watchdog_counter` and the only place that could trip the failsafe — never runs. The counter is written to zero on every valid frame and never advances. The 5 ms timeout can never trigger.
- **PA0 is never configured.** The user button is not an input. `EXTI0_Handler` is linked but unreachable.
- **`compensator_enabled` is never read.** No code path consults it.
- **`compensator_synced` is never read.** The comment says it prevents a velocity spike on resume; nothing implements that.

And in the adapter:

```c
Write_McuToHostPacket(tx_packet, out1, out2, HIL_STATUS_RUNNING);
```

The status byte is a constant `0x01`. It does not reflect the button, the watchdog, or the command. `HIL_STATUS_TIMEOUT` is defined and never set. The host reads `rx_pkt.mcu_status` into a local `status` and never uses it.

### 10.3 The command byte is inert

`Extract_HostToMcuPacket` returns `cmd`, and the callback discards it:

```c
uint8_t cmd = 0;
if (Extract_HostToMcuPacket(rx_packet, &pos1, &pos2, &cmd)) {
    hil_watchdog_counter = 0;
    ...
}
```

`HIL_CMD_STOP`, `HIL_CMD_RUN`, and `HIL_CMD_RESET` have identical effects: none. The host always sends `HIL_CMD_RUN`. The only way to stop the MCU is to stop sending frames.

### 10.4 What that means in practice

| Protection you might assume | Reality |
|---|---|
| MCU stops the motor if the host dies | It stops receiving, so it stops computing, so the last command simply persists. There is no motor in the loop, so nothing spins — but on real hardware this would be a runaway. |
| Status byte reports a fault | Always `0x01`. |
| STOP command halts the law | Ignored. |
| Resume is bumpless | Not implemented; see §11.3. |
| PA0 can enable/disable | Not configured. |

The host-side 3 ms timeout is the **only** active liveness mechanism. It lives on the PC, not the MCU.

### 10.5 Dead buffers

`HIL_main.c` also allocates:

```c
uint8_t rx_dma_buffer[HIL_PACKET_SIZE] __attribute__((aligned(4)));
uint8_t tx_dma_buffer[HIL_PACKET_SIZE] __attribute__((aligned(4)));
```

with the comment "With USB implementation these buffers are unused as the USB handles this logic in usb_cdc_adapter.c". They are leftovers from the USART/DMA transport. They still consume 24 bytes of RAM and appear in the map file.

---

## 11. Failure modes and recovery

### 11.1 No device at startup

`hil_serial_open()` retries 20 times at 250 ms. If `/dev/ttyACM0` never appears:

- Furuta, pendulum, furnace: the host binary returns 1 and exits before the main loop.
- Flywheel: the call at startup is non-fatal, the loop runs, and `S` retries.

The usual cause is that the board has not enumerated yet, or `st-flash --reset` left it disconnected. `run_sim.py` waits 3 s and retries the flash without `--reset` when the first attempt fails, which covers most of this.

### 11.2 Disconnect mid-run

Any of these leads to `simulation_shutdown()`:

- `write()` returns a short count.
- `poll()` times out after 3 ms.
- `read()` returns a short count.
- The reply sync bytes are wrong.
- The reply XOR is wrong.

The result is always the same: a console message, a closed descriptor, and `runloop = false`. The plant keeps integrating with `pwm = 0`.

### 11.3 Resume after a disconnect — the velocity spike

This is the sharpest edge in the design.

While `runloop` is false, the host wrapper is not called, so no frames are exchanged and the MCU's `t1_prev` and `t2_prev` stay frozen. The plant, however, keeps moving.

When you press `S`:

1. `hil_serial_open()` succeeds (or reuses the still-open descriptor).
2. `runloop = true`.
3. The next 1 kHz boundary calls the wrapper with the **current** angles.
4. The MCU computes `d = (t_now - t_frozen) / 0.001f`.

The denominator is one control period. The numerator is however far the plant moved during the entire pause. A pendulum that fell from upright through 1 rad during a two-second pause produces:

$\dot\theta_{\text{apparent}} = \dfrac{1.0}{0.001} = 1000\ \mathrm{rad/s}$

The law saturates for one cycle, applies full voltage in the direction of the apparent motion, and then `t_prev` catches up and normal behaviour resumes.

For the furuta the arm term is worse, because `k3 * t1` and `k4 * d1` both act. A single-cycle full-voltage kick is enough to throw the pendulum out of the catch zone.

This is exactly what `compensator_synced` was meant to prevent. The intended design was presumably:

```c
if (!compensator_synced) {
    t1_prev = t1;
    t2_prev = t2;
    compensator_synced = 1;
    return 0.0f;          /* or hold the last output */
}
```

That block does not exist in any of the current laws.

**Practical mitigation:** after a `CONNECTION ERROR`, press `T`, wait for the plant to settle (or restart the simulator), then press `S`. Pressing `S` immediately after a failure is the worst case.

### 11.4 Stale firmware

If `hil_protocol.h` changes and only the host is rebuilt, the MCU still runs the old layout. The sync bytes still match, so the frame is accepted; the float offsets are wrong, so the checksum almost certainly fails; the host sees `CONNECTION ERROR` on the very first frame.

The firmware rules list `.c` sources only, so a header change does not trigger a rebuild automatically. Use:

```
make -B -f Makefile_HIL
```

or delete `MDCS_HIL.out` before building. This is the most common "it worked yesterday" failure in the tree.

### 11.5 Wrong firmware for the model

The shared firmware is model-agnostic; the law is linked in. Flashing the flywheel position law and running the furuta host gives:

- A working link.
- A valid checksum on every frame.
- Completely wrong control, because the flywheel law interprets `pos1` as a flywheel angle and ignores `pos2`.

Nothing detects this. The frame has no model identifier. If the behaviour looks insane but the link statistics are clean, check which `.bin` was flashed.

### 11.6 Two readers on the same device

Opening `/dev/ttyACM0` twice splits the byte stream between the two readers. Each gets fragments, both fail the checksum, and both shut down. Run one HIL host at a time. The same rule applies to the socat PTYs in `furuta_visualiser.md` §1.4.

### 11.7 Summary table

| Symptom | Cause | Recovery |
|---|---|---|
| Host exits immediately | `/dev/ttyACM0` absent for 5 s | Check enumeration, reflash, rerun |
| `CONNECTION ERROR` after a few seconds | Link dropped, timeout, or bad checksum | Press `S`; if it repeats, check the cable and the firmware build |
| `CONNECTION ERROR` on the first frame | Stale firmware or layout mismatch | `make -B -f Makefile_HIL`, reflash |
| Link runs, control is nonsense | Wrong model's firmware flashed | Flash the matching `.bin` |
| Violent kick on resume | Frozen `t_prev` plus moving plant | Let the plant settle before `S` |
| Jitter alert during HIL | Round trip approaching 1 ms | Reduce host load, avoid hubs |
| Status always `0x01` | Hardcoded | Expected; the watchdog is not running |
| `STOP` does nothing | Command byte ignored | Expected |

---

## 12. Build and flash

### 12.1 Two toolchains, one make target

```
cd models/rotary_inverted_pendulum
make -f Makefile_HIL
```

expands to two builds:

**Host** — GCC, `-DHIL_BUILD`, links the simulator, the HIL wrapper, the codec, and `get_keypress`:

```
gcc -Wall -O2 -DHIL_BUILD -I./simulator -I./compensator \
    -I../../framework/transport/codecs -I../../framework/common \
    -I../../hil/hil_STM32F4 \
    simulator/furuta_sim.c \
    compensator/compensator_hil.c \
    ../../framework/transport/codecs/encoder_decoder_logic.c \
    ../../framework/common/get_keypress.c \
    -o ../../build/furuta/furuta_sim_hil -lm
```

**Firmware** — `arm-none-eabi-gcc`, bare metal, with the model's law injected:

```
make -C ../../hil/hil_STM32F4 \
     COMPENSATOR=/abs/path/compensator/compensator_STM32F411.c \
     OUTPUT_DIR=/abs/path/build/furuta
```

The firmware Makefile includes the model's compensator directory, so the law can `#include` its own headers, and compiles the shared sources plus TinyUSB.

### 12.2 The `COMPENSATOR` contract

This is the mechanism that lets one firmware tree serve four models:

| Variable | Set by | Meaning |
|---|---|---|
| `COMPENSATOR` | model `Makefile_HIL` | absolute path to the one model law file |
| `OUTPUT_DIR` | model `Makefile_HIL` | where `.out`, `.bin`, and `output.map` land |
| `EXTRA_CFLAGS` | model `Makefile_HIL` | e.g. `-DHIL_TWO_OUTPUTS` for the furnace |

The shared Makefile errors out if `COMPENSATOR` is empty and the goal is not `clean`, so the firmware cannot be built by accident with no law.

The model's `Makefile_HIL` never invokes the firmware Makefile directly; it passes the three variables and lets the shared file decide the source list.

### 12.3 Outputs

| File | Purpose |
|---|---|
| `build/<model>/<name>_sim_hil` | host binary |
| `build/<model>/MDCS_HIL.out` | ELF with symbols |
| `build/<model>/MDCS_HIL.bin` | raw image for `st-flash` |
| `build/<model>/output.map` | link map, useful for flash/RAM budget |

The furnace and flywheel put these in per-profile subdirectories.

### 12.4 `run_sim.py --hil`

The launcher does:

1. `make -f Makefile_HIL` (host + firmware, always rebuilt).
2. Check `st-flash` exists; if not, print install instructions and exit.
3. `st-info --probe`; if no target, print wiring instructions and exit.
4. `st-flash --reset write MDCS_HIL.bin 0x08000000`.
5. If the flash returns non-zero, wait 3 s and retry without `--reset`.
6. Create the socat bridges if the four PTY paths are missing.
7. Start the host binary.
8. Start both visualisers.
9. On Ctrl+C, terminate children and `pkill -9 socat`.

Step 4 can disconnect USB when `--reset` reboots the board. That is why step 5 exists and why `hil_serial_open` retries for 5 s.

### 12.5 Manual flash

```
st-flash --reset write build/furuta/MDCS_HIL.bin 0x08000000
```

Then run the host binary directly. This is the path to use when you want to keep the board flashed across host rebuilds, or when you are testing a law change on the MCU without rebuilding the host.

---

## 13. Adding a new model — the wrapper contract

1. **Write the MCU law.** One function with the exact signature:
   - single output: `float run_compensator_cycle_HIL(float t1, float t2);`
   - dual output: `void run_compensator_cycle_HIL_dual(float t1, float t2, float *out1, float *out2);`
2. **Stay float-only.** No `double`, no `M_PI` (it is a `double` in `math.h`), no unsuffixed decimal literals, no `libm` calls. The firmware links without `libm` and uses the single-precision FPU.
3. **Call no USB function.** The law is linked into the adapter's call site; it must not include `tusb.h` or call `tud_*`.
4. **Add the file path to `Makefile_HIL`** as `MCU_COMPENSATOR`, and pass it as `COMPENSATOR`.
5. **Write the host wrapper** with the same signature as the model's SIL compensator, so the simulator source does not change.
6. **Keep the gains in sync.** Today this is manual. The safest pattern is a comment in both files naming the other, plus a single test that runs both laws on the same input vector and compares the output.
7. **Decide the wrap convention.** If you send a wrapped angle, unwrap the delta before dividing by `0.001f`. The flywheel does; furuta and pendulum do not.
8. **Decide the `Vmax` ownership.** Either the host sends it once (a new command) or both sides read it from one generated header. Do not keep two independent constants.
9. **Run the lockstep test** (`hil/hil_STM32F4/test/host_HIL_test.c`) before running the plant. It checks sync, checksum, NaN, and range over 1000 cycles without any control law in the way.
10. **Test the disconnect path.** Unplug the board mid-run, confirm `CONNECTION ERROR`, replug, press `S`, and watch for the resume spike.

---

## 14. Why this split, and what it costs

### 14.1 What it buys

- **The law runs on the target.** Same core, same FPU, same compiler, same absence of `libm`. Arithmetic differences that only appear on Cortex-M4 show up here.
- **The plant stays inspectable.** Double-precision RK4, noise injection, Z-pulse logic, and telemetry all remain on the host, where you can log and change them.
- **One plant, two laws.** The same `furuta_sim.c` supports SIL and HIL through a link-time substitution. There is no second simulator to maintain.
- **The transport is isolated.** One file knows about USB. Swapping to UART, SPI, or Ethernet would touch the adapter and the host wrapper, not the law.

### 14.2 What it costs

- **Two copies of every law.** The gains, the thresholds, and the saturation limits exist twice. They can drift.
- **A 1 kHz link in the loop.** The control period is now a network deadline. Measured 0.4 ms is fine; 1.1 ms is not.
- **No MCU-side safety.** The watchdog is compiled out, the button is not configured, and the command byte is ignored.
- **Derivative noise.** The finite difference now crosses a transport, and only two of the three laws filter it.
- **Reset is manual.** There is no way to reset the MCU's `t_prev` from the host, so a resume is not bumpless.

### 14.3 The honest summary

This is a **bench validation harness**, not a production HIL rig. It is very good at answering "does this law behave the same on the MCU as it does on the PC?" It is not yet good at answering "what happens when the link degrades?" — because a single missed frame ends the run rather than degrading it.

Three changes would move it toward production:

1. Enable SysTick, wire the watchdog, and report `HIL_STATUS_TIMEOUT`.
2. Implement the `compensator_synced` reset so a resume is bumpless.
3. Generate the gains and `Vmax` from one source for both the host and the MCU.

---

## 15. Questions worth confirming

1. **Is the watchdog intentionally disabled?** `enable_systick()` is commented out, so `HIL_STATUS_TIMEOUT` can never be set. If that is deliberate for bring-up, the status bits should be documented as reserved.
2. **Should `host_cmd` be honoured?** Today `STOP`, `RUN`, and `RESET` are indistinguishable. A real `RESET` that clears `t_prev` would fix the resume spike.
3. **Is the furuta/pendulum wrap seam acceptable?** The velocity spike at $\pm\pi$ is one cycle of saturation at the balance point. It exists in SIL too. If it is not visible in practice, it may be harmless; if it is, one `wrap_angle` call fixes it.
4. **Who owns `Vmax`?** The host clamps with `p->Vmax`, the MCU with `12.0f`. Should the MCU receive it, or should both read a generated header?
5. **Are the gains generated or hand-copied?** If hand-copied, how is parity checked after a retune?
6. **Should `output2` echo `pos2`?** It is currently unused by every host wrapper. It could carry a sequence number or a status mirror instead.
7. **Is the 3 ms timeout right?** It is three periods. A two-period timeout would fail faster; a five-period timeout would tolerate one hiccup. Three is a compromise that currently means "fail on the first stall".
8. **Should the host send velocity as well?** It would halve the MCU's sensitivity to arrival jitter, at the cost of a larger frame and a second definition of the derivative.

---

## 16. The MCU firmware in detail

The wrapper section explained the boundary. This section explains what is on the other side of it: the image that actually runs on the STM32F411.

### 16.1 Source composition

The firmware is six project files plus the model law plus TinyUSB:

| File | Role |
|---|---|
| `HIL_main.c` | `main`, `wfi` idle loop, `TIM3_Set_DutyCycle`, `TIM3_Set_DutyCycle2` |
| `src/startup_gcc.c` | vector table, `ResetISR`, fault handlers |
| `src/core_initialisation_STM32F411xe.c` | PLL, FPU, TIM3, USART2, I2C1, USB GPIO, SysTick, EXTI0 |
| `src/handlers_STM32F411xe.c` | `SysTick_Handler`, `EXTI0_Handler`, `DMA2_Stream5_IRQHandler` |
| `src/applications.c` | `Extract_HostToMcuPacket`, `Write_McuToHostPacket` |
| `src/usb_cdc_adapter.c` | the only TinyUSB consumer; `tud_cdc_rx_cb` |
| `src/usb_descriptors.c` | device identity |
| `src/UART.c` | USART2 polling TX/RX |
| `src/printm.c` | small `printf` |
| model `COMPENSATOR` | the control law |
| `tinyusb-master/src/**` | the vendored stack |

There is no RTOS, no heap, and no C runtime **startup**. Newlib is linked implicitly — the link does not pass `-nostdlib` — but the linker pulls only three of its objects: `memcpy`, `memset`, and `strlen`. There is no `printf`, no `malloc`, no stdio, and no syscall stub in the image. `main()` is called directly from the reset handler.

### 16.2 Boot sequence

The reset vector points at `ResetISR` in `startup_gcc.c`. Before `main()` runs, exactly three things happen:

1. **Copy `.data` from flash to SRAM.** `_etext` is the end of the flash image; `.data` is stored immediately after it and copied to `_data.._edata`.
2. **Zero `.bss`.** `_bss.._ebss` is filled with zero.
3. **Call `main()`.**

Everything else — clocks, FPU, peripherals — is done inside `main()`. Between reset and `PLL_Init_84MHZ()`, the core runs on the internal 16 MHz HSI with the FPU disabled.

**The stack is inside `.bss`.** `startup_gcc.c` reserves it as a static array:

```c
static unsigned long pulStack[256];   /* 1 KiB */
```

and the vector table's initial stack pointer is `pulStack + 256`. Because the array is in `.bss`, zeroing `.bss` also zeroes the region the code is currently using as its stack. The source acknowledges this:

> the .bss zero fill for loop destroys the *pulSrc, *pulDest variables as the stack is part of the .bss section … hence the dst variable is made global here, and forced into the data section

The workaround is that the loop variable `dst` is a global with an initialiser, so it lives in `.data` and survives the zeroing. The loop has no locals, so the zeroing does not corrupt its own state. It works, but it is fragile: adding a local to that loop, or enabling optimisation that spills to the stack, would break it.

There is no `_estack` symbol, no stack canary, and no overflow check. A deep call chain silently corrupts globals.

### 16.3 Vector table

The table is placed in `.isr_vector`, which the linker script puts first, so it lands at `0x08000000`. Most entries are `IntDefaultHandler`, which is an infinite loop.

The entries that matter:

| Vector | Handler | Status |
|---|---|---|
| Reset | `ResetISR` | Active |
| NMI, HardFault | `NmiSR`, `FaultISR` | Infinite loop, no reporting |
| SysTick | `SysTick_Handler` | Linked, never fires |
| EXTI0 | `EXTI0_Handler` | Linked, never fires |
| USB OTG FS (IRQ 67) | `OTG_FS_IRQHandler` | **Active, the control path** |
| DMA2 Stream 5 | `DMA2_Stream5_IRQHandler` | Dead USART1 path |

A hard fault, an NMI, or any unhandled interrupt hangs the core with no output. There is no fault decoder, no LED code, and no reset. If the board goes silent, the first suspicion should be an unexpected interrupt reaching `IntDefaultHandler`.

`DMA2_Stream5_IRQHandler` is a leftover from the USART1 DMA transport. It calls `Extract_HostToMcuPacket`, `Write_McuToHostPacket`, and `USART1_DMA_Send_Packet`, and contains the comment "RUN YOUR 1 KHZ COMPENSATOR CODE HERE". Since `USART1_DMA_RX_Init()` is commented out in `main()`, it never fires. It still costs flash.

### 16.4 Memory map and measured size

`MDCS_HIL.ld`:

| Region | Origin | Length |
|---|---|---|
| FLASH | `0x08000000` | `0x00080000` = 512 KiB |
| SRAM | `0x20000000` | `0x00020000` = 128 KiB |

Sections:

- `.text` holds the vector table, code, read-only data, and ARM exception tables.
- `.data` is linked at its SRAM address but loaded from `_etext` in flash.
- `.bss` is SRAM only.
- There is no `.heap` and no separate stack section.

Measured with `arm-none-eabi-size` on the checked-in builds:

| Model | text | data | bss | Flash image (text + data) | Static SRAM (data + bss) |
|---|---:|---:|---:|---:|---:|
| Furuta | 39,328 | 80 | 2,892 | 39,408 B (38.5 KiB) | 2,972 B (2.9 KiB) |
| Pendulum | 39,328 | 72 | 2,896 | 39,400 B (38.5 KiB) | 2,968 B (2.9 KiB) |
| Flywheel (each profile) | 39,264 | 72 | 2,896 | 39,336 B (38.4 KiB) | 2,968 B (2.9 KiB) |
| Furnace | 39,648 | 72 | 2,900 | 39,720 B (38.8 KiB) | 2,972 B (2.9 KiB) |

As a fraction:

- Flash: about 7.5% of 512 KiB.
- SRAM: about 2.3% of 128 KiB, of which 1 KiB is the stack.

The image is dominated by TinyUSB, not by the control law. The four laws differ by at most 384 bytes of flash and 8 bytes of SRAM. That is why one firmware tree can serve every model with negligible size cost.

The headroom is large, but the budgets are still worth watching: the stack is fixed at 1 KiB, and there is no guard.

### 16.5 Clock tree

`PLL_Init_84MHZ()` configures the standard STM32F411 84 MHz profile:

| Stage | Value | Derivation |
|---|---:|---|
| HSE | 8 MHz | On-board crystal |
| PLL input | 2 MHz | $8 / \mathrm{PLLM}$, `PLLM = 4` |
| VCO | 336 MHz | $2 \times \mathrm{PLLN}$, `PLLN = 168` |
| SYSCLK | 84 MHz | $336 / \mathrm{PLLP}$, `PLLP = 4` |
| USB clock | 48 MHz | $336 / \mathrm{PLLQ}$, `PLLQ = 7` |
| AHB | 84 MHz | `HPRE = /1` |
| APB1 | 42 MHz | `PPRE1 = /2` |
| APB2 | 84 MHz | `PPRE2 = /1` |

Also configured:

- **Flash latency 2 wait states**, with prefetch, instruction cache, and data cache enabled.
- **HSI turned off** after the switch, so the core runs only from HSE plus PLL.

Two consequences matter for the control path:

**TIM3 runs at 84 MHz.** APB1 is 42 MHz, but the timer clock is doubled when the APB prescaler is not 1, so the timer sees 84 MHz. With `PSC = 83` and `ARR = 999`:

$f_{\mathrm{PWM}} = \dfrac{84\ \mathrm{MHz}}{(83+1)(999+1)} = 1\ \mathrm{kHz}$

The PWM period is exactly the control period. That is convenient for a scope, and it means the PWM output visibly tracks the law even though it drives nothing in the simulation.

**USART2 runs at 42 MHz.** The baud register is set to mantissa 22, fraction 13, i.e. $22.8125$:

$\text{baud} = \dfrac{42\ \mathrm{MHz}}{16 \times 22.8125} \approx 115{,}068$

That is 0.11% below 115200, well inside UART tolerance. The console works with any terminal at 115200.

### 16.6 Peripheral bring-up

`main()` initialises, in order:

| Call | What it sets up | Used by |
|---|---|---|
| `PLL_Init_84MHZ()` | clocks and flash latency | everything |
| `initialise_FPU()` | CP10/CP11 access | all float maths |
| `USART2_init()` | PA2/PA3, AF7, 115200 | `printm` |
| `TIM3_PWM_Init(83, 999, 500)` | PA6/PA7, AF2, PWM mode 1, 1 kHz | law visualisation |
| `usb_hardware_init()` | PA11/PA12, AF10, NVIC IRQ 67 | USB |
| `usb_cdc_init()` | TinyUSB device stack | transport |

And **not** initialised:

| Call | State | Consequence |
|---|---|---|
| `enable_systick()` | Commented out | Watchdog inert, `tusb_time_millis_api` stub |
| `configure_user_button()` | Commented out | PA0 not an input |
| `configure_EXTI0_PortA0()` | Commented out | `EXTI0_Handler` unreachable |
| `enable_LEDs()` | Commented out | No LED indication |
| `USART1_init()` | Commented out | No 921600 UART transport |
| `USART1_DMA_RX_Init()` | Commented out | `DMA2_Stream5_IRQHandler` unreachable |
| `I2C1_init()` | Not called | No OLED |

`TIM3_PWM_Init` is called with an initial duty of 500, so both channels start at 50% until the first law execution overwrites `CCR1` and `CCR2`. On a scope that is a 500 µs pulse train at boot.

### 16.7 The FPU and the float-only rule

`initialise_FPU()` is three lines:

```c
uint32_t ENABLECP10CP11 = 0xF << 20;
SCB->CPACR |= ENABLECP10CP11;
asm("DSB");
asm("ISB");
```

That grants access to coprocessors 10 and 11, i.e. the single-precision FPU. Without it, the first `vmul.f32` traps as a UsageFault.

The compiler is invoked with `-mhard-float -mfpu=fpv4-sp-d16`, so `float` arithmetic compiles to `vadd.f32`, `vmul.f32`, `vdiv.f32`, and so on. There is no soft-float library linked, and the link line has no `-lm`.

This is why the firmware rules forbid `double`:

- A `double` operation compiles to a call to `__aeabi_dadd`, `__aeabi_dmul`, and friends.
- Those routines live in `libgcc`, which is linked, so the image would still build.
- But they are slow (tens to hundreds of cycles), they are not what the SIL law does, and they blow the "no libm" budget.

The check is:

```
arm-none-eabi-nm build/<model>/MDCS_HIL.out | grep __aeabi_d
```

An empty result means no double-precision arithmetic. The same check for `__aeabi_f` routines catches accidental soft-float.

Two related traps:

- `M_PI` is a `double` in `math.h`. The laws define their own `PI` as a suffixed float literal.
- An unsuffixed literal like `3.14` is a `double`. Every constant in the laws ends in `f`.

### 16.8 Interrupt priorities

| Interrupt | Priority | Set by |
|---|---:|---|
| SysTick | 4 | `enable_systick()` (not called) |
| USB OTG FS (IRQ 67) | 5 | `usb_hardware_init()` |
| EXTI0 | default | `configure_EXTI0_PortA0()` (not called) |

Priorities are written to the upper four bits of the 8-bit priority field, i.e. `5 << 4`. No priority grouping is configured, so the reset value applies: 7 bits of preemption, 1 bit of subpriority. Lower numbers preempt higher ones.

If SysTick were enabled, it would preempt the USB callback. That is why the watchdog handler is only an increment and a compare: it is designed to be safe inside a control-law ISR.

### 16.9 Where the model law sits in the image

The law is one additional translation unit. The adapter declares it:

```c
float run_compensator_cycle_HIL(float t1, float t2);
```

and calls it. If the model file does not define that symbol, the link fails with an undefined reference. That is the intended contract: the firmware cannot be built without a law.

The law may call `TIM3_Set_DutyCycle` and `TIM3_Set_DutyCycle2`, which are defined in `HIL_main.c`. It may not call `printf` (available via `printm`, but far too slow inside an ISR) and may not call any `tud_*` function.

Because the source list is assembled by the shared Makefile from `COMPENSATOR`, the model makes no other change to the firmware. There is no per-model `#ifdef` in `HIL_main.c`, `applications.c`, or `usb_cdc_adapter.c`. The only conditional in the shared code is `HIL_TWO_OUTPUTS`, and it changes one call site.

---

## 17. The build contract

### 17.1 Flags

```
-O0 -mcpu=cortex-m4 -g -mthumb -nostartfiles -mhard-float \
-mfpu=fpv4-sp-d16 -fno-exceptions -fno-unwind-tables
```

| Flag | Effect |
|---|---|
| `-O0` | No optimisation; predictable single-stepping |
| `-g` | Debug symbols in the `.out`; the `.bin` carries no separate debug section |
| `-mcpu=cortex-m4` | Cortex-M4 instruction set |
| `-mthumb` | Thumb-2 encoding |
| `-nostartfiles` | No `crt0`; `ResetISR` is the entry |
| `-mhard-float` | Float arguments in FPU registers, hardware instructions |
| `-mfpu=fpv4-sp-d16` | Single-precision FPU only, no double |
| `-fno-exceptions` | No unwind tables for C++ exceptions |
| `-fno-unwind-tables` | Smaller image |

`-O0` is worth noting. Every law runs unoptimised. The furuta LQR is about a dozen multiply-adds; at `-O0` that is perhaps 100–200 cycles, still trivial against a 1 ms budget. But a heavier law would feel it, and the timing measured on the bench is not the timing you would ship.

### 17.2 Link

```
arm-none-eabi-gcc ... -T MDCS_HIL.ld -Wl,-Map=output.map -o MDCS_HIL.out
arm-none-eabi-objcopy -O binary MDCS_HIL.out MDCS_HIL.bin
```

No `-lm` and no `-lnosys`, but the link is **not library-free**. `-nostartfiles` suppresses `crt0`, not the default library search, so GCC still links `libc.a` and `libgcc.a` implicitly.

Only three newlib objects survive the archive pull:

| Object | Pulled in by |
|---|---|
| `libc_a-memcpy.o` | `usb_descriptors.c` — copying the UTF-16 string descriptors |
| `libc_a-strlen.o` | `usb_descriptors.c` — measuring the product and serial strings |
| `libc_a-memset.o` | TinyUSB — FIFO and descriptor initialisation |

Everything else in newlib is unreferenced and therefore absent. There is no `printf`, no `malloc`, no file I/O, and no `_sbrk`, `_write`, or `_close`, which is why the "no newlib syscalls" rule still holds: the library is present, but the only members linked are three leaf string routines.

`-lm` is genuinely absent, so `sqrtf`, `sinf`, and `cosf` fail at link time. That is the rule the laws follow, and the furnace's Newton `sqrt_pos` exists for exactly that reason.

The map file is the evidence: `output.map` lists `libc_a-memcpy.o`, `libc_a-strlen.o`, and `libc_a-memset.o`, and no other `libc.a` member.

### 17.3 Source list assembly

The shared Makefile builds:

```
sources = HIL_main.c \
          src/core_initialisation_STM32F411xe.c \
          src/startup_gcc.c \
          src/UART.c \
          src/printm.c \
          src/handlers_STM32F411xe.c \
          src/applications.c \
          src/usb_descriptors.c \
          src/usb_cdc_adapter.c \
          $(COMPENSATOR) \
          $(TINYUSB_ROOT)/src/tusb.c \
          $(TINYUSB_ROOT)/src/common/tusb_fifo.c \
          $(TINYUSB_ROOT)/src/device/usbd.c \
          $(TINYUSB_ROOT)/src/class/cdc/cdc_device.c \
          $(TINYUSB_ROOT)/src/portable/synopsys/dwc2/dcd_dwc2.c \
          $(TINYUSB_ROOT)/src/portable/synopsys/dwc2/dwc2_common.c
```

Only `.c` files. A header change does not trigger a rebuild, which is why `make -B` matters after editing `hil_protocol.h` or any law header.

### 17.4 Verifying an image

| Check | Command | Expected |
|---|---|---|
| No double arithmetic | `arm-none-eabi-nm MDCS_HIL.out \| grep __aeabi_d` | Empty |
| No soft float | `arm-none-eabi-nm MDCS_HIL.out \| grep __aeabi_f` | Empty |
| Law is linked | `arm-none-eabi-nm MDCS_HIL.out \| grep run_compensator` | `T run_compensator_cycle_HIL` |
| No undefined symbols | `arm-none-eabi-nm -u MDCS_HIL.out` | Empty |
| Size | `arm-none-eabi-size MDCS_HIL.out` | ~39 KB text |
| Vector at origin | `arm-none-eabi-objdump -s -j .isr_vector MDCS_HIL.out` | First word is a stack address |

The `-u` check is the one that catches a missing `libm` function before it becomes a runtime fault.

### 17.5 Common build failures

| Error | Cause | Fix |
|---|---|---|
| `COMPENSATOR is not set` | Invoked `hil/` Makefile directly | Build via the model's `Makefile_HIL` |
| `undefined reference to run_compensator_cycle_HIL` | Law file missing or wrong function name | Check `MCU_COMPENSATOR` path and signature |
| `undefined reference to sqrtf` | `libm` call in the law | Write a Newton loop, as the furnace does |
| `__aeabi_dadd` in the map | A `double` slipped in | Add the `f` suffix; use the local `PI` |
| Image runs but no USB | Missing `usb_hardware_init` or wrong clock | Check PLLQ = 7 and the 48 MHz clock |
| Image runs, control does nothing | PA0/EXTI0 or the watchdog assumed | Those are disabled; see §10 |
| Header change ignored | `.c`-only dependency list | `make -B -f Makefile_HIL` |

---

## 18. The debug console, the leftover paths, and the USB stack

### 18.1 `printm`

`src/printm.c` is Georges Menie's small `printf`. It supports `%d`, `%u`, `%x`, `%s`, `%c`, and width/padding, and routes output through `UART_putchar` to USART2. It is polled: `UART_putchar` spins until `TXE` is set.

That makes it safe anywhere, including inside an interrupt, but it costs one character time at 115200, about 87 µs. Printing a 20-character line inside the control callback would consume 1.7 ms and destroy the loop. The current laws do not print.

### 18.2 `src/UART.c`

Contains `USART2_init`, `UART_putchar`, and `UART_getchar`. USART1 and its DMA functions are also declared in the header; the DMA implementation is not part of the active path.

### 18.3 The dead USART1 DMA path

Before USB, the transport was USART1 at 921600 with DMA on both directions. The remains are:

- `USART1_DMA_TX_Init`, `USART1_DMA_RX_Init`, `USART1_DMA_Send_Packet` in `core_initialisation`/`HIL_main`.
- `DMA2_Stream5_IRQHandler` in `handlers`, which parses a frame and triggers a DMA reply.
- `rx_dma_buffer` and `tx_dma_buffer` in `HIL_main.c`, allocated and unused.

None of it runs. It is worth knowing because the handler contains a second, stale copy of the "run the compensator here" idea, and because the buffers show up in the map file as if they were live.

### 18.4 Device and configuration descriptors

`usb_descriptors.c` is the identity half of the USB layer. It supplies three callbacks and no logic of its own.

**Device descriptor**

| Field | Value | Note |
|---|---|---|
| `bcdUSB` | `0x0200` | USB 2.0 |
| `bDeviceClass` | `TUSB_CLASS_MISC` (`0xEF`) | interface association |
| `bDeviceSubClass` | `MISC_SUBCLASS_COMMON` (`0x02`) | |
| `bDeviceProtocol` | `MISC_PROTOCOL_IAD` (`0x01`) | |
| `bMaxPacketSize0` | 64 | control endpoint |
| `idVendor` | `0xCafe` | |
| `idProduct` | `0x4001` | |
| `bcdDevice` | `0x0200` | |
| `iManufacturer` | 1 | `embeddedfreedom.dev` |
| `iProduct` | 2 | `MDCS_HIL` |
| `iSerialNumber` | 3 | `HIL411VET6` |
| `bNumConfigurations` | 1 | |

The `0xEF / 0x02 / 0x01` triad plus an IAD is how a CDC function is presented as a composite device: the association descriptor groups the communication interface and the data interface, so the host binds them as one function instead of two unrelated ones.

**Configuration descriptor**

| Item | Value |
|---|---|
| Interfaces | 2 — CDC control (0), CDC data (1) |
| Notification endpoint | `0x81`, interrupt, 8 bytes |
| Data OUT endpoint | `0x02`, bulk, 64 bytes |
| Data IN endpoint | `0x82`, bulk, 64 bytes |
| Power | 100 mA, bus-powered, no remote wakeup |
| Total length | `TUD_CONFIG_DESC_LEN + TUD_CDC_DESC_LEN` |

The endpoint numbers are fixed by `EPNUM_CDC_NOTIF`, `EPNUM_CDC_OUT`, and `EPNUM_CDC_IN`. They never appear in the application code; the stack resolves them from this table.

**String descriptors**

| Index | String |
|---|---|
| 0 | `0x0409` — English (US) |
| 1 | `embeddedfreedom.dev` |
| 2 | `MDCS_HIL             ` |
| 3 | `HIL411VET6` |
| 4 | `CDC Virtual COM Port` |

Three details:

- The product string is **padded with trailing spaces** to a fixed width. It is cosmetic, but it means the host sees the spaces too.
- `tud_descriptor_string_cb` builds UTF-16 into a static `_desc_str[32]`, clamping to 31 characters. It copies bytes directly into 16-bit units, so it is effectively Latin-1, not general Unicode.
- `langid` is ignored; only the English table is served.

The host sees `cafe:4001` on `/dev/ttyACM0`. That is the only identity the link carries. There is no model name in the descriptor, which is why §11.5 (wrong firmware for the model) is possible.

### 18.5 How TinyUSB was integrated

TinyUSB is consumed as **vendored source**, not as a library. The integration has four parts: a selected subset of the upstream tree, one configuration header, a small set of project-supplied hooks, and the two boundary files named in §2.

#### 18.5.1 What was vendored

`tinyusb-master/` sits at the repo root and contains the complete upstream tree. The firmware Makefile compiles six of its `.c` files and nothing else:

| File | Role |
|---|---|
| `src/tusb.c` | initialisation, port dispatch, weak time API |
| `src/common/tusb_fifo.c` | FIFO shared by CDC and endpoint streams |
| `src/device/usbd.c` | device state machine and event loop |
| `src/class/cdc/cdc_device.c` | CDC-ACM class driver |
| `src/portable/synopsys/dwc2/dcd_dwc2.c` | DWC2 peripheral driver for OTG_FS |
| `src/portable/synopsys/dwc2/dwc2_common.c` | shared DWC2 helpers |

Everything else in the tree is present but **not compiled**: the host stack (`tuh_*`), the other classes, the other MCU ports, the OSAL implementations, the examples, and the tests. That selection is what keeps the image near 39 KB; a build with host support and several classes would be several times larger.

The include path is:

```
-Ihil/hil_STM32F4/include -Ihil/hil_STM32F4 -Itinyusb-master/src -I<dir of COMPENSATOR>
```

so `tusb.h` resolves inside the vendored tree and `tusb_config.h` resolves from the project's own `include/` directory, which is what lets the configuration override the stack defaults.

#### 18.5.2 The configuration header

`include/tusb_config.h` is short and deliberate:

| Define | Value | Meaning |
|---|---|---|
| `CFG_TUSB_MCU` | `OPT_MCU_STM32F4` | selects the DWC2 port and STM32 register definitions |
| `CFG_TUSB_OS` | `OPT_OS_NONE` | bare metal, no RTOS |
| `CFG_TUSB_DEBUG` | 0 | compiles out all stack logging |
| `CFG_TUD_ENABLED` | 1 | device stack only |
| `CFG_TUSB_RHPORT0_MODE` | `OPT_MODE_DEVICE` | port 0 is a device |
| `BOARD_TUD_RHPORT` | 0 | OTG_FS |
| `CFG_TUD_CDC` | 1 | one CDC function |
| `CFG_TUD_MSC/HID/MIDI/VENDOR` | 0 | everything else off |
| `CFG_TUD_ENDPOINT0_SIZE` | 64 | control endpoint |
| `CFG_TUD_CDC_RX_BUFSIZE` | 64 | receive FIFO |
| `CFG_TUD_CDC_TX_BUFSIZE` | 64 | transmit FIFO |
| `CFG_TUD_CDC_EP_BUFSIZE` | 64 | endpoint packet size |

`OPT_OS_NONE` is the defining choice. It tells TinyUSB there is no scheduler, no mutex, and no task, so:

- the stack never blocks and never sleeps;
- its internal event queue is a static array, drained only when `tud_task()` is called;
- `tusb_time_millis_api()` becomes the application's responsibility, because there is no `osal_time_millis()` to fall back on.

`CFG_TUSB_DEBUG 0` matters more than it looks: TinyUSB's logging macros stringify their arguments, so enabling them would pull in a large number of format strings and a logging backend. At 0, `TU_LOG` compiles to nothing.

The 64-byte FIFOs hold five 12-byte frames. Since the host sends one frame per millisecond and the callback drains the FIFO on every receive interrupt, the depth is never stressed in normal operation. It only matters if the callback is delayed, and a delay of more than five frames is already a failed run.

#### 18.5.3 What the project has to supply

This TinyUSB version has **no `board_init()`**: a search of `tinyusb-master/src` finds none. Hardware bring-up is entirely the application's responsibility, which is why `usb_hardware_init()` exists.

| Hook | Provided by | Purpose |
|---|---|---|
| `usb_hardware_init()` | `core_initialisation_STM32F411xe.c` | GPIOA clock, OTG_FS clock, PA11/PA12 AF10, NVIC IRQ 67 at priority 5 |
| `tusb_time_millis_api()` | `usb_cdc_adapter.c` | required under `OPT_OS_NONE`; returns 0 |
| `OTG_FS_IRQHandler()` | `usb_cdc_adapter.c` | forwards the vector to `tud_int_handler(0)` |
| `tud_descriptor_device_cb` | `usb_descriptors.c` | device descriptor |
| `tud_descriptor_configuration_cb` | `usb_descriptors.c` | configuration descriptor |
| `tud_descriptor_string_cb` | `usb_descriptors.c` | string descriptors |
| `tud_cdc_rx_cb()` | `usb_cdc_adapter.c` | data arrival, runs the law |
| `usb_cdc_task()` | `usb_cdc_adapter.c`, called by `main` | drains the event queue |

Two of these deserve a note.

**The clock is the project's job.** `dwc2_clock_init()` in the STM32F4 port is an empty function. `usb_hardware_init()` enables `RCC_AHB2ENR` bit 7 (USB OTG FS), configures PA11/PA12 as AF10, and sets NVIC priority 5. TinyUSB's `dcd_init()` then resets and configures the OTG core itself, so the wrapper deliberately stops at the pin/clock/interrupt boundary.

**The zero timebase is a latent trap.** `tusb_time_delay_ms_api()` busy-waits until `tusb_time_millis_api()` advances. With a constant 0 it would never return. The only call in the device path is in the high-speed PHY bring-up inside `dwc2_phy_init()`, which the F411 never reaches because it has no HS PHY. Enable HS or ULPI without supplying a real millisecond counter and the firmware will hang before enumerating. The stub is correct for this board and wrong for almost any other.

#### 18.5.4 The callbacks TinyUSB invokes

| Callback | When | What it does |
|---|---|---|
| `tud_descriptor_device_cb` | `GET_DESCRIPTOR(DEVICE)` | returns `desc_device` |
| `tud_descriptor_configuration_cb` | `GET_DESCRIPTOR(CONFIGURATION)` | returns the CDC configuration blob |
| `tud_descriptor_string_cb` | `GET_DESCRIPTOR(STRING)` | builds UTF-16 into a static buffer |
| `tud_cdc_rx_cb` | bulk OUT data arrives | parses, runs the law, replies |

Everything else — line coding, control-line state, `SET_CONFIGURATION`, endpoint stalls — is handled by TinyUSB's CDC implementation or its weak defaults. The project defines no `tud_mount_cb`, no `tud_umount_cb`, no `tud_cdc_line_state_cb`, and no `tud_cdc_control_line_state_cb`.

#### 18.5.5 Enumeration and the first frame

From reset:

1. `main()` calls `PLL_Init_84MHZ()`, `initialise_FPU()`, then `usb_hardware_init()` and `usb_cdc_init()`.
2. `tusb_init()` initialises the device stack and calls `dcd_init()`, which resets the OTG core and enables the USB interrupt.
3. The host resets the bus, reads the descriptors, selects the configuration, and opens the CDC endpoints.
4. The firmware transmits nothing until the host writes a frame. The MCU is purely reactive.
5. The first valid frame triggers `tud_cdc_rx_cb`, the law runs, and the reply is queued and flushed.

Because there is no mount callback, the firmware has no explicit "USB ready" state and behaves identically before and after enumeration. Only the arrival of a valid frame changes anything.

#### 18.5.6 What the integration leaves out

| Left out | Consequence |
|---|---|
| OSAL / RTOS | `tud_task()` must run forever; a blocking law would stall USB |
| `board_init()` / BSP | hardware bring-up is the project's code, not the stack's |
| Logging | no stack diagnostics; failures are silent on the wire |
| Host stack | no role switching, no OTG host mode |
| VBUS sensing | assumes the host supplies VBUS |
| Dynamic allocation | every buffer is static |
| SOF timing | the host's frame cadence is the only clock |
| Multiple CDC interfaces | one `/dev/ttyACM*`, one function |

### 18.6 The lockstep test

`hil/hil_STM32F4/test/host_HIL_test.c` is a standalone host program that exercises the transport with **no plant and no controller** in the way.

```
gcc -O2 host_HIL_test.c -o host_HIL_test -lm
./host_HIL_test /dev/ttyACM0
```

What it does:

| Property | Value |
|---|---|
| Cycles | 1000 |
| Pacing | 1 ms absolute deadline, 1 kHz |
| Payload | `pos1 = 1.25 sin(0.02 × cycle)`, `pos2` fixed |
| Reply timeout | 5 ms |
| Checks | sync, XOR, NaN/Inf, plausible range |
| Exit code | nonzero on any sync or checksum error |

It includes the same `hil_protocol.h` as the firmware, so it validates the struct layout, the sync bytes, and the checksum on both ends at once. That is the fastest way to prove a freshly flashed board is alive before involving the simulator.

Three limits are worth knowing:

- **It does not test a law.** The firmware still runs whichever compensator is linked, so the returned values depend on the flashed model. The range check is generic and permissive.
- **It accepts either sync order.** The source allows `0x55 0xAA` or `0xAA 0x55`, which is looser than the adapter, which accepts only `0xAA 0x55` in the host-to-MCU direction.
- **`-lm` here is a host-side dependency**, used for the sine. It says nothing about the firmware, which has no libm.

Run it with the board on `/dev/ttyACM0` and no simulator running. It fails immediately if the port is wrong, if socat is holding the port, or if the flashed firmware does not speak the 12-byte protocol.

---

## 19. The MCU control laws, model by model

The previous sections covered how the law is called. This one covers what it computes.

**The governing principle: the compensator is the SIL compensator, brought out to the MCU.** Each `compensator_STM32F411.c` is its `compensator.c` counterpart with the same equations, the same gains, and the same thresholds. The port did not redesign the controller; it relocated it. What changes is the interface around the law — where the angle comes from, where the constants live, and what form the output takes. Reading the subsections below against the SIL files shows the arithmetic is line-for-line identical in every model.

For the three SISO models this also means the function signature is unchanged. The furnace is the exception: it is MIMO, so its law takes two outputs by pointer and the adapter selects a different call path. §19.7 explains that shape change.

### 19.1 The common shape

Every MCU law has the same signature, the same inputs, and the same output convention:

```c
float run_compensator_cycle_HIL(float t1, float t2);
```

- It receives **positions only**.
- It has **no plant pointer**. Every constant is compiled in.
- It derives velocity as $\Delta\theta / 0.001$ using the nominal 1 kHz period.
- It selects a mode, computes a signed voltage, saturates it, drives TIM3, and returns it.
- It keeps its state in `static` variables that survive across calls but are reset only by a power cycle.

That last point matters. There is no reset command, no re-init hook, and no way for the host to clear `t_prev` or an integrator. A `RESET` command exists in the protocol and is ignored.

### 19.2 Furuta — LQR plus swing-up

```c
float run_compensator_cycle_HIL(float t1, float t2) {
    float d1 = (t1 - t1_prev) / 0.001f;
    float d2 = (t2 - t2_prev) / 0.001f;
    t1_prev = t1;
    t2_prev = t2;

    float angle_err = t2 - PI;
    wrap_angle(&angle_err);
    float u = 0;

    if (fabsf(angle_err) < 0.45f) {
        float k1 = -101.01f, k2 = -12.41f, k3 = 10.00f, k4 = 7.33f;
        u = (k1 * angle_err) + (k2 * d2) + (k3 * t1) + (k4 * d1);
        if (fabsf(angle_err) < 0.03f) u *= 0.7f;
    } else {
        float swing_volts = Vmax * 0.85f;
        if (fabsf(d2) < 0.5f) {
            u = (t1 > 0) ? -swing_volts : swing_volts;
        } else {
            u = (d2 > 0) ? -swing_volts : swing_volts;
        }
        u -= 12.0f * t1;
    }

    if (u >  Vmax) u =  Vmax;
    if (u < -Vmax) u = -Vmax;

    TIM3_Set_DutyCycle((fabsf(u) / Vmax) * 999U);
    return u;
}
```

**State.** Two floats: `t1_prev`, `t2_prev`. No integral, no filter.

**Balance mode.** Entered when the wrapped pendulum error is under 0.45 rad, about 25.8°. The feedback is a four-term LQR: angle error, pendulum rate, arm angle, arm rate. `k3 * t1` is a centering term that pulls the arm back to zero; `k1 * angle_err` is negative because a positive error must produce a negative voltage.

**Softening.** Inside 0.03 rad, about 1.7°, the output is scaled by 0.7. This reduces the limit-cycle buzz around the balance point caused by encoder quantisation. It is a gain scheduling hack, not an LQR term.

**Swing-up.** Outside 0.45 rad, the law ignores the pendulum angle and uses one of two strategies:

| Condition | Output | Intent |
|---|---|---|
| $\lvert d_2 \rvert < 0.5$ | Push away from the arm's current side | Start the pendulum moving when it is nearly still |
| $\lvert d_2 \rvert \geq 0.5$ | Push against the direction of pendulum motion | Pump energy on each swing |

Then `u -= 12.0f * t1` adds a proportional centering force so the arm does not drift while swinging. That term is a voltage per radian, not a gain on a normalised state.

**Parity with SIL.** The SIL `compensator.c` has the same structure, the same four gains, the same 0.45/0.03 thresholds, and the same swing-up. The differences are mechanical:

| Item | SIL | MCU |
|---|---|---|
| `Vmax` | `p->Vmax` (12.0 from the plant) | global `float Vmax = 12.0f` |
| Deadzone feedforward | Commented out | Commented out |
| Output | duty + direction | signed volts |
| TIM3 | not touched | `TIM3_Set_DutyCycle` |

Because the deadzone compensation is disabled in both, the port is faithful today. If someone re-enables it in one file and not the other, the two modes diverge.

**The seam.** `angle_err` is wrapped, but `d2` is not. At $\theta_2 = \pm\pi$ the derivative spikes. See §8.2.

### 19.3 Pendulum — LQR with integral, energy swing-up

```c
float d_raw = (t1 - t_prev) / 0.001f;
t_prev = t1;
d_filt = (0.80f * d_filt) + (0.20f * d_raw);

float angle_err = t1 - PI;
while (angle_err >  PI) angle_err -= 2.0f * PI;
while (angle_err < -PI) angle_err += 2.0f * PI;

bool in_catch_zone = (fabsf(angle_err) < 0.50f);
bool is_slow = (fabsf(d_filt) < 3.0f);

if (in_catch_zone && is_slow) {
    error_sum += angle_err * 0.001f;
    if (error_sum >  2.0f) error_sum =  2.0f;
    if (error_sum < -2.0f) error_sum = -2.0f;

    u = (K1 * angle_err) + (K2 * d_filt) + (KI * error_sum);

    if (fabsf(angle_err) > 0.001f) {
        u += (u > 0.0f) ? DEADZONE : -DEADZONE;
    }
} else {
    error_sum = 0.0f;

    if (fabsf(t1) < (PI * 0.5f)) {
        u = (d_filt >= 0.0f) ? VMAX : -VMAX;
    } else {
        u = 0.0f;
    }

    if (fabsf(t1) < 0.1f && fabsf(d_filt) < 0.1f) {
        u = VMAX;
    }
}
```

**Two conditions to catch.** The pendulum must be within 0.50 rad of upright **and** slower than 3 rad/s. The second condition is what prevents the controller from grabbing a pendulum that is still whipping through the top at speed.

**Integral.** `KI = -75` is large. The comment says "High gain to force 180.000 precision". The integrator is clamped to ±2 and is cleared in swing-up, so it only accumulates while balancing.

**Deadzone feedforward.** After the LQR, 0.4 V is added in the direction of the command, but only when the angle error exceeds 0.001 rad. That compensates the motor's stiction: without it, small commands never move the pendulum. The 0.001 guard avoids adding a bias when the error is essentially zero.

**Swing-up equivalence.** SIL uses `cosf(t) > 0`; MCU uses `fabsf(t1) < PI * 0.5f`. For a wrapped angle these are the same thing. The MCU version avoids a `cosf` call, which matters because there is no `libm` on the target.

**Kickstart equivalence.** SIL uses `fabsf(fmodf(t, 2*PI)) < 0.1f`; MCU uses `fabsf(t1) < 0.1f`. Again identical for a wrapped angle, and again avoids a library call.

**Parity with SIL.** Faithful, with three compiled-in substitutions:

| Item | SIL | MCU |
|---|---|---|
| `Vmax` | `p->Vmax` | `#define VMAX 12.0f` |
| Deadzone | `p->deadzone` | `#define DEADZONE 0.4f` |
| Output | duty + direction | signed volts |

**The seam.** Same as furuta: `d_raw` does not unwrap. At $\pm\pi$ — which is upright — a crossing produces a one-cycle saturation. The low-pass filter scales the spike by 0.2 rather than removing it.

### 19.4 Flywheel position — LQI

```c
float d_theta = wrap_pi(t1 - theta_prev);
theta_prev = t1;

float d_raw = d_theta / 0.001f;
d_filt = (0.80f * d_filt) + (0.20f * d_raw);

float error_pos = wrap_pi(THETA_REF_RAD - t1);
float error_vel = 0.0f - d_filt;

integral += error_pos * 0.001f;
if (integral >  INT_CLAMP) integral =  INT_CLAMP;
if (integral < -INT_CLAMP) integral = -INT_CLAMP;

float u = (K_POS * error_pos) + (K_VEL * error_vel) + (K_INT * integral);

if (fabsf(u) > 0.001f) {
    u += (u > 0.0f) ? DEADZONE : -DEADZONE;
}

if (u >  VMAX) u =  VMAX;
if (u < -VMAX) u = -VMAX;

TIM3_Set_DutyCycle((fabsf(u) / VMAX) * 999.0f);
return u;
```

**Reference.** `THETA_REF_RAD` is $23^\circ$, compiled in. There is no way to change the setpoint from the host. The SIL file has the same constant with a comment that says "Edit as needed", which is a build-time change in both modes.

**Wrap handling.** `wrap_pi(t1 - theta_prev)` is the correct way to differentiate a wrapped angle. This is the one law that gets it right.

**Deadzone feedforward.** 0.4 V added in the direction of the command when the command is non-trivial. This is the friction compensation for the wheel.

**Parity with SIL — and one place where HIL is better.** The SIL position law computes:

```c
float d_raw = (t - t_prev) / 0.001f;
```

with `t` from a 20-bit decoder that wraps at $\pm\pi$. It does **not** unwrap. So the SIL law spikes at the wrap and the MCU law does not. HIL is therefore not a bit-exact reproduction of SIL here: it is a fix. That is worth knowing before you use a SIL/HIL comparison to validate the controller — one of the two is wrong at the seam, and it is not the MCU.

| Item | SIL | MCU |
|---|---|---|
| Velocity | raw difference, no unwrap | `wrap_pi` difference |
| `Vmax` | `p->Vmax` | `#define VMAX 12.0f` |
| Deadzone | `p->deadzone` | `#define DEADZONE 0.4f` |
| Output | magnitude + direction | signed volts |

### 19.5 Flywheel speed — PI with feedforward

```c
float d_theta = wrap_pi(t1 - theta_prev);
theta_prev = t1;
float d_raw = d_theta / 0.001f;
d_filt = (0.80f * d_filt) + (0.20f * d_raw);

float speed_err = d_filt - OMEGA_REF_RAD_S;

float u_unsat = (K2_SPEED * speed_err) + (KI_SPEED * integral) + V_FF;

if (speed_err > 0.0f && u_unsat < VMAX) {
    integral += speed_err * 0.001f;
} else if (speed_err < 0.0f && u_unsat > -VMAX) {
    integral += speed_err * 0.001f;
}

if (integral >  INT_CLAMP) integral =  INT_CLAMP;
if (integral < -INT_CLAMP) integral = -INT_CLAMP;

float u = (K2_SPEED * speed_err) + (KI_SPEED * integral) + V_FF;
```

**Reference speed.** 15 rad/s, about 143 rpm. Compiled in.

**Conditional integration.** The integrator only accumulates when the error would push the output further from saturation. That is a standard anti-windup clamp, implemented as a guard rather than a back-calculation.

**Feedforward.** 2.825 V is added unconditionally. That is the voltage needed to overcome friction and hold 15 rad/s. It is the reason the wheel spins up at all with a small proportional gain (`K2 = -1.0`).

**Sign convention.** `K2_SPEED` and `KI_SPEED` are both negative because a positive speed error must reduce the voltage.

**Parity with SIL.** The SIL speed law unwraps in the **count** domain:

```c
int raw_delta = dec_flywheel.count - prev_count;
if (raw_delta >  ENCODER20_DECODER_WRAP - 1) delta_count = raw_delta - ENCODER20_COUNTS_PER_REV;
else if (raw_delta < -ENCODER20_DECODER_WRAP) delta_count = raw_delta + ENCODER20_COUNTS_PER_REV;
else delta_count = raw_delta;
```

The MCU unwraps in the **angle** domain. Both are correct. The SIL version is more precise because it never converts to radians before differencing; the MCU version is constrained by the 12-byte payload. The difference is at the level of float rounding, not behaviour.

Both use the same 0.8/0.2 filter, the same 15 rad/s reference, the same gains, the same 2.825 V feedforward, and the same ±2 integral clamp.

### 19.6 Furnace — 2×2 LQI with feedforward

```c
void run_compensator_cycle_HIL_dual(float in1, float in2, float *out1, float *out2) {
    float e1 = in1 - T1_SETPOINT;
    float e2 = in2 - T2_SETPOINT;

    float q1_next = clampf(q1 + e1 * 0.001f, -INT_CLAMP, INT_CLAMP);
    float q2_next = clampf(q2 + e2 * 0.001f, -INT_CLAMP, INT_CLAMP);

    float pwm1 = pwm_sp1 - (KX_00 * e1 + KX_01 * e2) - (KI_00 * q1_next + KI_01 * q2_next);
    float pwm2 = pwm_sp2 - (KX_10 * e1 + KX_11 * e2) - (KI_10 * q1_next + KI_11 * q2_next);

    pwm1 = clampf(pwm1, PWM_MIN, PWM_MAX);
    pwm2 = clampf(pwm2, PWM_MIN, PWM_MAX);

    if (!(pwm1 <= PWM_MIN || pwm1 >= PWM_MAX)) q1 = q1_next;
    if (!(pwm2 <= PWM_MIN || pwm2 >= PWM_MAX)) q2 = q2_next;

    TIM3_Set_DutyCycle((uint32_t)(pwm1 * 999.0f));
    TIM3_Set_DutyCycle2((uint32_t)(pwm2 * 999.0f));

    *out1 = pwm1;
    *out2 = pwm2;
}
```

**Feedforward.** At init, the law computes the steady-state heater power needed to hold 75 °C against ambient losses:

$P_1 = (K_{12} + h_1A_1)T_1^{\mathrm{sp}} - K_{12}T_2^{\mathrm{sp}} - h_1A_1T_{\mathrm{amb}}$

then converts it to a duty cycle through the heater's square law:

$\mathrm{pwm}_{1}^{\mathrm{sp}} = \dfrac{\sqrt{P_1 R}}{V_{\max}}$

The MCU computes the square root with a 12-iteration Newton loop (`sqrt_pos`) because `sqrtf` would pull in `libm`. That is the only place in any law where a numeric routine is reimplemented.

**Cross-coupling.** `KX_01` and `KX_10` are small but nonzero: each zone reacts to the other's error. `KI_01` and `KI_10` are ±0.000249, a tiny antisymmetric integral coupling.

**Anti-windup.** The integral is updated tentatively, clamped, and then committed only if the corresponding output did not saturate. Same pattern as SIL.

**Output range.** $[0, 1]$, because a heater cannot cool. There is no negative PWM.

**Parity with SIL — one real gap.** The SIL furnace law selects gains at runtime:

```c
if (p->C1 >= 100.0f) { /* industrial gains */ }
else { /* industrial KX scaled by 0.2 */ }
```

The MCU law has only the industrial set, and it hardcodes the industrial plant constants (`C1 = 500`, `C2 = 450`, `K12 = 2.5`, `ha1 = 0.5`, `ha2 = 0.4`, `Tamb = 25`, `Vmax = 12`, `R = 4`).

With `BENCH_TEST_ACCELERATED = 0` — the checked-in default — the plant is the industrial slab and the two agree. If someone sets `BENCH_TEST_ACCELERATED = 1`, the SIL law scales its proportional gains by 0.2 while the MCU law does not, and the feedforward is computed from the wrong thermal mass. SIL and HIL would then be different controllers on the same plant.

That is a genuine trap: the bench flag is meant to make desk testing faster, and it silently breaks HIL parity. Either the MCU needs a bench gain set compiled in, or the flag should be documented as SIL-only.

**Newton versus `sqrtf`.** The 12-iteration Newton loop converges to within a few ULP of the true square root for the values in range, so the feedforward differs from SIL by less than 0.001 in duty. Not a behavioural difference.

The arithmetic above is the content of the furnace law. §19.7 covers how it is packaged, because the 2-in/2-out shape changes the signature, the adapter path, and the host wrapper.

### 19.7 MIMO versus SISO — why the furnace function shape differs

The furuta, pendulum, and both flywheel laws are **SISO**: one sensor in, one actuator out. The furnace is 2×2 **MIMO**: two temperatures in, two heater duties out. That is why its function shape differs even though its law is the same relocation.

| Aspect | SISO models | Furnace |
|---|---|---|
| Inputs | one or two angles | $T_1$, $T_2$ |
| Outputs | one signed voltage | two PWM duties |
| Return type | `float` | `void` plus two pointers |
| SIL name | `run_compensator_cycle` | `run_thermal_compensator_cycle` |
| MCU name | `run_compensator_cycle_HIL` | `run_compensator_cycle_HIL_dual` |
| Adapter path | default | `-DHIL_TWO_OUTPUTS` |
| Gains | three or four scalars | two $2\times2$ matrices |
| Integrators | zero or one | two |
| Velocity | finite difference | none |
| `pos2` | second angle or zero | second temperature |
| `output2` | echo of `pos2` | real second command |

**Why the signature has to change.** C returns one value. Two independent outputs need either a struct or output pointers, and the project already uses pointers in the SIL function, so the MCU copy follows the same convention:

```c
/* SIL */
void run_thermal_compensator_cycle(float measured_T1, float measured_T2,
                                   const ThermalParams *p,
                                   float *u1, float *u2);

/* MCU */
void run_compensator_cycle_HIL_dual(float in1, float in2,
                                    float *out1, float *out2);
```

Because the adapter cannot guess which convention a model uses, the furnace build passes `-DHIL_TWO_OUTPUTS` and the call site switches:

```c
#ifdef HIL_TWO_OUTPUTS
    float out1 = 0.0f, out2 = 0.0f;
    run_compensator_cycle_HIL_dual(pos1, pos2, &out1, &out2);
#else
    float out1 = run_compensator_cycle_HIL(pos1, pos2);
    float out2 = pos2;
#endif
```

That `#ifdef` is the only model-dependent branch in the shared firmware. It exists because of the MIMO shape, not because the furnace law is different in kind.

**What stays the same.** The relocation principle is unchanged:

- The SIL law and the MCU law carry the same `KX` and `KI` matrices, the same feedforward equations, the same `[0, 1]` clamp, and the same per-channel anti-windup.
- The MCU version still has no `p` pointer: `(void)p` in the host wrapper and hardcoded `PLANT_*` constants on the MCU are the MIMO form of the same "gains live on the MCU" rule.
- The frame is still 12 bytes, the cadence is still 1 kHz, and the callback is still `tud_cdc_rx_cb`.

**What is genuinely different.** The furnace is the only model that sends **measured plant outputs** rather than decoded encoder angles. There is no decoder, no `EncoderBus`, no Z-pulse, and no velocity state anywhere in its path. The host wrapper is correspondingly shorter: it packs two floats, polls, checks the reply, and clamps each duty to $[0, 1]$. It does not do the `fabs` plus direction split used by the motor models, because a heater has no direction.

One small consequence: the SISO models use `output2` as an echo of `pos2`, which gives the host a weak confirmation that its second field arrived. The furnace replaces that echo with a real command, so the only confirmation that $T_2$ arrived correctly is the checksum.

### 19.8 What no MCU law has

| Missing feature | Consequence |
|---|---|
| Plant parameter pointer | Every constant is compile-time; a plant retune needs a firmware rebuild |
| Runtime setpoint | The furnace 75 °C, flywheel 23° and 15 rad/s, pendulum and furuta $\pi$ are all compiled in |
| State reset | `t_prev` and integrators survive until power-off; the `RESET` command is ignored |
| Saturation flag | The host cannot tell that the law clipped |
| Mode flag | The host cannot tell whether the law is balancing or swinging up |
| Telemetry | Only two floats come back; the internal state is invisible |

The last one is the most limiting for debugging. If the furuta fails to catch, the host sees only the voltage. It cannot see whether the law was in balance mode, what `angle_err` was, or whether the output saturated.

### 19.9 Parity summary

| Model | Velocity unwrap | Filter | `Vmax` source | Deadzone source | SIL/HIL difference |
|---|---|---|---|---|---|
| Furuta | No | None | 12.0 hardcoded | Disabled in both | None today |
| Pendulum | No | 0.8/0.2 | 12.0 hardcoded | 0.4 hardcoded | None today |
| Flywheel position | Yes, `wrap_pi` | 0.8/0.2 | 12.0 hardcoded | 0.4 hardcoded | MCU fixes the SIL wrap spike |
| Flywheel speed | Yes, `wrap_pi` | 0.8/0.2 | 12.0 hardcoded | Feedforward 2.825 V | Rounding only |
| Furnace | Not applicable | None | 12.0 in feedforward | Not applicable | Diverges if `BENCH_TEST_ACCELERATED = 1` |

The pattern is consistent: the MCU law is the SIL law with the plant pointer removed and every constant folded in. That is exactly what makes it portable to a bare-metal target, and exactly what makes it drift when the plant parameters change.

---

## Appendix A — Call graph

```
main()                                   HIL_main.c
 ├─ PLL_Init_84MHZ()
 ├─ initialise_FPU()
 ├─ USART2_init()
 ├─ TIM3_PWM_Init()
 ├─ usb_hardware_init()                  core_initialisation_STM32F411xe.c
 ├─ usb_cdc_init()                       usb_cdc_adapter.c
 │    └─ tusb_init()
 └─ while (1)
      ├─ wfi
      └─ usb_cdc_task()
           └─ tud_task()

OTG_FS_IRQHandler()                      usb_cdc_adapter.c  (vector)
 └─ tud_int_handler(0)
      └─ [ TinyUSB receive path ]
           └─ tud_cdc_rx_cb(itf)
                ├─ tud_cdc_available()
                ├─ tud_cdc_read_char()
                ├─ Extract_HostToMcuPacket()      applications.c
                │    └─ hil_calculate_checksum()  hil_protocol.h
                ├─ run_compensator_cycle_HIL()    model law
                │    └─ TIM3_Set_DutyCycle()
                ├─ Write_McuToHostPacket()        applications.c
                │    └─ hil_calculate_checksum()
                ├─ tud_cdc_write()
                └─ tud_cdc_write_flush()
```

Host side:

```
main()                                   furuta_sim.c
 ├─ hil_serial_open()                    compensator_hil.c
 └─ while (1)
      ├─ 20 kHz plant step
      ├─ encoder model
      └─ every 20th step
           ├─ run_compensator_cycle()     compensator.c  (SIL)
           │   or compensator_hil.c       (HIL)
           │    ├─ decoder_process()
           │    ├─ write(serial_fd, tx_pkt)
           │    ├─ poll(serial_fd, 3 ms)
           │    ├─ read(serial_fd, rx_pkt)
           │    ├─ hil_calculate_checksum()
           │    └─ clamp + duty/direction
           ├─ telemetry write to both PTYs
           └─ clock_nanosleep(absolute)
```

## Appendix B — File map

| Path | Role |
|---|---|
| `hil/hil_STM32F4/hil_protocol.h` | 12-byte frame, sync, commands, status, XOR |
| `hil/hil_STM32F4/HIL_main.c` | bare-metal `main`, `wfi` idle, PWM helpers |
| `hil/hil_STM32F4/core_initialisation_STM32F411xe.h` | types, bridge declarations, protocol include |
| `hil/hil_STM32F4/src/usb_cdc_adapter.c` | transport half of the TinyUSB boundary; RX callback |
| `hil/hil_STM32F4/src/usb_descriptors.c` | device, configuration, and string descriptors |
| `hil/hil_STM32F4/src/applications.c` | `Extract_*`, `Write_*` |
| `hil/hil_STM32F4/src/handlers_STM32F411xe.c` | `SysTick_Handler`, `EXTI0_Handler` |
| `hil/hil_STM32F4/src/core_initialisation_STM32F411xe.c` | clocks, GPIO, TIM3, `usb_hardware_init` |
| `hil/hil_STM32F4/Makefile` | shared firmware build, `COMPENSATOR` injection |
| `hil/hil_STM32F4/test/host_HIL_test.c` | lockstep transport test, 1000 cycles |
| `models/<model>/Makefile_HIL` | host build + firmware invocation |
| `models/<model>/compensator/compensator.c` | SIL law |
| `models/<model>/compensator/compensator_hil.c` | host HIL gateway |
| `models/<model>/compensator/compensator_STM32F411.c` | MCU law |
| `framework/common/mdcs_config.h` | `MDCS_HIL_PORT`, `MDCS_HIL_BAUD` |

## Appendix C — Symbols

| Symbol | Meaning | Unit |
|---|---|---|
| $t_1$, $t_2$ | payload positions: angles, or temperatures for the furnace | rad or °C |
| $u$ | control effort | V or PWM |
| $d_1$, $d_2$ | finite-difference velocities on the MCU | rad/s |
| $V_{\max}$ | motor voltage limit | 12 V |
| $\Delta t$ | control period assumed by the MCU | 0.001 s |
| $N$ | frame size | 12 bytes |

## Appendix D — Reading guide

- To understand **why HIL exists**: §1.
- To understand the **wrapper boundary**: §2 and §3.
- To understand **where the law runs**: §4 and §7.
- To understand **what the numbers mean**: §8.
- To understand the **STM32 firmware image**: §16 to §18.
- To understand **how TinyUSB was integrated**: §18.4 to §18.6.
- To understand **each control law and its SIL parity**: §19, with the MIMO furnace in §19.7.
- To diagnose a **link failure**: §11.
- To **add a model**: §13.

---

*End of document.*




