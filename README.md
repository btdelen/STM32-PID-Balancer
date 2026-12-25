# STM32 PID Ball-on-Beam Balancer

A single-axis ball-on-beam control system built around an STM32F103C8T6 (Blue Pill) development board. The system measures the ball's position along a tilting aluminum U-channel rail using a Sharp GP2Y0A60SZ0F analog infrared distance sensor and regulates the beam angle through a deterministic 20 Hz discrete-time PID control loop driving an MG996R servo motor.

## Hardware Overview

![Hardware setup overview](docs/images/hardware-overview.jpeg)

![Top-down view of the beam mechanism](docs/images/beam-mechanism.jpeg)

### Key Specifications

- **Controller Module:** STM32F103C8T6 Blue Pill (`ARM Cortex-M3`, `72 MHz`)
- **Distance Sensor:** Sharp GP2Y0A60SZ0F analog IR sensor (`4.0 – 30.0 cm` active control window)
- **Actuator:** MG996R high-torque servo motor (`50 Hz` PWM, `30° – 150°` mechanical clamp)
- **Display:** WC1602A (HD44780-compatible) 16x2 character LCD (16-pin module driven in 4-bit parallel mode at `4 Hz`)
- **Control Loop Timing:** Deterministic `20.00 Hz` (`dt = 0.050 s`) hardware timer interrupt (`TIM2`)
- **Telemetry & Tuning:** `115200 baud` (`8N1`) interrupt-driven `USART1` command parser and live data stream

## Circuit Schematic (KiCad 9)

The hardware schematic is maintained as a KiCad 9 project under [`hardware/kicad/`](hardware/kicad/). It pairs a physical-layout 40-pin [`BluePill.kicad_sym`](hardware/kicad/BluePill.kicad_sym) module symbol (`U1`) with official KiCad symbols for the Sharp GP2Y0A60SZ0F sensor header (`J1`), MG996R servo motor (`M1`), and 16-pin WC1602A 16x2 character LCD (`DS1`, with `10k` contrast trimpot `RV1` and `220R` backlight resistor `R1`), using global net flags for clean signal routing. Also available in vector format at [`docs/images/schematic.svg`](docs/images/schematic.svg).

![STM32F103C8T6 Blue Pill Schematic](docs/images/schematic.png)

### Pinout & Wiring (Blue Pill 40-Pin Header)

| Blue Pill Pin | Header # | Signal / Flag | Target Connection | Description |
|---------------|----------|---------------|-------------------|-------------|
| `PA1` | `6` (Left) | `SENSOR_OUT` | Sharp `VOUT` (`J1` Pin 2) | 12-bit `ADC1_IN1` distance input |
| `PA8` | `36` (Right) | `SERVO_PWM` | MG996R `PWM` (`M1` Pin 1) | 50 Hz `TIM1_CH1` servo PWM (`500 – 2500 us`) |
| `PB15` | `37` (Right) | `LCD_E` | WC1602A `E` (Pin 6) | LCD Enable strobe |
| `PB14` | `38` (Right) | `LCD_RS` | WC1602A `RS` (Pin 4) | LCD Register Select (`R/W` Pin 5 tied to `GND`) |
| `PB13` | `39` (Right) | `LCD_D4` | WC1602A `D4` (Pin 11) | LCD 4-bit data bus bit 4 |
| `PB12` | `40` (Right) | `LCD_D5` | WC1602A `D5` (Pin 12) | LCD 4-bit data bus bit 5 |
| `PB11` | `16` (Left) | `LCD_D6` | WC1602A `D6` (Pin 13) | LCD 4-bit data bus bit 6 |
| `PB10` | `15` (Left) | `LCD_D7` | WC1602A `D7` (Pin 14) | LCD 4-bit data bus bit 7 |
| `5V` | `23` (Right) | `+5V` | `M1` `+`, `DS1` `VDD`, `RV1`, `R1` (`220R` -> `LED+`) | External 5V power rail |
| `3V3` | `18` (Left) | `+3V3` | Sharp `VCC` (`J1` Pin 1) | 3.3V logic & sensor supply |
| `GND` | `19, 20, 22` | `GND` | `J1`, `M1`, `DS1` (`VSS`, `R/W`, `LED-`), `RV1` | Shared ground across all modules |
| `PA9 / PA10` | `35 / 34` | `USART1` | USB-TTL `RXD / TXD` | Optional 115200 baud serial tuning & telemetry |
| `PC13` | `2` (Left) | Onboard LED | Blue Pill onboard LED | Active-low indicator (`10 – 20 cm` window) |

## Firmware Architecture

The firmware under [`firmware/Core/`](firmware/Core/) is organized into modular subsystems:

1. **Sensor Driver ([`sensor.h`](firmware/Core/Inc/sensor.h) / [`sensor.c`](firmware/Core/Src/sensor.c)):**
   - Guards against zero-ADC / open-wire conditions before power-regression evaluation.
   - Averages `8` consecutive 12-bit ADC conversions per control cycle, linearizes voltage via $d = 12.08 \cdot V^{-1.058}$, rejects out-of-range readings outside `[4.0, 30.0] cm`, and applies a first-order exponential moving average (`alpha = 0.35`) to suppress high-frequency IR noise prior to differentiation.

2. **Discrete-Time PID Controller ([`pid.h`](firmware/Core/Inc/pid.h) / [`pid.c`](firmware/Core/Src/pid.c)):**
   - Triggered at an exact `50.0 ms` (`dt = 0.050 s`) interval by `TIM2_IRQHandler`.
   - Scales integral accumulation (`error * dt`) with symmetric anti-windup clamping (`[-25.0, 25.0]`).
   - Computes derivative-on-measurement (`-(measurement - prev_measurement) / dt`) to prevent derivative kick when the target setpoint is updated dynamically over UART.

3. **Servo Actuator ([`servo.h`](firmware/Core/Inc/servo.h) / [`servo.c`](firmware/Core/Src/servo.c)):**
   - Drives `TIM1_CH1` at `1 MHz` tick resolution (`Prescaler = 71`, `Period = 19999` -> `20 ms`).
   - Offsets the PID output around the `90.0°` neutral angle and enforces `[30.0°, 150.0°]` travel limits.

4. **Character Display ([`lcd1602.h`](firmware/Core/Inc/lcd1602.h) / [`lcd1602.c`](firmware/Core/Src/lcd1602.c)):**
   - Non-blocking 4-bit HD44780 driver displaying live position, target setpoint, servo angle, and controller state at `4 Hz` (configurable via `APP_ENABLE_LCD1602` in [`main.h`](firmware/Core/Inc/main.h)).

## Serial Interface & Real-Time Tuning

Connect any serial monitor or plotter to `USART1` (`PA9` / `PA10`) at **115200 baud, 8N1** (`LF` or `CRLF` line endings).

### Commands

| Command | Example | Description |
|---------|---------|-------------|
| `SET_PID:P<p>,I<i>,D<d>` | `SET_PID:P2.8,I1.5,D0.15` | Updates `Kp`, `Ki`, and `Kd` gains in real time |
| `SET_SETPOINT:<cm>` | `SET_SETPOINT:15.0` | Updates the target balance position (`4.0 – 30.0 cm`) |
| `START_CONTROL` | `START_CONTROL` | Resets PID integrator/history and enables closed-loop control |
| `STOP_CONTROL` | `STOP_CONTROL` | Disables closed-loop control and centers the servo at `90.0°` |

### Telemetry Stream

At `20 Hz`, the firmware emits comma-separated telemetry suitable for serial plotting or data logging:

```text
POS:12.98,SET:13.00,SERVO:90.15
```

## Development & Build (STM32CubeIDE)

Open [`firmware/stm32_pid_balancer.ioc`](firmware/stm32_pid_balancer.ioc) or import the [`firmware/`](firmware/) directory directly in **STM32CubeIDE** to build and flash the STM32F103C8T6 target over ST-Link SWD.

## Repository Structure

```text
STM32-PID-Balancer/
├── docs/
│   └── images/
│       ├── beam-mechanism.jpeg          # Top-down view of the beam rail and sensor mount
│       ├── hardware-overview.jpeg       # Full experimental setup photograph
│       ├── schematic.png                # Native KiCad 9 high-resolution schematic export
│       └── schematic.svg                # Native KiCad 9 vector schematic export
├── firmware/
│   ├── Core/
│   │   ├── Inc/                         # Application & module headers (pid, sensor, servo, lcd1602)
│   │   ├── Src/                         # Modular firmware implementation & ISR handlers
│   │   └── Startup/                     # Cortex-M3 vector table & startup assembly
│   ├── Drivers/                         # STM32F1xx HAL & CMSIS headers/sources
│   └── stm32_pid_balancer.ioc           # STM32CubeIDE / STM32CubeMX project configuration
├── hardware/
│   └── kicad/
│       ├── BluePill.kicad_sym           # Physical 40-pin STM32F103C8T6 Blue Pill symbol library
│       ├── stm32_pid_balancer.kicad_pro # KiCad 9 project file
│       ├── stm32_pid_balancer.kicad_sch # Clean flag-based A4 schematic
│       └── sym-lib-table                # Project symbol library table
├── .gitignore
├── LICENSE
└── README.md
```

## License

This project is licensed under the MIT License. See [LICENSE](LICENSE) for details.
