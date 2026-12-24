# ATmega128 Micromouse

A micromouse built for the Microprocessor 2 course in Korea University Sejong Campus. It explores a maze with the right-hand wall-following rule while building a map, then computes the shortest path on that map and runs it.

<p align="center"><img src="hardware/board_photo.png" alt="Micromouse main board" width="360"></p>

### Complex maze exploration

https://github.com/user-attachments/assets/85c6e4f9-8342-4043-be2f-f55f332fde8a

### Exploration and shortest-path run

https://github.com/user-attachments/assets/45144df9-cc6b-4ded-9cc8-d5aba1026ad7

## Hardware

| Item | Details |
|---|---|
| MCU | ATmega128 at 16 MHz, AM128-PRO module |
| Drive | Two 2-phase stepper motors, Nidec KH42HM2-901, 1.8°/step |
| Motor drivers | Two SLA7024M, 12 V motor supply |
| Power | External 12 VDC, 5 V from a 7805 regulator |
| Wall sensors | Three IR pairs for front, left and right: EL-1KL2 emitters and ST-1KLA phototransistors. Emitters are driven through a ULN2003A |
| I/O | Two tact switches, four LEDs, UART1 at 9600 bps |
| Wheels | 51 mm diameter, 82 mm track width |

### Schematic

[hardware/schematic.pdf](hardware/schematic.pdf)

Page 1 is the main board, MicroMouse_MainBoard V2.00. Page 2 is the sensor section. The physical board is V2.01.

### Pin map

This is the wiring the firmware actually uses. The sensor pins differ from the schematic.

| Function | Pins |
|---|---|
| Left motor A, /A, B, /B | PD4–PD7 |
| Right motor A, /A, B, /B | PE4–PE7 |
| SW1, SW2 | PD0, PD1 |
| LED1–LED4 | PF4–PF7 |
| UART1 TX | PD3 |
| Right sensor emitter / receiver | PB5 / PF0, ADC0 |
| Front sensor emitter / receiver | PB6 / PF2, ADC2 |
| Left sensor emitter / receiver | PB6 / PF1, ADC1 |

In the schematic the front emitter is on PB5, the right emitter on PB7, the front receiver on PF0 and the right receiver on PF2. On this board the PB7 side is faulty, so the front and left emitters were rewired to share PB6, and the receiver channels follow the table above.

### Bill of materials

Parts added to build this mouse. The original list is in [hardware/bom.png](hardware/bom.png).

| Part | Spec | Qty | Used for | Notes |
|---|---|---:|---|---|
| Perfboard | 37×76, 2.54 mm pitch | 1 | Perfboard | |
| Pin header | 1×6 | 2 | Motor connectors | Cut from 1×40 |
| Pin header | 1×4 | 1 | UART connector | |
| Pin header socket | 2×16 | 4 | MCU connectors | |
| Resistor | 1 Ω | 4 | Motor drivers | |
| Resistor | 10 Ω | 3 | ULN to sensors | |
| Resistor | 330 Ω | 5 | LEDs | |
| Resistor | 510 Ω | 2 | Series with trimmers | |
| Resistor | 1 kΩ | 3 | Sensors | |
| Resistor | 2.2 kΩ | 4 | Motor drivers | |
| Resistor | 10 kΩ | 2 | Tact switches | |
| Resistor | 47 kΩ | 15 | Motor drivers, sensors | |
| Trimmer | ~500 Ω | 2 | Motor drivers | |
| Capacitor | 470 pF | 4 | Motor drivers | 471 ceramic |
| Capacitor | 2.2 nF | 4 | Motor drivers | 222 ceramic |
| Capacitor | 10 nF | 5 | Tact switches, sensors | 103 ceramic |
| Capacitor | 47 µF | 4 | Sensors, ULN to sensors | Electrolytic |
| Capacitor | 220 µF | 1 | Power supply | Electrolytic |
| Capacitor | 330 µF | 3 | Power supply, motor drivers | Electrolytic |
| Motor driver | SLA7024M | 2 | Motor drivers | |
| Regulator | LM7805 + heatsink | 1 | Power supply | Any 7805 works |
| Darlington array | ULN2003A | 1 | ULN | |
| LED | ø3 mm | 5 | Indicators, power | |
| Switch | Tact | 2 | MCU interrupts | |
| Switch | Toggle | 1 | Power supply | |
| Molex socket | 2-pin, female | 1 | Power supply | |
| IR emitter | EL-1KL2 | 3 | IR sensors | |
| Phototransistor | ST-1KLA | 3 | IR sensors | |

### Body

Dimension drawings are in [hardware/body_spec](hardware/body_spec). Units are mm.

| Frame | Size | Screw hole spacing | Mounted board |
|---|---|---|---|
| Bottom | 72 × 114 mm | 50.5 × 75 mm | Sensor board |
| Top | 70 × 82.5 mm | 55 × 72.5 mm | Main board |

<p align="center">
  <img src="hardware/body_spec/frame_bottom.jpg" alt="Bottom frame drawing" width="420">
  <img src="hardware/body_spec/frame_top.jpg" alt="Top frame drawing" width="420">
</p>

## Repository layout

```
hardware/   schematic, bill of materials, board photo, body frame drawings
firmware/   Atmel Studio 7 project and sources
```

## Firmware

An Atmel Studio 7 project. The sources are in [firmware](firmware).

| File | Role |
|---|---|
| `Algorithm.c` | `main()`, mode handling, right-hand exploration, map storage, shortest-path planning and run |
| `StepMotor.c/h` | Stepper drive, acceleration ramps, steering correction, Timer0 1 ms clock |
| `Sensor.c/h` | IR sensor reading, UART1 transmit |
| `LED.c/h`, `switch.c/h` | LED output, switch debouncing |

### Modes

SW1 cycles through the modes and SW2 runs the selected one.

| Mode | LEDs | Action |
|---|---|---|
| 1 | LED1 | Acceleration test run in a straight line |
| 2 | LED2 | Live sensor readout while SW2 is held |
| 3 | LED3 | Sensor calibration: front wall, left wall, right wall, then corridor center |
| 4 | LED4 | Right-hand exploration run. Saves the map and run log to EEPROM when it ends |
| 5 | LED2+LED4 | Print the saved map, goal cell and run log over UART |
| 6 | LED1+LED3 | Clear the map and run log |
| 7 | LED2+LED3 | Print the computed shortest path |
| 8 | LED1+LED4 | Shortest-path run |

Run mode 3 before any run. The exploration run stores the cell where it was stopped by a button press as the goal, and mode 8 drives from the start cell to that goal along the shortest path.

### How it works

- **Exploration**: At each cell it checks the front, left and right walls and moves in the order right, straight, left, U-turn. Straight segments are driven without stopping. If a right-side opening appears while driving, it stops at the center of that opening and turns.
- **Centering**: When walls are present on both sides, the two wheel speeds are pulled apart in proportion to the error from the calibrated center values.
- **Map**: Each cell stores four wall bits and a visited flag. Any cell boundary the mouse actually crossed is locked as open, so a single misread cannot block a path it has already driven.
- **Shortest path**: A BFS flood fill from the goal cell builds a distance map, and the path uses visited cells only. Before each turn, the straight segment stops at the real opening detected by the side sensor rather than at a computed distance.

### Build

Open `firmware/week12.atsln` in Atmel Studio 7, build for ATmega128 and flash it over ISP. The UART terminal settings are 9600 bps, 8N1.
