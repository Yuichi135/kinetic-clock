# Kinetic Clock

A wall clock made of 24 small analog clocks. Each one has two hands, each driven by its own stepper, and together the 48 hands spell out the time. The idea comes from the [ClockClock 24](https://www.humanssince1982.com/en-eu) by Humans since 1982. I loved the design but not the price, so I built my own: custom PCBs, firmware for seven microcontrollers, a web interface and a handmade enclosure.

![The clock displaying the time in digital mode](images/digital%20mode.gif)

## Contents
- [How it works](#how-it-works)
- [Hardware](#hardware)
- [Firmware](#firmware)
- [Building and flashing](#building-and-flashing)
- [Web interface](#web-interface)
- [Enclosure](#enclosure)
- [Notes](#notes)
- [Gallery](#gallery)
- [Acknowledgements](#acknowledgements)

## How it works
The face is a grid of 8 by 3 clocks. A digit takes up a block of 2 by 3, which fits four digits for `HH:MM`.

The electronics are split over one controller and six identical modules, each driving one row of four clocks. They're connected by a daisy-chained I2C bus, and everything runs off a single 5V USB-C supply.

| Role       | Hardware                   | Responsibilities                                                        |
| ---------- | -------------------------- | ----------------------------------------------------------------------- |
| Controller | ESP32 or ESP32-C3          | WiFi, NTP time, web UI, converting time into hand positions, I2C master |
| Module ×6  | RP2040 (Raspberry Pi Pico) | Motion planning and stepping for 8 steppers, I2C slave                  |

There's no position sensing, so the clock has no way to find its hands on its own. At startup, or after a power loss, all hands must point straight up (00:00). The firmware treats that as position zero and tracks every move from there.

## Hardware

### Motors
Each clock needs two hands that turn independently on the same axis. You can do that with two motors and a concentric gear train, but there's a much simpler option: coaxial steppers made for car dashboards. These have two steppers in one small housing, each driving one of two nested shafts.

The VID28-05 is the usual pick for this, but it's hard to find. The BKA30D-R5C is almost identical and easier to buy. I went with the continuous rotation version (R5C), because the regular R5 has internal end stops. You can remove those by hand, but it's tedious.

### Drivers
With two steppers per BKA30D, each module drives eight. Wiring the coils straight to the microcontroller would take 32 pins, put the coil current on the GPIO and leave microstepping to software.

So each module has two AX1201728SG drivers. They're made for exactly this kind of motor: one chip runs two BKA30Ds, needs just a step and a direction pin per stepper, and does the microstepping itself. That brings it down to 16 pins per module. The AX1201728SG is pin-compatible and functionally identical to the better-known VID6606, so either one works.

### Module PCB
Since I needed six of them, I designed a PCB for the module.

| Component         | Qty per module | Purpose                             |
| ----------------- | -------------- | ----------------------------------- |
| Raspberry Pi Pico | 1              | Microcontroller                     |
| AX1201728SG       | 2              | Quad stepper driver                 |
| BKA30D-R5C        | 4              | Coaxial stepper (one per clock)     |
| 5-way DIP switch  | 1              | Sets the module's I2C address       |
| LED               | 1              | Status indicator                    |

**Schematic (v0.2)**

![Module schematic](docs/PCB/Schematic%20v0.2.png)

**PCB layout (v0.2)**

![Module PCB layout](docs/PCB/PCB%20layout%20v0.2.png)

### Power
The motors need 5V, so the whole clock runs on a single 5V rail. The Picos and the ESP32 take that 5V and regulate it down on their own boards.

Estimated worst-case current draw:

| Load                 | Estimated max current |
| -------------------- | --------------------- |
| Motors (96 coils)    | 1.7 A                 |
| 6× Raspberry Pi Pico | 0.6 A                 |
| 1× ESP32 (-C3)       | 0.5 A                 |
| Total                | ~2.8 A (~14 W)        |

That's within what USB-C Power Delivery can do at 5V, so I used an Adafruit HUSB238 breakout. It asks the charger for 5V at 3A, which leaves a bit of headroom. Any USB-C PD charger that supports 5V at 3A will do.

<!-- TODO: describe wiring: connector type, I2C pull-up location, 5V distribution -->

## Firmware
Both firmwares are C++ on the Arduino framework, built with PlatformIO.

The controller (`controller/`) runs the web interface, syncs the time and scans the I2C bus to find the modules. To show a digit it looks up the hand angles for that digit's six clocks and sends them to the right modules.

The modules (`module/`) read their address from the DIP switch at boot, wait for commands and drive their eight steppers with [AccelStepper](https://github.com/waspinator/AccelStepper).

The messages between them are defined once in `lib/protocol/` as packed structs, and both sides include the same header. Besides hand positions, a command can set the speed, acceleration and how a move happens: it can take a fixed time or go as fast as possible, and the hands can take the shortest way round, always go clockwise or counterclockwise, or pick a random direction.

## Building and flashing
1. Install [PlatformIO](https://platformio.org/).
2. Configure the controller. For now the WiFi credentials and time zone are hardcoded:
   - Copy `controller/secrets.h.example` to `controller/secrets.h` and enter your WiFi credentials.
   - If you're not in the Netherlands, replace `TZ_NL` in `controller/espui.cpp` with your own [POSIX TZ string](https://github.com/nayarsystems/posix_tz_db/blob/master/zones.csv).

   Later, the clock will host its own WiFi hotspot for entering the credentials, and the time zone will be set from the web interface.
3. Give every module a unique DIP switch setting (see [Module addressing](#module-addressing)).
4. Flash the firmware:

```sh
pio run -e module -t upload          # each module (Raspberry Pi Pico)
pio run -e controller -t upload      # ESP32 controller (I2C: SDA 21, SCL 22)
pio run -e controller_c3 -t upload   # or ESP32-C3 controller (I2C: SDA 6, SCL 7)
```

<details>
<summary>Hardware test environments</summary>

| Environment      | Target   | Tests                      |
| ---------------- | -------- | -------------------------- |
| `demo_led`       | Pico     | Status LED                 |
| `demo_dipswitch` | Pico     | DIP switch readout         |
| `demo_motors`    | Pico     | Stepper drivers and motors |
| `demo_i2c_m`     | Pico     | I2C (module side)          |
| `demo_i2c_c`     | ESP32    | I2C (controller side)      |
| `demo_i2c_c3`    | ESP32-C3 | I2C (controller side)      |

</details>

### Module addressing
A module's I2C address is its DIP switch value plus `0x10`. At boot the controller scans the bus, sorts the modules it finds by address and places them in this order, seen from the front:

|            | Columns 1–4 | Columns 5–8 |
| ---------- | ----------- | ----------- |
| Top row    | 1st         | 4th         |
| Middle row | 2nd         | 5th         |
| Bottom row | 3rd         | 6th         |

Only the order matters, so any six increasing DIP values work. Using 0–5 (`0x10`–`0x15`) is simplest. The controller is currently capped at six modules: if it finds more, it uses the six lowest addresses and ignores the rest.

<!-- TODO: verify this table against the physical build -->

## Web interface
Once it's on WiFi, the clock is at <http://kineticclock.local>. The IP address is also printed on the serial monitor at 115200 baud.

Right now this is a quick control panel built with [ESPUI](https://github.com/s00500/ESPUI), which I use for testing and tuning. From there you can switch between digital, analog and manual mode, move individual hands, tweak the motion settings and scan for modules. I plan to replace it with a proper interface later.

## Enclosure
The ideal backboard would be a CNC-milled block of aluminium. That was far outside my budget, so it's a 900 × 400 mm sheet of MDF. I routed the 24 recesses by hand, using 3D-printed templates to guide the router, and spray-painted the board white. The hands and motor mounts are 3D-printed too. With all the hardware mounted, the clock is 25 mm deep.

I also experimented with compression-molding the enclosure from forged carbon fiber, but couldn't get enough clamping force with the tools I had.

## Notes
**Mirrored motor footprint.** On PCB v0.2 the BKA30D footprint is drawn for front mounting, while the motors sit on the back of the board. The motors still fit after snapping off their locating pins, and the reversed rotation is handled in software. Since this works reliably, I haven't made a new revision.

**Stepper library.** I chose the RP2040 partly because [FastAccelStepper](https://github.com/gin66/FastAccelStepper) advertises support for up to eight steppers using both PIO blocks. I couldn't get the second block working, so the modules use [AccelStepper](https://github.com/waspinator/AccelStepper) instead.

## Gallery
**Back of the clock (controller not yet mounted)**

![Back of the clock showing the six modules](images/kinematic%20clock%20back.png)

**Switching from digital to analog**

![Clock transitioning from digital to analog mode](images/digital%20to%20analog%20mode.gif)

## Acknowledgements
Thanks to [Humans since 1982](https://www.humanssince1982.com/en-eu) for the ClockClock 24, which inspired this project. This is a personal, non-commercial project and isn't affiliated with them.

Libraries used: [AccelStepper](https://github.com/waspinator/AccelStepper), [ArduinoLog](https://github.com/thijse/Arduino-Log), [ESPUI](https://github.com/s00500/ESPUI), [ArduinoJson](https://arduinojson.org/) and [ESPAsyncWebServer](https://github.com/ESP32Async/ESPAsyncWebServer).

<!-- TODO: add a LICENSE file and a License section -->
