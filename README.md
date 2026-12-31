# SteadyDrive: Adaptive Load Cruise Control

SteadyDrive holds a DC motor at a set speed while a real, changing load presses on its wheel, the way cruise control holds a car's speed when passengers get in or it climbs a hill. It runs in C on a BeagleY-AI (embedded Linux). With the load applied, it stays within about ±2–4 RPM of a 150 RPM target.

Course project, September to December 2026.

![SteadyDrive web page showing live speed, load and motor power](docs/web-ui.png)

*The web page just after the controller was stopped, with the last run at 100 RPM still on the chart.*

## Results

With the felt pad pressing on the wheel at 150 RPM:

| Mode | Speed dip | RMS speed error |
| --- | --- | --- |
| PID only | 4–8 RPM | about 2.8 % of target |
| PID + load feedforward | ±2–4 RPM | about 1.2 % of target |

Measuring the load and adding power before the speed drops cuts the RMS speed error by more than half.

## How it works

A platform sits on a 20 kg bar load cell, with a felt pad underneath that presses on the motor's wheel. Weight on the platform does two things at once: the load cell measures it, and the pad turns it into real friction that slows the wheel. The controller combines the measured force and the measured speed every 10 ms.

![Control flow from weight on the platform to motor power](docs/control-flow.png)

### Control law

A 100 Hz loop computes motor power as:

$$P = k_{ff} \cdot F_{pad} + K_p e + K_i \int e \, dt, \qquad e = \omega_{target} - \omega_{measured}$$

| Gain | Value | What it does |
| --- | --- | --- |
| k_ff | 6 % per kg | Adds power as soon as the load cell sees force, before the speed drops. Tuned by trial and error. |
| Kp | 0.2 | Corrects in proportion to the speed error (% motor power per RPM). |
| Ki | 1.0 | Removes the steady error left under load. Anti-windup stops it growing while the output is clamped. |
| Kd | 0 | Not used. |

### Architecture

![System architecture](docs/architecture.png)

The C program runs six threads so that no slow device delays motor control:

- **Encoder** (`SCHED_FIFO` priority 80): decodes GPIO edge events from the quadrature encoder, 2803 counts per output revolution with 4× decoding. Events from two GPIO chips are merged by kernel timestamp, with 0 missed counts.
- **Control** (`SCHED_FIFO` priority 70): wakes on an absolute 10 ms clock.
- **Load cell**: about 80 readings per second through the HX711, with a median filter over the last 10.
- **Power sensor**: 20 readings per second from the INA260 over I2C.
- **Network**: a UDP thread that answers the web server.
- **Main**: starts everything, prints the status once a second and handles shutdown.

The sensor threads publish only their latest value behind a mutex. On Ctrl+C the motor stops first, then the threads are joined in reverse order.

### Web page

A Node.js server connects the browser to the C program. The page asks for the status 10 times a second over socket.io, and the server relays each request to the C program over UDP. The page shows live speed, load, motor power, current and supply voltage with three scrolling charts. From it you can start and stop the motor, set the target speed and clear faults.

![Speed and motor power charts during a run at 100 RPM](docs/web-ui-charts.png)

## Safety

- A stall, wrong direction or overspeed stops the motor, and it stays off until the fault is cleared from the web page.
- Sensor readings older than 500 ms count as zero instead of being held at their last value.
- The motor always stops first when the program shuts down.
- A 5 A fuse protects the supply.

A real product would also need redundant speed sensing and independent hardware limits.

## Hardware

| Part | Role |
| --- | --- |
| BeagleY-AI | Runs the control program and the web server |
| DFRobot FIT0186 12 V gear motor, 43.8:1, with Hall quadrature encoder | Drives the wheel and measures its speed and direction |
| DFRobot DRI0041 motor driver | Switches 12 V to the motor from a 20 kHz hardware PWM signal and two direction pins |
| SparkFun BOB-12009 logic level shifter | Converts the encoder's 5 V signals to 3.3 V |
| Adafruit 4543 load cell (20 kg) + HX711 amplifier | Measures how hard the felt pad presses on the wheel |
| Adafruit INA260 sensor | Measures motor current, voltage and power over I2C |
| 12 V supply, 5 A blade fuse, plywood platform, felt pad | Power, protection and the mechanical load |

![Wiring diagram](docs/wiring.png)

## Software used

- libgpiod v2 for encoder edge events and for bit-banging the HX711
- Linux i2c-dev for the INA260, with no extra library
- BeagleBoard PWM overlay (`k3-am67a-beagley-ai-pwm-epwm0-gpio12`) and `beagle-pwm-export` for hardware PWM
- POSIX threads, mutexes and `SCHED_FIFO` real-time scheduling
- Node.js 20 with socket.io and mime for the web server

## Repo layout

| Folder | What it holds |
| --- | --- |
| `app/` | Control loop, PID, feedforward, shared state and UDP status server |
| `hal/` | Drivers for the motor, encoder, load cell and power sensor |
| `steadydrive-server/` | Node.js server and the web page |
| `test/` | PID and feedforward tests, and hardware test programs for each part |
| `loadcell/` | Early HX711 load cell prototypes |
| `docs/` | Diagrams and screenshots |

## Building

You need CMake, a C compiler and libgpiod v2. The build also copies the program and the web server to `~/ensc351/public/myApps`, the folder shared with the board, so create it first:

```bash
mkdir -p ~/ensc351/public/myApps
cmake -S . -B build
cmake --build build
```

## Running it

On the board, export the PWM device once after each boot:

```bash
sudo beagle-pwm-export --pin hat-32
```

Start the controller with the target RPM, Kp, Ki, Kd and k_ff. Without arguments it runs at 150 RPM with PID only (k_ff = 0).

```bash
sudo ./steadydrive 150 0.2 1.0 0 6
```

Keep the platform empty for about 3 seconds while the load cell tares. Then start the web page in a second terminal, from the server's folder:

```bash
npm install
node server.js
```

Open port 8088 on the board, which is `http://192.168.7.2:8088` over USB. Press Ctrl+C to stop the controller.

## Problems solved

| Problem | Cause | Fix |
| --- | --- | --- |
| Forward speed read about 30 % low and noisy | The level shifter's supply pins were unpowered, so its pull-ups merged encoder A and B into one signal | Ruled out edge ordering and wiring shorts with a raw edge test program and a multimeter, then powered HV and LV from the header. Both directions now read 246–248 RPM at 100 % power. |
| INA260 voltage jumped between 0 and 41 V | No shared ground between the 12 V supply and the board, and a floating VBus pin | Added a ground jumper and tied VBus to Vin−. Voltage now reads a steady 12.37 V. |
| Encoder occasionally read backwards | At high priority, a run of failed HX711 reads became a tight loop that starved the encoder thread | Moved the load cell thread to normal priority. |

## Known limitations

- Motor vibration reaches the load cell, so its readings ripple while the motor runs. The median filter reduces this but does not remove it.
- Braking force changes between presses as the pad's contact and wear change. The feedforward gain is a hand-tuned average, and the PID makes up the difference.
- The PWM export is not automated at boot.

## AI assistance

Claude helped with the multi-threading structure, with debugging, and with drawing the control flow, architecture and wiring diagrams.
