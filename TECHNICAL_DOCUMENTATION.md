# Motion Node: Technical Documentation

An IoT sensor node that reads an IMU and a temperature sensor, detects sudden movements with a small
neural network on the microcontroller, and reports them over MQTT to a desktop dashboard.

Follow sections 3 to 8 in order to recreate the whole system from a fresh clone.

## Contents

1. [System overview](#1-system-overview)
2. [Architecture](#2-architecture)
3. [What you need](#3-what-you-need)
4. [Set up the development environment](#4-set-up-the-development-environment)
5. [Build the firmware](#5-build-the-firmware)
6. [Flash the board](#6-flash-the-board)
7. [Set up the broker and network](#7-set-up-the-broker-and-network)
8. [Set up the dashboard and check the whole chain](#8-set-up-the-dashboard-and-check-the-whole-chain)
9. [Fit real sensors](#9-fit-real-sensors)
10. [How the firmware works](#10-how-the-firmware-works)
11. [Train the model on your own movements](#11-train-the-model-on-your-own-movements)
12. [Port to another microcontroller or sensor](#12-port-to-another-microcontroller-or-sensor)
13. [Tests](#13-tests)
14. [Reference](#14-reference)
15. [Troubleshooting](#15-troubleshooting)
16. [Status and known limits](#16-status-and-known-limits)

---

## 1. System overview

```mermaid
flowchart LR
    S["IMU and<br/>temperature sensor"] -->|I2C| N["NUCLEO-F767ZI<br/>firmware + neural network"]
    N -->|"MQTT over Ethernet"| B["Mosquitto broker<br/>on the PC"]
    B -->|MQTT| D["Desktop dashboard<br/>Qt 6 / QML"]
```

| Part | Technology | Where it lives |
|---|---|---|
| Node firmware | C, Zephyr RTOS 4.4.3 | `firmware/` in this repository |
| Machine learning | Python, NumPy, scikit-learn | `ml/` in this repository |
| Broker | Eclipse Mosquitto | installed separately, configured by `broker/mosquitto.conf` |
| Dashboard | Qt 6.8+, QML, Qt MQTT | [CrossPlatform_IoT_Dashboard](https://github.com/sandeep-reddy-modugu/CrossPlatform_IoT_Dashboard) |

The IMU is sampled 100 times per second. The network runs on the node ten times per second, and only
its result (a movement event) and slower telemetry leave the node.

![Dashboard showing a movement alert](dashboard_alert.png)

## 2. Architecture

### 2.1 Design goal

The microcontroller, the sensors and the application can each be replaced without touching the others.

### 2.2 Layers

```mermaid
flowchart TB
    subgraph core["core: portable C, no OS or chip code"]
        NODE["node.c<br/>when to sample, publish, alert"] --> DET["detector.c<br/>window, one event per movement"]
        DET --> FEAT["features.c"]
        DET --> MODEL["model.c + model_weights.h"]
        OUT["outbox.c<br/>events until confirmed"]
    end
    PORTS["ports.h<br/>imu_read, env_read, publish, report, alert"]
    subgraph platform["platform/zephyr"]
        MAIN["main.c"]
        SENS["sensors_zephyr.c or sensors_sim.c"]
        LINK["link_mqtt.c"]
        SET["settings.c"]
        HEALTH["health.c<br/>watchdog"]
    end
    CFG["boards/*.conf and sensors/*.overlay<br/>configuration only"]
    NODE --> PORTS
    platform -->|implements| PORTS
    LINK --> OUT
    CFG --> platform
```

| Layer | Folder | May depend on | You change it when |
|---|---|---|---|
| Application | `firmware/core` | the C standard library only | behaviour changes |
| Contract | `firmware/core/include/ports.h` | nothing | rarely |
| Platform | `firmware/platform/zephyr` | Zephyr and `core` | you move to another RTOS |
| Board | `firmware/boards/<board>.conf` | - | you change the microcontroller |
| Sensor set | `firmware/sensors/<set>.overlay` | - | you change a sensor |

**Rule:** never include a Zephyr, HAL or CMSIS header in `firmware/core`.

### 2.3 The contract

The application reaches the outside world through five functions, collected in `struct node_ports`:

| Function | Purpose | Requirements |
|---|---|---|
| `imu_read` | One IMU sample: acceleration in g, rotation in deg/s | returns 0, or a negative error |
| `env_read` | Temperature in deg C and, if available, humidity in % | must return quickly |
| `publish` | Send one telemetry message on a relative topic such as `gyro` | must not block; may lose messages |
| `report` | Deliver one movement event | must not block; must keep the event until it is delivered (`outbox.h` does this) |
| `alert` | Local signal such as an LED | optional, may be `NULL` |

The platform calls `node_init()` once and then `node_step()` every 10 ms.

### 2.4 Repository layout

```
.
├── README.md
├── docs/                          this document
├── broker/mosquitto.conf          broker settings for a local network
├── dashboard/motion-alerts.patch  adds movement alerts to the dashboard
├── firmware/
│   ├── CMakeLists.txt             build script; selects the sensor set
│   ├── Kconfig                    the project's own options
│   ├── prj.conf                   settings shared by all boards
│   ├── west.yml                   Zephyr version and modules to download
│   ├── boards/                    one settings file per board
│   ├── sensors/                   one file per sensor set
│   ├── core/                      portable application (include/ and src/)
│   ├── platform/zephyr/           Zephyr implementation
│   └── tests/                     tests that run on a PC
├── ml/
│   ├── capture.py                 record training data from the node
│   ├── features.py                window features, mirrored by core/src/features.c
│   ├── synth.py                   synthetic movements
│   ├── train.py                   train, evaluate, export to C
│   └── test_parity.py             checks that C and Python agree
└── prebuilt/                      ready-to-flash firmware
```

These folders appear during setup. `zephyr/` and `modules/` are Git submodules: the repository stores only which
version to use. The others are not part of the repository.

| Folder | Created by | Contents |
|---|---|---|
| `.venv/` | `python -m venv` | Python packages for this project |
| `.west/` | `west init` | workspace settings |
| `zephyr/` | `west update` | Zephyr, including `include/zephyr/kernel.h` |
| `modules/` | `west update` | ST chip drivers, CMSIS, Mbed TLS |
| `build/` | `west build` | build output |

## 3. What you need

### 3.1 Hardware

| Item | Notes |
|---|---|
| NUCLEO-F767ZI | STM32F767ZI, Cortex-M7, 2 MB flash, on-board Ethernet |
| USB data cable | for the connector at the ST-LINK end; charge-only cables do not work |
| Ethernet cable | from the board to the router that the PC also uses |
| Sensors, one of: | |
| - X-NUCLEO-IKS4A1 shield (recommended) | plugs on; IMU LSM6DSV16X, temperature and humidity SHT40 |
| - MPU6050 + BME280 modules | low-cost alternative, four wires |
| - none | use the simulated sensors |

You can complete sections 4 to 8 without any sensors.

### 3.2 Software

| Software | Used for |
|---|---|
| Python 3.12 or newer | Zephyr build scripts, `west`, model training |
| Git | downloading the sources |
| CMake, Ninja | building |
| gperf | generating kernel tables during the build |
| 7-Zip (Windows) | unpacking the compiler |
| Zephyr SDK 1.0.1 | Arm compiler, installed in section 4 |
| Eclipse Mosquitto | MQTT broker |
| Qt 6.8 or newer with Qt MQTT, and a C++17 compiler | building the dashboard |
| STM32CubeProgrammer (optional) | needed only for `west flash` |

Allow several GB of free disk space for Zephyr, the compiler and build output.

> **Skipping the build:** to try the system without a development environment, clone the repository, take
> a file from `prebuilt/` and continue with section 6.

## 4. Set up the development environment

Commands are for the Windows **Command Prompt** (not PowerShell). Differences on Linux are noted.

### 4.1 Install the tools

**Windows**

```
winget install Kitware.CMake Ninja-build.Ninja oss-winget.gperf Python.Python.3.12 Git.Git 7zip.7zip
```

Close the window afterwards; an open window does not see newly installed programs.

**Linux (Ubuntu)**

```
sudo apt install --no-install-recommends git cmake ninja-build gperf device-tree-compiler \
  wget python3-dev python3-venv xz-utils file make gcc gcc-multilib g++-multilib
```

For other systems see the "Install dependencies" step of the
[Zephyr getting started guide](https://docs.zephyrproject.org/latest/develop/getting_started/).

### 4.2 Clone the repository

Use a **short path**. Zephyr's folders are deeply nested and Windows limits path lengths.

```
cd C:\
git clone <repository-url> mn
cd C:\mn
```

The rest of this document calls this folder the *project folder*. If you use another location, replace `C:\mn`.
Don't move the folder after section 4.4: the Python environment stops working when moved.

### 4.3 Create the Python environment

```
python -m venv .venv
.venv\Scripts\activate
```

On Linux the second line is `source .venv/bin/activate`. The prompt now starts with `(.venv)`.

On Windows, also set the search path for this window:

```
set "PATH=C:\Program Files\CMake\bin;%PATH%;C:\Program Files\7-Zip"
```

This makes 7-Zip available and puts the right CMake first, because other software such as Strawberry Perl
may bring its own copy. Check the result:

```
where 7z cmake ninja gperf
```

Each program must be listed, and the first CMake must be the one in `C:\Program Files\CMake`.

### 4.4 Download Zephyr and the compiler

Run these from the project folder, one at a time:

```
pip install west
west init -l firmware
west update --narrow -o=--depth=1
pip install -r zephyr/scripts/requirements-base.txt
west sdk install -t arm-zephyr-eabi
```

| Command | What it does |
|---|---|
| `pip install west` | Installs `west`, Zephyr's tool for downloading, building and flashing. |
| `west init -l firmware` | Makes this folder a workspace described by the local file `firmware/west.yml`. Downloads nothing yet. |
| `west update --narrow -o=--depth=1` | Downloads Zephyr 4.4.3 and the modules listed in `west.yml`. The options leave out old Git history. |
| `pip install -r ...requirements-base.txt` | Installs the Python packages that Zephyr's build scripts use. |
| `west sdk install -t arm-zephyr-eabi` | Installs the Zephyr SDK and its Arm compiler, by default in your user folder. |

The last command ends with `All done.` The line `SKIPPED: Windows host tools are not available yet` is normal.

### 4.5 In every new window

Everything above is done once. In a new Command Prompt, run only:

```
cd C:\mn
.venv\Scripts\activate
set "PATH=C:\Program Files\CMake\bin;%PATH%;C:\Program Files\7-Zip"
```

## 5. Build the firmware

### 5.1 First build, with simulated sensors

```
west build -p -b nucleo_f767zi firmware -- -DSENSORS=sim
```

| Part | Meaning |
|---|---|
| `-p` | Start from a clean build folder. Use it when the board, sensor set or an option changes. |
| `-b nucleo_f767zi` | The target board. |
| `firmware` | The source folder. |
| `--` | What follows goes to the build system. |
| `-DSENSORS=sim` | The sensor set, see below. |

A successful build ends with a table like this. Exact numbers vary slightly between compiler versions.

```
Memory region         Used Size  Region Size  %age Used
           FLASH:      158672 B         2 MB      7.57%
             RAM:       59836 B       384 KB     15.22%
```

The result is `build/zephyr/zephyr.bin`. The first build takes several minutes. After editing code, run just
`west build`, which recompiles only what changed.

`Could NOT find Dtc` and `git describe failed` in the output are harmless.

### 5.2 Sensor sets

| `-DSENSORS=` | Sensors | Same firmware in `prebuilt/` |
|---|---|---|
| `iks4a1` (default) | X-NUCLEO-IKS4A1 shield | `f767zi_iks4a1.bin` |
| `mpu6050_bme280` | MPU6050 and BME280 modules | `f767zi_mpu6050_bme280.bin` |
| `sim` | simulated, no hardware | `f767zi_simulated_sensors.bin` |

`f767zi_iks4a1_recorder.bin` is the `iks4a1` build that also publishes raw samples for training (section 11).

### 5.3 Editor setup

Red underlines below `#include <zephyr/kernel.h>` disappear once the project has been built and the editor knows
the include paths. In VS Code with the C/C++ extension, set `C_Cpp.default.compileCommands` to
`${workspaceFolder}/build/compile_commands.json`.

## 6. Flash the board

1. Connect the USB cable to the connector at the ST-LINK end of the board. A small USB drive appears.
2. Copy the firmware onto it. Replace `D:` with the drive's letter:

   ```
   copy C:\mn\build\zephyr\zephyr.bin D:\
   ```

3. The ST-LINK LED flickers for a few seconds, and the drive disappears and returns. The file is not listed on it
   afterwards. That is normal.

If a file named `FAIL.TXT` appears, flashing failed and the file says why.

With STM32CubeProgrammer installed, `west flash` does the same.

Flashing does not erase the broker address stored on the board (section 7.4).

## 7. Set up the broker and network

### 7.1 Install Mosquitto

Windows: `winget install EclipseFoundation.Mosquitto`. Linux: `sudo apt install mosquitto mosquitto-clients`.

### 7.2 Start it with the project's settings

By default Mosquitto accepts connections only from its own PC, so the node would be refused.
`broker/mosquitto.conf` opens it to the local network.

Mosquitto usually also runs as a background service that occupies port 1883. Stop it first:

- Windows, in a Command Prompt opened **as administrator**: `net stop mosquitto`
- Linux: `sudo systemctl stop mosquitto`

Then start it in its own window and leave it open:

```
cd C:\mn
"C:\Program Files\mosquitto\mosquitto.exe" -c broker\mosquitto.conf -v
```

Linux: `mosquitto -c broker/mosquitto.conf -v`

If Windows Firewall asks, allow access on **private networks**.

> **Security:** this configuration has no password and no encryption. Use it on a trusted network only and never
> forward port 1883 to the internet.

### 7.3 Connect the network

Connect the board to the router by Ethernet. It gets its address automatically (DHCP). The PC must be in the same
network. Find the PC's IPv4 address with `ipconfig` (Linux: `ip addr`).

**Without a router**, with the board plugged straight into the PC:

1. Give the PC's Ethernet port the fixed address `192.168.50.1`, mask `255.255.255.0`.
2. Create `firmware/boards/local.conf` containing `CONFIG_NODE_STATIC_IP="192.168.50.2"`.
3. Build with `-DEXTRA_CONF_FILE=boards/local.conf` added after `--`, and use `192.168.50.1` as the broker address.

### 7.4 Tell the node where the broker is

Open the board's serial port, 115200 baud, 8N1. The Python environment already contains a suitable program:

```
python -m serial.tools.miniterm - 115200
```

Choose the ST-LINK port and press the black reset button. The node prints its address, for example
`node address: 192.168.1.57`. Then enter the **PC's** address:

```
node broker 192.168.1.20
node status
```

The address is stored in flash and survives resets and firmware updates. The node may pause for about two seconds
while saving. Leave the serial program with Ctrl+].

`node status` must report `connected`, and the green LED must be on:

```
firmware    0.2.0, last reset: button
broker      192.168.1.20:1883 (connected)
base topic  sensors
samples     1801, IMU errors 0, temperature sensor errors 0, late 0
movements   1, model output now 0%
undelivered 0 movements waiting, 0 dropped
longest step ... us of 10000
```

## 8. Set up the dashboard and check the whole chain

### 8.1 Get the dashboard, with movement alerts

The original dashboard shows temperature, humidity and gyro but does not listen for movement events.
`dashboard/motion-alerts.patch` adds a red alert banner, a movement count and the time of the last movement.

```
cd C:\
git clone https://github.com/sandeep-reddy-modugu/CrossPlatform_IoT_Dashboard
cd CrossPlatform_IoT_Dashboard
git apply C:\mn\dashboard\motion-alerts.patch
```

If `git apply` reports an error, check whether the change is already included: `sensorhub.cpp` then contains
`handleMotion`.

### 8.2 Build and start it

Requires Qt 6.8 or newer with the Qt MQTT module; see the dashboard's own README. Open the project in Qt Creator, or:

```
cmake -S . -B build -DCMAKE_PREFIX_PATH=<path-to-Qt>
cmake --build build
```

In the dashboard enter host `localhost`, port `1883`, topic `sensors`, and press **Connect**.

### 8.3 Check the chain

With the simulated-sensor firmware:

| Do this | Expect |
|---|---|
| Wait a few seconds | Temperature and humidity change once per second, gyro ten times per second |
| Press the blue button, or wait 15 s | Red LED on the board for 1 s, red banner in the dashboard for 5 s |
| Stop and restart Mosquitto | Green LED goes off, then on again within a few seconds |

To see the raw messages without the dashboard:

```
"C:\Program Files\mosquitto\mosquitto_sub.exe" -h localhost -t "sensors/#" -v
```

To test the dashboard without a board, run `python tools/simulate_sensors.py` in the dashboard repository
(needs `pip install paho-mqtt`).

## 9. Fit real sensors

Disconnect the USB cable before fitting or wiring anything.

### 9.1 X-NUCLEO-IKS4A1 shield

1. Plug the shield onto the board's Arduino-compatible connectors.
2. Set the jumpers to standard mode: **J4** 1-2 and 11-12, **J5** 1-2 and 11-12.
3. Build with `-DSENSORS=iks4a1`, or use the prebuilt file, and flash it.

### 9.2 MPU6050 and BME280 modules

Both modules share the same four wires:

| Module pin | Board pin |
|---|---|
| VCC / VIN | 3V3 |
| GND | GND |
| SCL | D15 |
| SDA | D14 |

Expected I2C addresses are `0x68` (MPU6050) and `0x76` (BME280). Some BME280 modules use `0x77`; in that case change
both the node name and `reg` in `sensors/mpu6050_bme280.overlay`. Build with `-DSENSORS=mpu6050_bme280`.

### 9.3 Check

`node status` must show rising samples and no rising error counts. Move the board and watch `movements`.

## 10. How the firmware works

### 10.1 What runs when

| Activity | Runs in | Rate |
|---|---|---|
| Read the IMU, update the window, publish | main thread, priority 2 | every 10 ms |
| Features and neural network | same thread | every 100 ms |
| Read temperature and humidity | system work queue | every 1 s |
| MQTT connection and sending | link thread, priority 7 | when messages arrive |
| Serial commands | shell thread | on input |

The sampling loop never waits for the network. It puts telemetry into a queue of eight, and the link thread sends
it. If the queue is full, the oldest message is dropped. Movement events have their own store, so telemetry cannot push them out.

A watchdog restarts the board if the sampling loop stops for 10 s or the link thread for 60 s. `node status` then shows
`last reset: watchdog`.

### 10.2 Movement detection

1. **Window:** the last 50 IMU samples (0.5 s).
2. **Features:** eight numbers describe how strong and how abrupt the motion is:

   | Feature | Meaning |
   |---|---|
   | `acc_std` | spread of the acceleration |
   | `acc_mag_range` | largest minus smallest acceleration magnitude |
   | `acc_step_max`, `acc_step_mean` | largest and average change between two samples |
   | `gyro_std` | spread of the rotation rate |
   | `gyro_dev_max` | largest deviation from the window's average rotation |
   | `gyro_step_max`, `gyro_step_mean` | largest and average change between two samples |

   They do not depend on how the board is mounted or on a constant gyro offset. The logarithm of each is used.
3. **Network:** 8 inputs, layers of 16 and 8 neurons (ReLU), one output (sigmoid). 289 parameters.
4. **Decision:** an output of 0.9 or more raises one event. The next event is possible after three decisions in a row
   below 0.5 (0.3 s of quiet), so one movement gives one alert.

### 10.3 Connection handling

The node retries about every two seconds until the broker answers. The broker address may be an IP address or a host name
that the network's DNS knows. Each board derives its MQTT client ID from its chip ID, so several nodes can share a broker.

While the broker is unreachable, telemetry is discarded. Movement events are kept and sent when it is back (14.1).

### 10.4 Stored settings

Broker address, port and base topic are stored with a checksum in the flash partition `scratch_partition` (the last
256 KB sector of the F767), well away from the program. If the record is missing or damaged, the defaults from
`firmware/Kconfig` apply.

## 11. Train the model on your own movements

The supplied model was trained on **synthetic** movements only. Record your own before relying on it.

1. Install the Python packages:

   ```
   pip install -r ml/requirements.txt
   ```

2. Flash the recorder firmware: `prebuilt/f767zi_iks4a1_recorder.bin`, or build it for any sensor set:

   ```
   west build -p -b nucleo_f767zi firmware -- -DSENSORS=iks4a1 -DCONFIG_NODE_STREAM_RAW=y
   ```

3. With the broker running and the node connected, record what must **not** raise an alert: the node at rest,
   humming machines, footsteps, slow handling. Repeat for each situation.

   ```
   python ml/capture.py normal --seconds 300
   ```

4. Record sudden movements. Make one abrupt movement after each `NOW!`, and vary direction and strength:

   ```
   python ml/capture.py sudden --clips 40
   ```

   If the node uses another base topic, add `--base <topic>`.

5. Train:

   ```
   python ml/train.py --data ml/data
   ```

   A fifth of your recordings is held back for testing. Judge the model by the line
   `your recordings (held out)`, not by the synthetic result. The command rewrites
   `firmware/core/src/model_weights.h`.

6. Rebuild without `CONFIG_NODE_STREAM_RAW` and flash.

| To | Change |
|---|---|
| Get fewer false alarms | raise `THRESHOLD` in `ml/train.py`, or record more `normal` data |
| Miss fewer movements | lower `THRESHOLD`, or record more `sudden` data |
| Use only your recordings | add `--only-real`; needs a good amount of both kinds |

Recordings are CSV files in `ml/data` with the columns `clip,ax,ay,az,gx,gy,gz`. Git ignores this folder by default.

If you change `ml/features.py`, make the same change in `firmware/core/src/features.c` and run `python ml/test_parity.py`.

## 12. Port to another microcontroller or sensor

### 12.1 Another board supported by Zephyr

1. Find the board's name with `west boards`.
2. Copy `firmware/boards/nucleo_f767zi.conf` to `firmware/boards/<board>.conf` and adapt it.
3. For chips from other makers, add their driver module to `name-allowlist` in `firmware/west.yml` and run `west update`.
   If the processor is not an Arm Cortex-M, also install its compiler with `west sdk install -t <toolchain>`.
4. Build with `-b <board>`.

Example, already included, for an STM32H7:

```
west build -p -b nucleo_h743zi firmware -- -DSENSORS=iks4a1
```

Things to check on a new board:

| Topic | Requirement |
|---|---|
| Network | An Ethernet driver. For a Wi-Fi board, configure its Wi-Fi driver and add code that joins the network. |
| I2C | The supplied sensor files use the label `arduino_i2c`. On boards without it, use the board's own I2C label. |
| Stored settings | A flash partition `scratch_partition`. Without one, settings last until reset. **It must not overlap the program.** |
| LEDs, button | Aliases `led0`, `led2` (or `led1`) and `sw0`. All optional. |

### 12.2 Another sensor

Any IMU and temperature sensor with a Zephyr driver works without changing C code.

1. Create `firmware/sensors/<name>.overlay`.
2. Describe the parts, and point the aliases `imu0` and `env0` at them.
3. Build with `-DSENSORS=<name>`.

Example for the older X-NUCLEO-IKS01A3 shield, saved as `sensors/iks01a3.overlay`:

```dts
#include <zephyr/dt-bindings/sensor/lsm6dso.h>

/ {
	aliases {
		imu0 = &imu_lsm6dso;
		env0 = &env_hts221;
	};
};

&arduino_i2c {
	status = "okay";
	clock-frequency = <400000>;

	imu_lsm6dso: lsm6dso@6b {
		compatible = "st,lsm6dso";
		reg = <0x6b>;
		accel-range = <LSM6DSO_DT_FS_8G>;
		accel-odr = <LSM6DSO_DT_ODR_104Hz>;
		gyro-range = <LSM6DSO_DT_FS_1000DPS>;
		gyro-odr = <LSM6DSO_DT_ODR_104Hz>;
	};

	env_hts221: hts221@5f {
		compatible = "st,hts221";
		reg = <0x5f>;
	};
};
```

The properties each part accepts are listed in `zephyr/dts/bindings/sensor/`. Set the IMU to at least 100 samples per
second, ±8 g and ±1000 deg/s to match the training data. Retrain after changing the IMU (section 11).

### 12.3 Without Zephyr

To use STM32Cube HAL, FreeRTOS or anything else, keep `firmware/core` unchanged, compile its five `.c` files, implement
the five functions from section 2.3, and call `node_step()` every 10 ms:

```c
static const struct node_ports ports = {
	.imu_read = my_imu_read, .env_read = my_env_read,
	.publish = my_publish, .report = my_report, .alert = my_alert,
};
static const struct node_config cfg = {.gyro_every = 10, .env_every = 100};
static struct node node;

node_init(&node, &cfg, &ports);
/* then every 10 ms: */
node_step(&node);
```

`firmware/tests/test_core.c` is a complete small example of such a platform.

### 12.4 Upgrade Zephyr

Change `revision` in `firmware/west.yml`, then run:

```
west update --narrow -o=--depth=1
git add zephyr modules
pip install -r zephyr/scripts/requirements-base.txt
west sdk install -t arm-zephyr-eabi
```

`git add` moves the submodules to the new versions. CI fails if they differ from `west.yml`.

Read the migration guide for the new version in Zephyr's documentation, rebuild with `-p`, and repeat the check in section 8.3.

## 13. Tests

| Test | Command | Checks |
|---|---|---|
| Application | `sh firmware/tests/run.sh` | detection, message formats, sensor failure, undelivered events; no board needed |
| Model parity | `python ml/test_parity.py` | the C code gives the same results as Python |
| Whole firmware on a PC (Linux) | `bash firmware/tests/system.sh build/zephyr/zephyr.exe` | sampling, model, MQTT, a broker outage, online status |

GitHub runs all three on each push, and builds every supported board and sensor set (`.github/workflows/ci.yml`).

The first two need a C compiler available as `cc`; on Windows, use WSL. The parity test also needs `ml/requirements.txt`.

**Run the firmware as a Linux program**, with a broker on the same PC:

```
west build -p -b native_sim firmware -- -DSENSORS=sim
./build/zephyr/zephyr.exe
```

If the build finds no suitable compiler, run `export ZEPHYR_TOOLCHAIN_VARIANT=host` first. The program prints the name of a
terminal device (such as `/dev/pts/3`) for the serial commands. Don't run two copies at once: both use the same MQTT
client ID and keep disconnecting each other.

## 14. Reference

### 14.1 MQTT topics

`sensors` is the base topic and can be changed per node.

| Topic | Payload | Rate |
|---|---|---|
| `sensors/temperature` | `{"temperature":22.41}` in deg C | 1 Hz |
| `sensors/humidity` | `{"humidity":45.10}` in % | 1 Hz |
| `sensors/gyro` | `{"x":0.24,"y":1.97,"z":0.13}` in deg/s | 10 Hz |
| `sensors/motion` | `{"event":"movement_detected","confidence":0.97,"seq":3,"age_ms":12}` | once per movement |
| `sensors/status` | `{"online":true,"firmware":"0.2.0","last_reset":"power"}` | on connecting; the broker sends `{"online":false}` when the node disappears |
| `sensors/raw` | ten lines of `ax,ay,az,gx,gy,gz` in g and deg/s | 10 Hz, recorder firmware only |

MQTT 3.1.1. Telemetry is QoS 0 and not retained. `status` is retained.

`motion` is QoS 1: the node keeps the last 32 events until the broker confirms them, but loses them on a reset. `seq` counts
from 1 after each start, and `age_ms` is the time from the movement to sending. An event can, rarely, arrive twice with the same `seq`.
The dashboard patch ignores `age_ms`, so it shows a late event as if it had just happened.

For several nodes, give each its own base topic.

### 14.2 Serial commands

| Command | Effect |
|---|---|
| `node status` | firmware version, last reset, connection, undelivered events, sample and error counts, movements, model output, timing |
| `node broker <address> [port]` | set and store the broker; port 1883 if omitted |
| `node topic <base>` | set and store the base topic, for example `lab/node1` |
| `help` | list all commands |

### 14.3 Build options

Pass them after `--` as `-D<option>=<value>`, or add them to a `.conf` file. Text values need quotes, which is easier in a
`.conf` file.

| Option | Default | Meaning |
|---|---|---|
| `SENSORS` | `iks4a1` | sensor set; command line only |
| `CONFIG_NODE_BROKER` | `"192.168.1.100"` | broker address until one is stored on the node |
| `CONFIG_NODE_BROKER_PORT` | `1883` | broker port until one is stored |
| `CONFIG_NODE_TOPIC` | `"sensors"` | base topic until one is stored |
| `CONFIG_NODE_STATIC_IP` | `""` | fixed address of the node; empty means DHCP |
| `CONFIG_NODE_STREAM_RAW` | `n` | publish every IMU sample for training |
| `CONFIG_NODE_SIM_JOLT_PERIOD` | `15` | seconds between simulated jolts; 0 means button only |

### 14.4 LEDs and buttons (NUCLEO-F767ZI)

| Element | Meaning |
|---|---|
| Green LED (LD1) | connected to the broker |
| Red LED (LD3) | movement detected, on for 1 s |
| Blue button | trigger a jolt; simulated sensors only |
| Black button | reset |

### 14.5 Versions

| Component | Version |
|---|---|
| Zephyr | 4.4.3, fixed in `firmware/west.yml` |
| Zephyr SDK | 1.0.1, selected by Zephyr |
| Windows build confirmed with | Python 3.14.3, west 1.5.0, CMake 4.5.2, GCC 14.3.0 from the SDK |

## 15. Troubleshooting

### Setup and build

| Symptom | Cause and solution |
|---|---|
| `could not find an executable program to extract format 7z` | 7-Zip is not installed or not on the search path. See 4.1 and 4.3, then repeat only `west sdk install`. |
| `where 7z` finds nothing although 7-Zip is installed | The installer does not add itself to the search path. Run the `set "PATH=..."` line from 4.5. |
| `'west' is not recognized` | The Python environment is not active. See 4.5. |
| `zephyr/kernel.h` not found, or no `zephyr` folder | `west update` has not been run or did not finish. |
| `Could NOT find Dtc` | Harmless. The devicetree compiler is used only for extra checks. |
| `git describe failed` | Harmless. The old Git history was left out on purpose. |
| Errors about paths being too long | Clone to a shorter path such as `C:\mn` and repeat section 4. |
| `Could not find a package configuration file provided by "Zephyr"` | Run `west build` from the project folder, after `west update`. |
| `sensors/<name>.overlay does not exist` | Spelling of `-DSENSORS=`. |
| An option change has no effect | Build with `-p`. |

### Flashing and serial port

| Symptom | Cause and solution |
|---|---|
| `The system cannot find the path specified` when copying | The window is in another folder. Use the full path to `zephyr.bin` and check the drive letter. |
| No USB drive appears | Wrong USB connector or a charge-only cable. |
| No text in the serial program | Wrong port, or not 115200 baud. Press the black reset button. |
| Serial port cannot be opened | Another program is using it. |

### Network

| Symptom | Cause and solution |
|---|---|
| No `node address:` line | No Ethernet link or no DHCP server. Check the cable, or use a fixed address (7.3). |
| `no connection to ... (-111)` | The PC answered but refused: Mosquitto is not running, or runs with its default settings (7.2). |
| `no connection to ... (-116)` | No answer: wrong address, PC in another network, or blocked by the firewall. |
| `no connection to ... (-118)` | The address could not be resolved or reached. Use an IP address. |
| Mosquitto reports that the address is already in use | The background service is still running (7.2). |
| It worked yesterday, not today | The router gave the PC a new address. Run `node broker` again, or reserve the PC's address in the router. |
| Connects and disconnects every few seconds | Another client uses the same MQTT client ID. |

### Sensors and dashboard

| Symptom | Cause and solution |
|---|---|
| `IMU not found` | Wiring, shield jumpers (section 9) or wrong `-DSENSORS=`. |
| `temperature sensor ... not found` | As above; for BME280 modules, try address `0x77`. |
| Values look plausible but never react to the board | The simulated-sensor firmware is running. It prints `SIMULATED sensors` at start. |
| Values arrive but movements never appear | The patch from 8.1 is missing in the dashboard. |
| Dashboard connected but empty | Base topics differ. Compare with `node status`. |
| Many false alarms, or movements missed | Retrain on your own recordings (section 11). |

## 16. Status and known limits

**Confirmed**

- The Windows setup in section 4 and the simulated-sensor build in 5.1 were completed on Windows with the versions in 14.5.
- All sensor sets in 5.2 compile for the NUCLEO-F767ZI; the simulated and shield sets also compile for the NUCLEO-H743ZI.
  The example in 12.2 compiles for the F767ZI.
- The firmware ran as a PC program with simulated sensors against Mosquitto and the patched dashboard. In 150 seconds it
  reported all 9 simulated movements, and it reconnected by itself after a broker restart.

**Not yet confirmed.** Update this list after testing:

- [ ] Ethernet, LEDs and stored settings on a real NUCLEO-F767ZI
- [ ] X-NUCLEO-IKS4A1 shield
- [ ] MPU6050 and BME280 modules
- [ ] Detection quality with real movements
- [ ] Any STM32H7 board
- [ ] Version 0.2.0 on any board: watchdog, late delivery of events, `status` topic

**Known limits**

- MQTT has no password or encryption.
- Undelivered events are lost on a reset or power failure.
- Firmware updates need a USB connection.
- The model was trained on synthetic data. Its result on synthetic tests says nothing about real accuracy.
