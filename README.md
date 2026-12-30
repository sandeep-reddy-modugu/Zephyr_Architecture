# Motion node

Firmware for a sensor node that detects sudden movements with a small neural network on the
microcontroller and reports them over MQTT to the CrossPlatform_IoT_Dashboard.

Board: NUCLEO-F767ZI. Sensors: X-NUCLEO-IKS4A1 shield, or MPU6050 + BME280 modules, or simulated.

## How it is layered

| Layer | Folder | Knows about | Changes when |
|---|---|---|---|
| Application: model, detection, message formats | `firmware/core` | nothing but C | the behaviour changes |
| Contract between the two | `firmware/core/include/ports.h` | - | rarely |
| Platform: RTOS, network, MQTT, flash, shell | `firmware/platform/zephyr` | Zephyr | you leave Zephyr |
| Microcontroller board | `firmware/boards/<board>.conf` | one board | you change the microcontroller |
| Sensor set | `firmware/sensors/<set>.overlay` | the parts and their wiring | you change a sensor |
| Training | `ml` | Python | you retrain |

`core` reaches the outside only through five functions: `imu_read`, `env_read`, `publish`, `report`, `alert`.

**New microcontroller.** Pick any board Zephyr supports, add `boards/<board>.conf`, build with
`-b <board>`. Example included: `nucleo_h743zi` (STM32H7). Boards without Ethernet need another
network driver configured there.

**New sensor.** Copy a file in `sensors/`, name the part, and point the aliases `imu0` and `env0` at it.
Any IMU and temperature sensor with a Zephyr driver works without C changes.

**No Zephyr at all** (STM32Cube HAL + FreeRTOS, for example). Keep `core`, write the five functions, and
call `node_step()` every 10 ms.

## 1. Try it today, without sensors

1. On the PC, start the broker: `mosquitto -c broker/mosquitto.conf -v`. The file matters: by default
   Mosquitto refuses connections from other devices. Allow port 1883 in the firewall.
2. Connect the board to your router by Ethernet and to the PC by USB (the ST-LINK connector).
3. Copy `prebuilt/f767zi_simulated_sensors.bin` onto the USB drive that the board shows up as.
4. Open the board's serial port at 115200 baud and enter the PC's address:

       node broker 192.168.1.20
       node status

   It is stored on the board. The board stops for about two seconds while saving.
5. Start the dashboard. A simulated jolt comes every 15 s and when you press the blue button.

LEDs: green = connected to the broker, red = movement (1 s).

Board plugged straight into the PC with no router: build with `-DCONFIG_NODE_STATIC_IP=\"192.168.50.2\"`
and give the PC's Ethernet port 192.168.50.1.

## 2. Add movement alerts to the dashboard

The published dashboard does not listen to `sensors/motion`. In your dashboard repository:

    git apply path/to/dashboard/motion-alerts.patch

Then rebuild. It adds a red alert banner, a movement count and the last movement time.

## 3. Fit the real sensors

- **X-NUCLEO-IKS4A1**: plug it onto the Arduino header. Jumpers: J4 1-2 and 11-12, J5 1-2 and 11-12.
  Flash `prebuilt/f767zi_iks4a1.bin`.
- **MPU6050 + BME280**: SCL to D15, SDA to D14, 3V3, GND. Flash `prebuilt/f767zi_mpu6050_bme280.bin`.

`node status` shows sensor errors, movements and the model's current output.

## 4. Build it yourself

Install Zephyr's host tools first (https://docs.zephyrproject.org/latest/develop/getting_started/,
only the "Install dependencies" step). Then, in this folder:

    python -m venv .venv
    .venv\Scripts\activate            (Linux/macOS: source .venv/bin/activate)
    pip install west
    west init -l firmware
    west update --narrow -o=--depth=1
    pip install -r zephyr/scripts/requirements-base.txt
    west sdk install -t arm-zephyr-eabi

    west build -p -b nucleo_f767zi firmware -- -DSENSORS=iks4a1
    west flash

`SENSORS` is `iks4a1`, `mpu6050_bme280` or `sim`. `west flash` needs STM32CubeProgrammer; copying
`build/zephyr/zephyr.bin` to the board's USB drive also works.

On Linux the firmware also runs as a program: `west build -p -b native_sim firmware -- -DSENSORS=sim`,
then `build/zephyr/zephyr.exe` with a broker on the same PC.

## 5. Train on your own movements

The shipped model was trained on **synthetic** movements only. Before relying on it, record your node:

    pip install -r ml/requirements.txt
    (flash prebuilt/f767zi_iks4a1_recorder.bin, or build with -DCONFIG_NODE_STREAM_RAW=y)
    python ml/capture.py normal --seconds 300
    python ml/capture.py sudden --clips 40
    python ml/train.py --data ml/data

Put everything that must *not* alarm into the `normal` recordings: fans, footsteps, doors. Training
prints how the model does on recordings it has not seen, and rewrites `model_weights.h`. Rebuild and
flash the normal firmware.

`THRESHOLD` in `ml/train.py` trades missed movements against false alarms.

## Model

100 Hz, 0.5 s window, a decision every 0.1 s. Eight features (strength and abruptness of acceleration
and rotation) feed a 16-8-1 network with 289 parameters. Features ignore how the board is mounted and the
gyro's offset. One movement gives one event; the next counts after 0.3 s of quiet.

If you change `ml/features.py`, change `core/src/features.c` too and run `python ml/test_parity.py`.
`sh firmware/tests/run.sh` tests the application on a PC. `.github/workflows/ci.yml` runs all tests and
builds every supported combination on each push.

## MQTT

| Topic | Payload | Rate |
|---|---|---|
| `sensors/temperature` | `{"temperature":22.41}` | 1 Hz |
| `sensors/humidity` | `{"humidity":45.10}` | 1 Hz |
| `sensors/gyro` | `{"x":0.24,"y":1.97,"z":0.13}` | 10 Hz |
| `sensors/motion` | `{"event":"movement_detected","confidence":0.97,"seq":3,"age_ms":12}` | per movement |
| `sensors/status` | `{"online":true,"firmware":"0.2.0","last_reset":"power"}` | on connecting; `{"online":false}` when lost |
| `sensors/raw` | 10 lines of ax,ay,az,gx,gy,gz | 10 Hz, recorder only |

Several nodes: give each its own base topic with `node topic lab/node1`, and enter the same in the dashboard.

Limits: no password or encryption yet, so keep it on a trusted network. Movements that happen while
the broker is unreachable are kept (the last 32, until a reset) and sent later; `age_ms` says how long ago they happened.
