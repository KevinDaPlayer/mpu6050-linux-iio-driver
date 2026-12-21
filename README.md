# MPU-6050 Linux IIO Driver

An out-of-tree Linux kernel driver for the MPU-6050 six-axis IMU on Raspberry Pi. The C module exposes acceleration and angular velocity through the Industrial I/O (IIO) subsystem. A Python terminal monitor reads the same sysfs attributes available to any user-space application, logs samples to CSV, and generates SVG plots.

[Quick start](#quick-start) · [Driver implementation](#driver-implementation) · [Experimental results](#experimental-results) · [Version history](#version-history)

![Terminal showing a horizontal turn with a Z-axis angular velocity of +265.587 degrees per second](docs/images/rotation.png)

**Why the gyroscope range changed.** Early tests at ±250 °/s hit the signed 16-bit limits during fast turns. With the range increased to ±500 °/s, the driver captured the +265.587 °/s reading shown above. The wider range halves the sensitivity from 131 to 65.5 counts per °/s.

## Features

- **Kernel driver** — I²C device identification, range configuration, signed register reads, and six IIO channels.
- **Live monitor** — raw counts, physical units, signed bar graphs, acceleration magnitude, and a motion indicator.
- **Data logging** — timestamped CSV records with a clipping flag and a two-panel SVG plot for each run of at least two samples.
- **Offline analysis** — regenerate a plot from an existing CSV with Python 3 and its standard library.

## System architecture

![Data flow from the GY-521 through the Raspberry Pi I²C bus, kernel driver, IIO and sysfs to the Python monitor, terminal, CSV and SVG files](docs/images/architecture.png)

The diagram follows measurement data. A read request travels in the opposite direction. For example, reading `in_accel_x_raw` invokes the driver's `read_raw()` callback, which reads the X-axis register pair starting at `0x3B`. The application receives a signed integer and applies the scale supplied by IIO.

## Hardware setup

The final tests used a **Raspberry Pi 3 Model B+ Rev 1.3**, a GY-521 module, and four jumper wires. The photo shows the earlier Model B setup, which uses the same physical header pins.

<img src="docs/images/wiring.png" alt="GY-521 connected to the Raspberry Pi 3 Model B during initial bring-up" width="500">

Power off and unplug the Pi before wiring. Use the **physical pin numbers** in the second column.

| GY-521 | Physical pin | Raspberry Pi signal |
| --- | ---: | --- |
| VCC | 1 | 3.3 V |
| GND | 6 | Ground |
| SDA | 3 | GPIO 2 / SDA1 |
| SCL | 5 | GPIO 3 / SCL1 |

The demo expects I²C bus 1 and address `0x68`. The tested module used the default low AD0 state. INT, XDA, and XCL were unused.

## Quick start

### Plot a recording without hardware

Clone the repository on a machine with Git and Python 3. The example writes the SVG into a temporary directory so the tracked plot stays unchanged.

```bash
git clone https://github.com/KevinDaPlayer/mpu6050-linux-iio-driver.git
cd mpu6050-linux-iio-driver
plot_dir=$(mktemp -d)
cp results/v3_20261220_193131_530019.csv "$plot_dir/"
python3 demo.py --plot "$plot_dir/v3_20261220_193131_530019.csv"
```

Open the SVG at the path printed by the script. To run the live demo, use a checkout on the Pi and continue below.

### Build on the Raspberry Pi

The tested system ran Debian GNU/Linux 13 (Trixie), arm64 kernel `6.18.65+rpt-rpi-v8`, GCC 14.2, and GNU Make 4.4.1. Other kernel versions may require driver changes.

Enable I²C in the Pi configuration and reboot if necessary. Install the build tools and the kernel headers **matching the running kernel**. From the repository root, check that both paths exist before building.

```bash
ls -l /dev/i2c-1
ls -ld "/lib/modules/$(uname -r)/build"
make
modinfo -F version ./mpu6050.ko
```

The expected module version is `3.0`. Project release `v4.0` adds the automated demo and plotting tools while retaining the v3.0 kernel driver.

### Run the live demo

```bash
python3 demo.py --uncal
```

The script uses `sudo` when it needs to load `industrialio` and `mpu6050.ko` or create the I²C client. It checks the module version, the client at `1-0068`, and the IIO device name `my_mpu6050`. If another device owns the address, the script stops and leaves the binding in place.

1. Hold the board still and observe which axis carries most of the gravity component.
2. Tilt it sideways, then forward. Watch the acceleration bars shift.
3. Turn the board about its Z axis, then stop. Watch GZ return toward zero.
4. Press **Ctrl+C** to finish logging. The CSV and SVG share a filename stem under [results/](results/). The driver remains loaded.

| Command | Behavior |
| --- | --- |
| `python3 demo.py --uncal --samples 100` | Capture 100 samples without applying calibration. |
| `python3 demo.py` | Use `calibration.json` if present and run until interrupted. |
| `python3 demo.py --calibrate` | Start the interactive six-position routine and save device-specific coefficients. |
| `python3 mpu_monitor.py --samples 100` | Run the standalone monitor after the IIO device has been registered. |

### Inspect the driver directly

The kernel assigns the IIO device number at registration. This example finds the device by name and prints the raw X-axis acceleration and both scales.

```bash
for dev in /sys/bus/iio/devices/iio:device*; do
    [ -r "$dev/name" ] || continue
    [ "$(cat "$dev/name")" = my_mpu6050 ] || continue
    echo "$dev"
    cat "$dev/in_accel_x_raw" "$dev/in_accel_scale" "$dev/in_anglvel_scale"
done
```

If the loop prints nothing, inspect `sudo dmesg | tail -20` and check the wiring, bus number, address, and driver binding.

## Driver implementation

[mpu6050.c](mpu6050.c) implements the kernel module. The [Makefile](Makefile) builds it against the running kernel. [demo.py](demo.py) handles startup, unit conversion, display, logging, and plotting. [mpu_monitor.py](mpu_monitor.py) provides the earlier standalone monitor.

| Stage | Implementation |
| --- | --- |
| Probe | Read `WHO_AM_I` at register `0x75`, expect `0x68`, and reject an unexpected identity with `-ENODEV`. |
| Configure | Wake the device and select ±2 g for acceleration and ±500 °/s for angular velocity. |
| Register | Expose three `IIO_ACCEL` and three `IIO_ANGL_VEL` channels in direct mode. |
| Read | Protect each bus read with a mutex, swap the register byte order, check for a transfer error, then cast the successful value to `s16`. |

Checking for a bus error **before** casting preserves negative measurements. The mutex protects one transaction at a time. Each CSV row combines six sequential reads, so the axes can represent slightly different instants during fast motion.

### Units and motion detection

| Quantity | Conversion used by the monitor |
| --- | --- |
| Acceleration (m/s²) | `raw × in_accel_scale` |
| Angular velocity (°/s) | `raw × in_anglvel_scale × 180 / π` |
| Acceleration magnitude (g) | `sqrt(ax² + ay² + az²) / 9.80665` |

The monitor displays `MOVING` when the angular velocity magnitude exceeds 8 °/s or the change in the acceleration vector exceeds 1.2 m/s² between consecutive readings. A 0.5 s hold reduces flicker. The CSV field `clipped` is set when any raw channel equals −32768 or 32767.

## Experimental results

### Tilt, rotation, and recovery

Each row is one **uncalibrated** observation from the terminal. AX–AZ are in m/s² and GX–GZ are in °/s. The dominant axis depends on board orientation.

| Motion | AX | AY | AZ | GX | GY | GZ |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Initial rest | 2.890 | 1.743 | 10.329 | 0.733 | −0.336 | −1.206 |
| Side tilt | 1.930 | **7.740** | 8.222 | −3.252 | −1.252 | −7.756 |
| Forward tilt | **12.756** | 2.377 | 3.117 | −12.855 | **−212.015** | −27.343 |
| Horizontal turn | 0.747 | 0.292 | 10.197 | 37.206 | −5.328 | **265.587** |
| After stopping | 1.870 | 2.382 | 10.415 | 1.252 | −0.611 | **0.550** |

![Terminal after the board stopped, showing STILL and +0.550 degrees per second on GZ](docs/images/stopped.png)

The Z-axis angular velocity fell from +265.587 to +0.550 °/s after the turn. At rest, acceleration magnitude was 1.108 g initially and 1.106 g after stopping. Both readings exceed the expected 1 g. These snapshots demonstrate the response to motion but cannot establish absolute accuracy or identify the source of the offset.

### Short recording · 114 samples over 11.3 seconds

The first three seconds show relatively little motion. Several direction changes follow, then angular velocity settles near zero. The final acceleration components differ from the initial values, consistent with a change in resting orientation.

![Three-axis acceleration and angular velocity during an 11.3-second motion sequence](results/v3_raw_20261220_205045_438711.svg)

[Short recording (CSV)](results/v3_raw_20261220_205045_438711.csv)

### Extended recording · 3,037 samples over 304.0 seconds

The application logged **9.99 records per second** on average. This measures user-space throughput. The sensor's internal sampling frequency cannot be inferred from the row count. Several peaks approach the gyroscope range around 230–250 s. Check the CSV clipping flag before classifying a peak as saturated.

![Five-minute recording of acceleration and angular velocity across the X, Y, and Z axes](results/v3_20261220_193131_530019.svg)

[Extended recording (CSV)](results/v3_20261220_193131_530019.csv) · [Browse all recordings](results/)

## Version history

| Milestone | Change |
| --- | --- |
| `v1.0` | Bind an I²C client and verify the chip identity. |
| `v2.0-dev` | Initialize the sensor and read six axes periodically in the kernel. |
| `v2.0` | Record the [periodic sampling test](results/v2_test.txt). |
| `v3.0` | Register direct-mode IIO channels and increase the gyroscope range. |
| `v3.1` | Add the terminal monitor and CSV recording. |
| `v4.0` | Automate driver startup and generate SVG plots. |

## Future work

- **Validate calibration.** Run the existing six-position routine and compare acceleration magnitude error and stationary gyroscope bias on independent poses. The recordings above were collected without calibration.
- **Reduce timing skew.** Use a data-ready interrupt and a burst read to capture all six axes in a timestamped IIO buffer. Compare sample interval jitter and missed samples against the direct-mode implementation.
