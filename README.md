# oresat-mag-app

OreSat Zephyr app for the mag card.

This card hosts an IMU on board, with interfaces to external
magnetorquer coils and magnetometers.

Depending on the hardware version of the card, the IMU is either a TDK
ICM-42688 (board v1.0.0) or a Bosch Sensortec BMI-270 (board v1.1.0).
It is important to build and flash the correct version or else the IMU will be inoperative.

The magnetorquer coils connect to the card via J3, J4, and J5.

The magnetometers are located on the +Z and optionally also the -Z
end caps, which are daughter boards to the +Z and -Z end cards. The
signals to them are MAG_PWR, MAG_SCL, and MAG_SDA, which route over
the backplane -- there are NO connectors for them on the mag card.
Further, these signals are only usable when the mag card and end card(s)
are powered by the OPD over the backplane -- you cannot test the
magnetometers with the mag card only powered by the debug connector.

# Building and flashing
Ensure you are in the `mag` directory (`cd src/oresat/firmware/apps/mag`) prior to building.

> **NOTE 1:**
>   The `mcxn947_mag_card` v1.1.0 is now the default. It normally does not need to be specified.

> **NOTE 2:**
>   If you are building for obsolete mag card hardware v1.0.0, you must specify it using the Zephyr board revision syntax:
>   [Zephyr Board Revision Syntax] for every combination of features.

> **NOTE 3:**
>   You no longer need to specify the board revision nor the location of BOARD_ROOT when building with
>   MCUBOOT support (sysbuild). This is now done for you in the local file `sysbuild/CMakeLists.txt`.

| Board And Features | Build Command                                         |
| ------------------ | ----------------------------------------------------- |
| mcxn947_mag_card v1.1.0 | `west build -p always -- -DCONFIG_MCUBOOT_ALLOWED=n` |
| mcxn947_mag_card v1.1.0 with shell | `west build -p always -- -DEXTRA_CONF_FILE=overlay_shell.conf -DCONFIG_MCUBOOT_ALLOWED=n` |
| mcxn947_mag_card v1.1.0 with MCUboot | `west build -p always --sysbuild` |
| |
| mcxn947_mag_card v1.0.0 | `west build -p always -b mcxn947_mag_card@1.0.0/mcxn947/cpu0 -- -DCONFIG_MCUBOOT_ALLOWED=n` |
| mcxn947_mag_card v1.0.0 with shell | `west build -p always -b mcxn947_mag_card@1.0.0/mcxn947/cpu0 -- -DEXTRA_CONF_FILE=overlay_shell.conf -DCONFIG_MCUBOOT_ALLOWED=n` |
| mcxn947_mag_card v1.0.0 with MCUboot | `west build -p always -b mcxn947_mag_card@1.0.0/mcxn947/cpu0 --sysbuild` |

> NOTE: the section below only gives general instructions. Specific steps below (like for setting the CAN node id) are self-contained
>   in the section.

# Building and flashing without the bootloader
This runs the build and the flash faster when working in the lab.
However, this will of course not be able to be remotely updated over
CAN.

## First build

For the first build, or when previously running with the bootloader:
```
$ west build -p <remainder of desired build from table above...>
$ west flash --erase
```

> NOTE: the `--erase` option will lose the settings data that stores a
>   non-default CAN node id.

## Subsequent builds:
```
$ west build
$ west flash
```

#### Flashing

Flashing is done via [probe-rs](probe.rs). Follow their [installation instructions](https://probe.rs/docs/getting-started/installation/).
Once installed, follow their [probe setup instructions](https://probe.rs/docs/getting-started/probe-setup/).

If you have previously installed probe-rs and are on an old version (v<0.32), make sure you follow their uninstalling procedure and use their most up-to-date release.

Flash the build using `west flash`.

To fully erase before flashing, do `west flash --erase`

#### pyOCD

Alternatively, flashing or debugging can be done with [pyOCD](github.com/pyocd/pyocd). By default pyOCD does not have support for the mcxn947.
However, it can be added via a [device family pack](https://support.arm.com/documentation/109350/v6/CMSIS/Basic-concepts/CMSIS-Pack) (DFP). Installing DFPs is accomplished using `cpackget`,
a command line Open-CMSIS-Pack package installer.

If you haven't already, install or upgrade to the latest version of pyOCD (>=0.47.0).

##### Setting up cpackget and Downloading the DFP

Go to the [releases page](https://github.com/Open-CMSIS-Pack/cpackget/releases) and download a stable version. Extract and copy the `cpackget` executable into a location on your path.

Do `cpackget` in a terminal to ensure it has worked. You should see something like:

```sh
cpackget version 2.3.0 (C) 2021-2023 Linaro, 2024-2026 Arm Ltd.
```

Along with some help text. To download the device family pack for our mcxn947, do this in a terminal:

```sh
cpackget add NXP::MCXN947_DFP
```

You should see output like this:

```sh
I: Adding pack "NXP::MCXN947_DFP"
I: Extracting files to /home/will/distroboxes/oresat-zephyr/.cache/arm/packs/NXP/MCXN947_DFP/26.09.00...
```

Take note of where it extracted the files to. It should be `$HOME/.cache/arm/packs/`. pyOCD needs to know where these packs are located, so add this to your .bashrc:

```sh
export CMSIS_PACK_ROOT=$HOME/.cache/arm/packs
```

If it extracted elsewhere, you may want to look into why, but ultimately $CMSIS_PACK_ROOT needs to be set to where the packs are located.

##### Using pyOCD with west

Flashing:
```sh
west flash -r pycod
```

Debugging:
```sh
west debug -r pyocd
```

RTT:
```sh
west rtt -r pyocd
```

##### When You Might Want to Use pyOCD Instead of probe-rs

At the time of writing `probe-rs` does not support [rtos aware debugging](https://www.segger.com/products/debug-probes/j-link/tools/j-link-gdb-server/thread-aware-debugging/) while `pyOCD` does.
`pyocd`, as it is a more mature tool than `probe-rs`, also has additional features like `pyocd commander` that may at times be useful.

`probe-rs` is selected as the default runner because it supports the mcxn947 without any additional DFP management.

# Setting the CAN node id
This can be done through a terminal with the Zephyr shell enabled. This **must be set** to the
correct number expected by the C3 card. Use `oresat-configs cards` to check which number to use.

This requires three steps in practice:
1. Build and flash with the `overlay_shell.conf` configuration file applied
1. Enter the CAN node id in the terminal
1. Build and flash again without the `overlay_shell.conf` without erasing the chip

## Enabling the shell
Do a build with the `overlay_shell.conf` file as a parameter to `west build`:
```
$ west build -- -DEXTRA_CONF_FILE=overlay_shell.conf -DCONFIG_MCUBOOT_ALLOWED=n
```
Flash as explained earlier.

## Using the shell
The terminal will continue to show whatever log messages are currently enabled.
But it will also show, at the bottom of the scroll, a prompt:
```
uart:~$
```

> NOTE: with the shell enabled, the normal control loop taking setpoints over CAN for
>   magnetorquer current is disabled, and replaced with test code. See the commands starting with **mt**.

Commands:
- `help` for help. There are many commands included by Zephyr itself not listed below.

- `nodeid`<enter> to see the current nodeid.
  Change the node id by entering `nodeid <N>` where N is the desired node id in decimal.
  The value is then stored in the settings partition, so as long as you do not do a full chip erase,
  it will be remembered.

- `accelcal [reset]`<enter> to do initial accelerometer calibration without the reset option.
  NOTE: this command is not implemented for the ICM-42688 interface on mag card v1.0.0.

  The unit must be stationary, with it vertical (as if it were plugged into the satellite backplane),
  with the backplane connector J1 lowermost, and the debug connector J2 uppermost. In other words,
  the +X axis should be downward towards the center of the Earth.
  The command without the reset option takes approximately 1 second to run.

  If the accelerometer has already been calibrated, add the optional reset parameter: `accelcal reset`<enter>.
  This will take approximately 10 seconds to run.

  Once calibrated, the values obtained are considered an offset from 0 to be subtracted from future
  measurements. Like the `nodeid`, the calibration values are stored in the settings partition.

- `gyrocal [reset]`<enter> to do initial gyroscope calibration without the reset option.

  The unit must be stationary. The command without the reset option takes approximately 1 second to run.

  If the gyroscope has already been calibrated, add the optional reset parameter: `gyrocal reset`<enter>.
  This will take approximately 10 seconds to run.

  Once calibrated, the values obtained are considered an offset from 0 to be subtracted from future
  measurements. Like the `nodeid`, the calibration values are stored in the settings partition.

- `mtmode [<num>|name] [<axis>]`<enter> to get or set the test mode.
  - 0 TM_OFF: only other shell commands active; useful to stop the TM_LOOP_RAMP mode
  - 1 TM_ADC: read and display ADC sense channels
  - 2 TM_CURRENT: read and display current sense measurements
  - 3 TM_LOOP: run mt control loop
  - 4 TM_LOOP_RAMP: run mt control loop while ramping target

- `mtpwm [<axis>] [<new duty cycle value>]`<enter> to get or set an axis's PWM output value. This is only
  for experimentation in the lab, and is not stored to settings.

- `frqpwm [<axis>] [<new frequency in Hz>]`<enter> to get or set an axis's PWM frequency. This is only for
  experimentation in the lab, and is not stored to settings.

- `ua2pwm <axis> <target current in uA>`<enter> to set the output current for an axis.
  This exercises the closed loop control of PWM to set a current. This is similar to the non-shell normal
  operating mode, except the target current is set via the terminal, rather than over CAN.

## Rebuilding to remove shell
Build again, using whatever options you need as explained in the document.

> NOTE: do not use the `--erase` parameter with `west flash` or you will lose the change you
> just made with the shell.

# Building and flashing with bootloader
```
$ west build -p --sysbuild
$ west flash --erase
```
This will build two binaries: one for the bootloader, and one for the application.
The flashing step will be done automatically in two parts to flash these two binaries.

> NOTE: The app flashing step will run slowly: this is normal.

## CAN flashing script
The `flash_canopen.py` script can be used to test flashing over CAN on the desktop.

```
    $python3 flash_canopen.py --help
usage: flash_canopen.py [-h] [--serial-port SERIAL_PORT] [--channel CHANNEL] [--bitrate BITRATE] [--node-id NODE_ID] [--bin BIN_PATH] [--block-transfer] [--download-buffer-size DOWNLOAD_BUFFER_SIZE]
                        [--status-timeout STATUS_TIMEOUT] [--bootup-timeout BOOTUP_TIMEOUT] [--sdo-timeout SDO_TIMEOUT] [--sdo-retries SDO_RETRIES] [--confirm] [--no-confirm] [--request-crc]
                        [--throttle-delay THROTTLE_DELAY] [--debug]

options:
  -h, --help            show this help message and exit
  --serial-port SERIAL_PORT
  --channel CHANNEL
  --bitrate BITRATE
  --node-id NODE_ID
  --bin BIN_PATH
  --block-transfer
  --download-buffer-size DOWNLOAD_BUFFER_SIZE
  --status-timeout STATUS_TIMEOUT
  --bootup-timeout BOOTUP_TIMEOUT
  --sdo-timeout SDO_TIMEOUT
  --sdo-retries SDO_RETRIES
  --confirm
  --no-confirm
  --request-crc
  --throttle-delay THROTTLE_DELAY
  --debug               Enable verbose CAN logging
```

This example flashes the mag app firmware to a CANable adapter on ttyACM1, where the mag card is running
the default CAN id of 124.
```
$ python3 flash_canopen.py --serial-port /dev/ttyACM1 --bin  build/mag/zephyr/zephyr.signed.bin --node-id 124
```

> NOTE: The CAN id must be changed to the proper one for this card before the
>  C3 can access it.

[Zephyr Board Revision Syntax]:https://docs.zephyrproject.org/4.4.1/develop/application/index.html#building-for-a-board-revision

