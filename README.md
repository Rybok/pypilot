# PyPilot - Open Source Marine Autopilot

## Installation

Clone the repository by running the following command:

```
git clone https://github.com/pypilot/pypilot
```

### Dependencies (on raspberry pi)

```
sudo apt install gettext libgpiod-dev
```

### Sense HAT (C)

`pypilot` and `pypilot_boatimu` probe I2C for a Waveshare Sense HAT (C) before they open RTIMU. The HAT is used when its QMI8658C (accelerometer and gyroscope, address `0x6B` or `0x6A`) and AK09918C (magnetometer, `0x0C`) both answer. Bus 1 is tried first, then bus 0. Any other board, including the inertial sensors on a pypilot hat, keeps using RTIMU.

The autopilot does not read the HAT's barometer, humidity sensor, color sensor, or ADC. `pypilot_sense_environment` publishes the barometer and humidity sensor to Signal K; see Usage.

Enable I2C and install the SMBus package. Without `python3-smbus` the probe is skipped and RTIMU is used.

```
sudo apt install python3-smbus
```

Turn on I2C in `raspi-config` (Interface Options) and reboot. A successful probe prints `Using Sense HAT (C)`.

Accelerometer, compass, and gyro-bias calibration are the same boatimu values as with RTIMU. Use `pypilot_calibration` or the web client.

### Build and Install
```
cd pypilot
sudo pip install .[optimize,ui,hat,web] --break-system-packages
```

### Install data (fonts and 3d boat rendering, optional but nice)

git clone https://github.com/pypilot/pypilot_data
cd pypilot_data
sudo pip install . --break-system-packages


### Configuration

You may want to run pypilot as a service, see the scripts/debian directory, eg:
sudo cp -rv scripts/debian/etc/systemd /etc
sudo systemctl daemon-reload

## Usage

Most of the scripts can be run individually as standalone 
or test programs, some function as clients, other as servers

### servers (only one executes at a time)

These server scripts can be run as tests:
* execute this script directly

`pypilot -- autopilot`

instead of running the complete autopilot these scripts provide a server with specific functionallity.

`pypilot_boatimu`    -- imu specific to boat motions
                      includes automatic 2d/3d calibration and alignment of magnetic sensors
                      * useful for testing the imu (gyros) or even just reading gyros
                      * prints `Using Sense HAT (C)` when that board is the sensor,
                        otherwise it loads RTIMU from `RTIMULib.ini`
                      
`pypilot_servo`   --   use to test or verify a working motor controller is detected,
                      can be used to control and calibrate the servo

### clients (run as many of these to connect to a server):

`pypilot_control` -- simple interface to command autopilot

`pypilot_calibration` -- interactive gui for all autopilot calibrations

`pypilot_client_wx` -- graphical client (wx widgets)

`pypilot_scope` -- plot client with wx widgets (for checked listbox)

`pypilot_client` -- console client

`pypilot_hat` -- autopilot control interface using GPIO pins, with web configuration on port 33333

`pypilot_web` -- python flask application for browser autopilot control

`pypilot_sense_environment` -- read the Sense HAT (C) barometer (LPS22HB, `0x5C`) and humidity sensor (SHTC3, `0x70`) and publish cabin pressure, temperature, and relative humidity to Signal K. Runs beside the autopilot and does not touch the IMU addresses. Needs the `signalk` extra (`requests`, `websocket-client`). With server security on, approve the "pypilot sense hat" access request once; the token is stored in `~/.pypilot/signalk-sense-token`.

```
pypilot_sense_environment --host localhost
```
