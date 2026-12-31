![GitHub Release](https://img.shields.io/github/v/release/Jordi1990/openamber)

![HomeAssistant example](/docs/images/logo-512x512.png)

# OpenAmber
Open source control firmware based on ESPHome for Itho Daalderop Amber heat pump, replaces the WinCE controller with an ESP32.

![UI](/docs/images/home.jpg)

![UI](/docs/images/Bracket-Assembly-Front.jpeg)

![Settings](/docs/images/openamber-settings.png)

### HomeAssistant dashboard example
![HomeAssistant example](/docs/images/openamber-hass-example.png)

A community dashboard that mirrors the Waveshare display in Home Assistant (all pages, Dutch/English/German) is available at [Spirituso/openamber-display-card](https://github.com/Spirituso/openamber-display-card). It is unofficial and maintained separately.

### Supply temperature regulation with PID-based compressor Hz modulation
![Supply temperature regulation with PID-based compressor Hz modulation](/docs/images/openamber-pid.png)

## Features
- Domestic Hot Water/Three way valve control
- Heating
- Cooling
- Pump P0 full PWM control on customizable interval/duration/speed, including optional PID control on heating delta-T.
- Compressor modulation based on PID controller.
- Configure maximum power modes
- Frost protection in 2 stages (similair to original software).
- Software thermostat based on Tr sensor.
- Room temperature from a Bluetooth sensor or from Home Assistant (Waveshare displays): choose "Extern" as room temperature source and fill the number "Ruimtetemperatuur extern" from Home Assistant, for example with an automation that calls `number.set_value`. The outdoor humidity of the custom defrost works the same way with "Luchtvochtigheid buiten extern".
- Heat curve(5-points).
- Zone 2 support
- Mixing zone 1 and zone 2 supported
- Backup heater
- External backup heater (Hybrid setup)
- Boost after defrost using backup heater.
- Optional defrost on water from the DHW tank when the heating circuit is too cold to defrost on
- Optional maximum DHW duration: with heat demand a long DHW run is interrupted for a period of space heating; the maximum is set like a heating curve on the outside temperature, with no maximum above the mild temperature
- Sensors for error codes
- Support external thermostats (Heating/Cooling input)
- Support SG-Ready
- Support EEBUS
- Customizable defrost parameters
- Customizable fan speed

## Todo
- Support OpenTherm thermostats
- .. More

## Hardware
The firmware can be used on any ESP32 with an RS485 board.

### Off-the-shelf boards:

#### Waveshare ESP32-S3 Touch LCD 5'' (https://www.waveshare.com/wiki/ESP32-S3-Touch-LCD-5) (1024x600 resolution is preferred)
Binary: openamber-esp32s3

This is the preferred replacement for the WinCE controller as there is a touchscreen, RS485 and 24V input available.
So the controller can be powered by the same cables which are now powering the WinCE controller.
A 3D printed bracket to mount it properly is required. For more detail on how to integrate this screen module into the control unit, read the [Waveshare integration manual](docs/waveshare-screen-integration.md). 3D models for the bracket can also be found there, including a shop where the brackets can be ordered.

![UI](/docs/images/openamber-waveshare-display-ui.png)

#### Itho Daalderop Amber Control Module (https://electropaultje.nl/product/itho-daalderop-amber-control-module/)
Binary: openamber-esp32

This can be used to run OpenAmber however it is not an ideal replacement of the WinCE Controller as there is no screen.

## Installation
**Software**

Download release to flash through web interface(*ota.bin) or from ESP web tools(*factory.bin), or copy src files into ESPHome config directory and flash it through ESPHome builder.
Connect to the OpenAmber access point(password openamber) to setup WiFi.

**Updates and beta versions**

OpenAmber checks for new firmware itself and shows it in Home Assistant and on the display (Systeem). The setting *Updatekanaal* (in Home Assistant, or on the display under Systeem) chooses which versions you are offered:
- *Stabiel* (default): stable releases only, such as `0.10.0`.
- *Beta*: beta versions such as `0.10.0-beta.1` as well, and the final release once it is out.

On a beta you can switch back to *Stabiel*: the display then offers *Stabiel installeren* to install the latest stable release.

**Display language**

The display UI is available in Dutch, German and English. Every build contains all three; choose the language on the display under Settings > General > Display > Language, or with the `Display taal` select in Home Assistant. The choice is kept across reboots and applies immediately.

`ui_language` (nl, de or en) in the substitutions of your device YAML sets the default language:

```yaml
substitutions:
  ui_language: de   # nl (default), de or en
```

Translations live in `src/openamber/ui/i18n/translations.yaml`. After editing that file, run `python3 tools/i18n.py generate` and `python3 tools/i18n.py check`.

**Physicial connection**

Remove modbus cables from port 7 and 8 of the WinCE module and connect them to the ESP32 RS485 board.

Remove A and B modbus wires from WinCE Controller

![Remove A and B modbus wires from WinCE Controller](/docs/images/wince-modbus-wires.png)

Connect wires to your hardware RS485 port (Itho Daalderop Amber Control Module used in picture

![Connect wires to your hardware RS485 port (Itho Daalderop Amber Control Module used in picture)](/docs/images/itho-module-install.png)

When using the Waveshare ESP32-S3 Touch LCD 5'' you need to set the RS485 resistor dip switch to ON state. Connect the modbus to RS485 A and B. For power move the 24V positive, GND and FG of the WinCE to the VIN, GND and GND pins of the display.

## How can I contribute?
- Test and provide feedback/bugs/suggestions

## Modbus addresses overview
### Inside unit (Address 11)
#### Read
| Address    | Function                            |
|:----------:|:-----------------------------------:|
| 1099–1113  | Output readback registers (see Write table below for mapping; polled every 15s to monitor for failsafe / reboot) |
| 1199       | Room temperature (Tr)               |
| 1200       | DHW Temperature (Tw)                |
| 1201       | Heat/Cool water temperature (Tc)    |
| 1202       | Outlet water temperature (Tuo)      |
| 1203       | Inlet water temperature (Tui)       |
| 1204       | Outdoor coil temperature (Tp)       |
| 1207       | Outdoor coil temperature (Tv1)      |
| 1211       | SmartGrid Ready SGA                 | 
| 1212       | Pump P0 active                      |
| 1213       | External cooling signal             |
| 1214       | External heating signal             |
| 1219       | External heating signal Zone 2      |
| 1220       | Digital inputs / SG-Ready SGB (bit field, see below) | 
| 1220       | SmartGrid Ready SGB                 | 
| 1300       | Pump P1 active                      |
| 1301       | Pump P2 active                      |
| 1302       | DHW pump active                     |
| 1305       | Threeway valve state                |
| 1309       | Backup heater active                |
| 1208       | Outdoor coil temperature (Tv2)      |
| 1225       | Status / sensor error register (see below) |
| 1303       | Internal pump state                 |

#### Status / Alarm codes (Address 1225)

| Bitmask    | Function                                        |
|:----------:|:-----------------------------------------------:|
| 0x0001     | Room temperature sensor fault (F13, Tr 1199) |
| 0x0002     | DHW temperature sensor fault (F14, Tw 1200)|
| 0x0004     | Flow temperature sensor fault (F15, Tc 1201)|
| 0x0008     | Heat pump flow temperature sensor fault (F16, Tuo 1202)|
| 0x0010     | Heat pump return temperature sensor fault (F17, Tui 1203)|
| 0x0020     | Condenser temperature sensor fault (F18, Tup 1204)|
| 0x0040     | Sensor 1205                                     |
| 0x0080     | Sensor 1206                                     |
| 0x0100     | Zone 1 flow temperature sensor fault (F21, Tv1 1207)|
| 0x0200     | Zone 2 flow temperature sensor fault (F22, Tv2 1208)|
| 0x0400     | Sensor 1209                                     |
| 0x0800     | Sensor 1210                                     |
| 0x1000     | Inside unit communication failsafe                |
| 0x4000     | Inside unit EEPROM fault                          |
| 0x8000     | Pump feedback P0 alarm                       |

#### Write
| Address    | Function                                           |
|:----------:|:--------------------------------------------------:|
| 1099       | Pump P0 relay                                      |
| 1100       | Pump P1 relay                                      |
| 1101       | Pump P2 relay                                      |
| 1102       | DHW pump relay                                     |
| 1103       | Pump P0 PWM duty cycle (0–1000, >900=OFF, 0=MAX)   |
| 1104       | Main initialization relay (HO)                     |
| 1105       | 3-way valve Heat/Cool                              |
| 1106       | Mixing valve zone 1 (0–100%)                       |
| 1107       | Mixing valve zone 2 (0–100%)                       |
| 1108       | Boiler element relay (unused, cleared at startup)  |
| 1109       | Backup heater element relay                        |
| 1110       | CV signal, external backup heating (Hybrid setup)  |
| 1111       | Relay PD6 (hardware failsafe activates this relay) |
| 1112       | 3-way valve DHW                                    |
| 1113       | Relay PD8                                          |

#### Digital inputs (Address 1220)

| Bitmask    | Function                                  |
|:----------:|:-----------------------------------------:|
| 0x01       | Digital input PE6 (SmartGrid Ready SGB)          |
| 0x02       | Digital input PE14 inside unit                    |
| 0x04       | Digital input PE15 inside unit                    |

### Outside unit (Address 2)
#### Read
| Address    | Function                            |
|:----------:|:-----------------------------------:|
| 2100       | Voltage                             |
| 2101       | Current                             |
| 2102       | Compressor frequency setpoint (Hz)  |
| 2103       | Actual compressor frequency (Hz)    |
| 2104       | Fan RPM setpoint                    |
| 2105       | Fan actual RPM                      |
| 2107       | Expansion valve state               |
| 2108       | State (see below)                   |
| 2110       | Ambient temperature (Ta)            |
| 2111       | Indoor coil temperature (Tup)       |
| 2112       | Discharge temperature (Td)          |
| 2113       | Suction temperature (Ts)            |
| 2116       | Low pressure (Ps)                   |
| 2117       | High pressure (Pd)                  |
| 2118       | Defrost active                      |
| 2119       | Alarm codes (see below)             |
| 2220       | Alarm codes (see below)             |
| 2221       | Alarm codes (see below)             |
| 2122       | Firmware version part 1             |
| 2123       | EEPROM version                      |
| 2131       | Temperature?                        |
| 2132       | Temperature?                        |
| 3509       | Firmware version part 2             |
| 3510       | Firmware version part 3             |

#### Write
| Address    | Function                            |
|:----------:|:-----------------------------------------------------------------:|
| 1999       | Compressor mode(0-10)                                             |
| 3999       | Working mode(0=OFF,1=COOL,2=HEAT,5=EEPROM UPDATE,6=MAINTENANCE)   |

#### State (Address 2108)

| Bitmask    | Function                            |
|:----------:|:-----------------------------------:|
| 0x01       | Fan low speed mode                  |
| 0x02       | Compressor crankcase heater         |
| 0x04       | Bottom heater active                |
| 0x10       | Fan defrost speed mode              |
| 0x20       | Fan high speed mode                 |
| 0x40       | 4-way valve switching               |
| 0x80       | Expansion valve lock active         |

#### Alarm codes (Address 2119)

| Bitmask    | Function |
|:----------:|:--------:|
| 0x01       | P01      |
| 0x02       | P02      |
| 0x04       | P03      |
| 0x08       | P04      |
| 0x10       | P05      |
| 0x20       | P06      |
| 0x40       | P07      |
| 0x80       | P08      |
| 0x100      | P09      |
| 0x200      | P10      |
| 0x400      | P11      |
| 0x800      | P12      |
| 0x1000     | P13      |

#### Alarm codes (Address 2220)

| Bitmask    | Function |
|:----------:|:--------:|
| 0x01       | F01      |
| 0x02       | F02      |
| 0x04       | F03      |
| 0x08       | F04      |
| 0x10       | F05      |
| 0x20       | F06      |
| 0x40       | F07      |
| 0x80       | F08      |
| 0x100      | F09      |

#### Alarm codes (Address 2221)

| Bitmask    | Function |
|:----------:|:--------:|
| 0x01       | E01      |
| 0x02       | E02      |
| 0x04       | E03      |
| 0x08       | E04      |
| 0x10       | E05      |
| 0x20       | E06      |
| 0x40       | E07      |
| 0x80       | E08      |
| 0x100      | F10      |
| 0x200      | F16      |
| 0x400      | F17      |
| 0x800      | F18      |
