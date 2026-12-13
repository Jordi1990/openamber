# Defrost control

OpenAmber can decide by itself when the outdoor unit defrosts. All defrost settings are under
**Settings → Advanced → Defrost**:

| Tile | Contents | Visible |
| --- | --- | --- |
| General | Defrost control; with OpenAmber also the minimum interval and the outdoor humidity source | always |
| Humidity | Ice counter threshold, current humidity and ice counter | with OpenAmber |
| Unit start temperatures | EEPROM start temperatures of the outdoor unit | with Outdoor unit |
| End of defrost | EEPROM exit temperature and maximum defrost time | with Outdoor unit |
| Status | Status, runtime and last defrost duration | with OpenAmber |

| Defrost control | What happens |
| --- | --- |
| Outdoor unit | The unit defrosts by itself (default). OpenAmber only keeps statistics. |
| OpenAmber | 3274 is set to master. OpenAmber starts a defrost by writing working mode 4 while heating with the compressor running. |

The mode is remembered, also after a restart or update. OpenAmber writes 3274 the same way as the frequency tables:
once when the control initialises (boot, restart, update) and immediately on every mode change. After that 3274 is
not rewritten. A Modbus write to 3274 only changes the RAM of the outdoor unit, not its EEPROM; after a power cut of
only the outdoor unit, 3274 is back at its EEPROM value until OpenAmber initialises again or you change the mode. You
can change the mode at any time, also from Home Assistant (for example to Outdoor unit when you are away). A defrost
that is already running finishes first; after that OpenAmber sets working mode 4 back to heating. If a forced defrost
does not start, the control stops with error TO10 (see Blocks). The control stays with OpenAmber; only you change the
mode.

## When does it defrost

A defrost only happens while heating with the compressor running and Ta up to 7 °C. There are two routes:

| Route | When |
| --- | --- |
| Ice counter | Only with a humidity sensor: after the minimum interval the ice counter has reached the threshold |
| Interval | After the adaptive interval (at most 120 min), once Tp has been below −2 °C for 10 min; that time may already run during the interval. With a valid humidity only after 4 hours (emergency limit) |

The 30 min lock of the outdoor unit always applies. Without a humidity sensor the interval is never longer than
120 min, so the interval route is also the safety net. With a humidity sensor the ice counter decides when to defrost,
and the interval route is only an emergency limit after 4 hours of runtime, for a sensor that gives a valid but wrong
value. A 120 min safety net still gave defrosts without frost just before the ice counter would have triggered.

### No route on Ta − Te

An earlier version also defrosted when Ta − Te (Te from the suction pressure, register 2132) stayed high, because a
coil that ices up lets little air through. On the Amber Ta − Te also grows with the compressor frequency on a clean
coil (about 3.5 K at 40 Hz, 7 K at 60 Hz and 10–13 K at 90 Hz), so a fixed limit defrosted clean coils at high
frequency, and a limit that grows with the frequency needs tuning per unit. That route has been removed. Instead the
interval reacts hard to a heavy defrost (see Interval), so a coil that iced up once is not left that long again.

### Firmware 1.18, defrost method 4

Outdoor unit firmware 1.18 has a mode 3275 = 4. It requests a defrost when the evaporating temperature Te (from the
suction pressure, register 2132) is too far below Ta for each Ta band, after a minimum interval and with a time safety
net. That is the same kind of start line as below, only with Te instead of Tp, and without humidity. The parameters
(3270, 3312, 3314, 3414–3421) are 0 on the Amber, so with 3275 = 4 the unit would defrost almost continuously. Do not
enable that mode.

### No start line

Mitsubishi (technical manual SRK20-35ZSX-W, 17-SRK-T-228, chapter 17c) starts a defrost when Tp stays a fixed
difference below Ta for some time. On the Amber that does not work: with camera images of the coil, Ta − Tp stayed
between 2.4 and 3.6 K, with and without frost; with the heaviest frost the difference was actually the smallest.
So on the Amber Ta − Tp says nothing about ice, and that route has been left out.

### Interval

After the adaptive interval a coil below −2 °C is enough. The interval adapts to the duration of the previous defrost
that OpenAmber started itself, like the Smart mode of the outdoor unit with 3341 = 0:

| Duration of last defrost | Next interval |
| --- | --- |
| up to 3 min (little ice) | +20 min, at most 120 min |
| 3 to 4:30 min | unchanged |
| longer than 4:30 min (heavy) | back to the minimum interval |

The duration is the 2118 time of the forced defrost. It says a lot about the amount of ice: with camera images of the
coil, a defrost without frost took 2:14–2:30, with light frost 2:45–3:30, with clearly white frost 3:45–4:15 and on a
coil that had iced shut 5:15–5:30. Longer than 4:30 means the interval was far too long, so it starts again at the
minimum and then grows by 20 min per short defrost.

The interval starts at the minimum interval (35 min, adjustable from 30 to 120 min) and is never shorter than 30 min.
So the control defrosts more often in humid weather than in dry weather. A defrost that the outdoor unit started by
itself does not change the interval.

### Ice counter

With a humidity sensor OpenAmber counts how much ice grows: the difference between the vapour pressure of the outdoor
air and the vapour pressure over ice at Tp (Pa), summed over the compressor time since the last defrost (Pa·h). If the
coil is above the frost point or not below the **Ice counter Tp limit** (default −1 °C), nothing is added: Tp is
measured at the coldest point of the coil, so just below 0 °C much of the fins is still above freezing and condensate
drains off as water instead of freezing. When the counter
reaches the **Ice counter threshold** (default 90 Pa·h), a defrost is started after the minimum
interval. 0 turns the ice counter off; with a humidity sensor only the 4 hour emergency limit is left then.

The threshold adapts, like the interval: if an ice counter defrost (2118 time) takes up to 2 min, the coil was clean
and the threshold goes up by 30 Pa·h; up to 3 min there was little ice and it goes up by 10 Pa·h; longer than 4:30 min
(heavy) it goes down by 10 Pa·h. The correction stays
between −30 and +60 Pa·h around the configured threshold and is remembered over a restart. The sensor **Defrost
drempel ijsteller actueel** (current ice counter threshold) shows the threshold that applies now. This way the control
corrects itself when the humidity sensor reads too high: a sensor that gets wet or saturated stays at 99 % and lets
the counter rise even with a clean coil.

If the Bluetooth sensor drops out, the last valid humidity keeps being used for 6 hours (outdoor air changes slowly,
and a sensor with a cold battery often goes quiet at night). Only after that does the control fall back to the
interval.

If Tp stays above +1 °C for 10 min (with the compressor running or stopped, outside a defrost), the frost has melted
and the counter goes back to 0. The runtime since the last defrost goes back to 0 too, and again when the coil cools
down below +1 °C, so the interval and the 4 hour emergency limit count from the moment the coil can ice up again. The
outdoor unit's 30 min lock uses the same runtime, so after a melt OpenAmber also waits 30 min of compressor time
before it requests a defrost (also a manual one); the coil is clean then anyway. Otherwise the runtime of a mild day would count as icing
time, and the first cold minutes after it would start a defrost on a clean coil.

The sensor **Defrost ijsgroei** (ice growth, Pa) shows the current vapour pressure difference (0 when not heating with
the compressor); **Defrost ijsteller** (ice counter) is its integral, and **Defrost draaitijd sinds defrost** (runtime
since defrost) the integral of the time with the compressor running. Both are remembered over a restart and go to 0
after every defrost. Without that, the counter stayed put after a stop on a mild day, and the control later defrosted
a clean coil.

As an indication (Ta −1 to −3 °C): at 90–95 % RH the counter grew by 60–100 Pa per hour and there was visible ice
after 48 min (execution about 4 min). At 80 % RH that was 25–50 Pa per hour and the coil was still clean after 48 min
(execution about 2 min). That first gave 70 Pa·h, but in practice that triggered too early (execution 90 s, no frost
visible at 66 Pa·h). With 90 Pa·h it is about 65–70 min in fog and 2 to 3.5 hours at 80 % RH. In a night with Ta −1
to −3 °C the counter reached 90 Pa·h after 74–118 min, and all seven ice counter defrosts showed visible frost (2118
time 3:15–4:15).

## Settings

Only what decides the moment of defrosting is adjustable: the defrost control, the minimum interval and the ice
counter threshold. The other values (maximum Ta, maximum interval and confirmation time) are fixed in
`controllers/constants.h`.

## Blocks

- **Outdoor unit lock.** After a forced defrost the unit only does a new one after 30 min of compressor time.
  OpenAmber requests nothing during that time (a manual request is refused then). The time comes from OpenAmber's own
  runtime counter, so this does not depend on the outdoor unit firmware.
- **Manual force.** Under **Defrost → Status** there is a "Force" button (display only). It only works
  while heating with the compressor running and outside the 30 min lock; otherwise it is refused (in the log). The
  request goes out at the next opportunity as trigger "Manual" and lapses when heating with the compressor
  stops.
- **Confirmation.** If the unit does not set 2118 within 120 s, OpenAmber takes back working mode 4 and the control
  goes into error **TO10 - Defrost start timeout**, without a retry. Like the other timeout errors this stops the heat
  pump until you reset the error ("Reset systeem timeout fouten" or the reset button with the faults). No new defrost
  is requested while TO10 is active. If the compressor stops before the defrost begins, OpenAmber takes back working
  mode 4 without an error.
- **During the request** the heating and DHW control keep the compressor on and write no working mode; as soon as
  2118 comes up, they continue as with any defrost.

After the defrost OpenAmber sets working mode 4 straight back to heating. Otherwise the unit would defrost again
30 min later.

## Optional humidity sensor

With a valid humidity the ice counter decides when to defrost; the interval is then only an emergency limit at
4 hours of runtime. That limit also works with a wrong or stale sensor. If the sensor gives no valid value, the
adaptive interval applies again.

For now only Bluetooth sensors are supported, so only on the Waveshare displays.

The source is under **Defrost → General**, the other settings under **Defrost → Humidity**:

| Setting | Default | Meaning |
| --- | --- | --- |
| Outdoor humidity source (General) | None | A paired BLE sensor or Extern (a value from Home Assistant). |
| Ice counter threshold | 90 Pa·h | Defrost as soon as this much ice growth has been counted (see Ice counter). 0 = off. |
| Ice counter Tp limit | −1 °C | The ice counter only counts while Tp is below this (−3 to 0 °C). Lower it if the coil stays clean at this Tp. |

The same page shows the current humidity and the ice counter. As long as no sensor is selected, the threshold and
these values are greyed out and cannot be changed.

There is no separate switch: the control works as soon as there is a valid humidity. Without a valid value (no sensor
selected, no reading from the BLE sensor in the last 10 min and no held value from the last 6 hours, or no
external value yet) the humidity
is not used and the control works as without a sensor (with the adaptive interval).

### Bluetooth sensor (Waveshare displays)

1. Turn on Bluetooth under **Settings → Connectivity → Bluetooth** and pair the sensor (SwitchBot, BTHome or
   Xiaomi with ATC firmware). There are three slots for sensors, shared with the room sensor.
2. Select the sensor under **Defrost → General → Outdoor humidity source** (or in Home Assistant with the select
   "Luchtvochtigheid buiten bron").

OpenAmber then puts the humidity of that sensor in `outdoor_humidity`. When the sensor is unpaired or Bluetooth is
turned off, the source falls back to None.

### Sensor from Home Assistant (Waveshare displays)

1. Select **Extern** under **Defrost → General → Outdoor humidity source** (or in Home Assistant with the select
   "Luchtvochtigheid buiten bron").
2. In Home Assistant, fill the number **Luchtvochtigheid buiten extern** of the OpenAmber device with the value of
   your humidity sensor, using an automation that calls `number.set_value`. Let it send on every change of the
   sensor and also every few minutes (a time pattern trigger). OpenAmber does not keep the value over a restart, and
   when only OpenAmber restarts, a sensor that does not change sends nothing; the periodic trigger fills the value
   again. Sending when Home Assistant starts is a useful extra trigger, but does not cover a restart of OpenAmber.

OpenAmber uses the last value it received. After a restart there is no value until Home Assistant sends one. The room
temperature works the same way: source **Extern** and the number **Ruimtetemperatuur extern**.

### Placement

Place the sensor in the intake air of the outdoor unit, sheltered from rain and sun, and not in the exhaust air (that
air has been cooled and is always close to 100 %). Do not lay it flat on an open surface: dew, rain and frost make it
read 99–100 % for hours. Hang it in a radiation shield or under an overhang, at about 1.5 m, on the shaded side. A BLE sensor has to stay within range of the display; with a metal
enclosure or a wall in between that can be difficult.

## Measuring a defrost

- **Defrost duration** (sensor "Laatste defrostduur", last defrost duration): how long 2118 was high. With a defrost
  the outdoor unit starts by itself, it sets 2118 about 5 minutes before the actual defrost (pre-phase), so that
  pre-phase is included. A forced defrost has no pre-phase; only a forced defrost adapts the interval.
- **Energy from water:** heat the defrost took from the water, in kJ: the integral of the thermal power during the
  defrost. The thermal power is calculated once per minute, so this is a rough value.

After every defrost OpenAmber sends (with analytics on) one message with these values (the defrost event), plus Ta,
Tp and humidity at the start, the compressor time and the ice counter since the previous defrost, the defrost control
and the program version of the outdoor unit (keys `dfa` to `dfg`, `dfi`, `dfk`, `dfn`, `dfo` and `dfp`; execution
`dfc` and melt time `dfd` are no longer measured and are empty).
