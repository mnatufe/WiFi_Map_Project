# WiFi Signal Mapping and Access Point Placement

A Raspberry Pi 4 is carried around a room while three ESP32 boards in fixed positions measure its WiFi signal strength (RSSI). The Pi works out its own position from those readings and logs a survey. A Gaussian process regression model then builds a heat map of signal strength across the room and recommends where to mount a permanent WiFi access point.

## How it works

1. Each ESP32 measures RSSI, averages its last five readings, and publishes the result over MQTT.
2. `client_sub.py` on the Raspberry Pi receives the readings and converts each one to a distance using calibrated path-loss constants. It then estimates the Pi's position by trilateration and logs the result to `position.csv`. A buzzer beeps until enough readings have been collected near every ESP32.
3. `mlModel.py` filters position noise, fits a Gaussian process model and fills in RSSI between the measured points. It writes the results back to the CSV and saves a heat map with the recommended access point position.

## Hardware

| Item | Qty | Notes |
|---|---|---|
| Raspberry Pi 4 | 1 | Hosts the WiFi hotspot and MQTT broker, and runs both Python programs |
| ESP32 development board | 3 | Fixed reference points (anchors) at the corners of the room |
| MH-FMD active buzzer module | 1 | Survey feedback |
| Jumper wires, power for each board | | |

### Buzzer wiring (Raspberry Pi 4, physical pin numbers)

| MH-FMD pin | Pi pin |
|---|---|
| VCC | Pin 1 (3.3 V) |
| GND | Pin 9 (GND) |
| I/O | Pin 11 (GPIO17) |

Power the buzzer from 3.3 V, not 5 V. The module is active-low, and a 3.3 V GPIO cannot fully switch it off when the module runs on 5 V.

### ESP32 placement

Positions are in metres, measured from ESP32_1:

| Device | Position (x, y) |
|---|---|
| ESP32_1 | (0.00, 0.00) |
| ESP32_2 | (0.00, 4.72) |
| ESP32_3 | (3.95, 0.00) |

The +x axis points from ESP32_1 toward ESP32_3, and the +y axis from ESP32_1 toward ESP32_2. If you move a board, update `ANCHORS` in **both** `client_sub.py` and `mlModel.py`.

## Network and interfaces

| Interface | Details |
|---|---|
| WiFi hotspot | Hosted by the Raspberry Pi; gateway address 10.42.0.1 |
| MQTT broker | Runs on the Pi at 10.42.0.1, port 1883 |
| RSSI topic | `esp32/<device_id>/rssi`, payload is RSSI in dBm as text (e.g. `-61.0`) |
| Broadcast topic | `rpi/broadcast` |
| Grafana | Port 3000 must be open for dashboard access |

The Pi subscribes to `esp32/+/rssi`, so one subscription covers every ESP32. Each ESP32's `<device_id>` must exactly match its key in the `ANCHORS` table in `client_sub.py`. Messages from unknown IDs are ignored and printed as a warning.

## Repository layout

```
esp32/
  setup.h        Constants and function declarations
  setup.cpp      WiFi connection, MQTT connection, message callback, time retrieval
  main.ino       FreeRTOS tasks: read RSSI -> queue -> average last 5 -> publish
RPI/
  client_sub.py  MQTT subscriber, calibration, position logging, coverage buzzer
  mlModel.py     Noise filtering, Gaussian process model, AP placement, heat map
```

## Setup

### 1. Raspberry Pi hotspot and broker

Create the hotspot (NetworkManager uses 10.42.0.1 as the gateway by default):

```bash
sudo nmcli device wifi hotspot ifname wlan0 ssid <SSID> password <PASSWORD>
```

Install and enable Mosquitto, Telegraf, and Grafana:

```bash
sudo apt install mosquitto mosquitto-clients
sudo systemctl enable mosquitto
sudo systemctl enable telegraf
sudo apt install grafana
sudo systemctl enable grafana
```

### 2. Python dependencies (Raspberry Pi)

```bash
python3 -m venv --system-site-packages ~/wifimap-env
source ~/wifimap-env/bin/activate
pip install "paho-mqtt>=2.0" numpy scipy pandas scikit-learn matplotlib gpiozero
```

`client_sub.py` uses the paho-mqtt 2.x callback API (`CallbackAPIVersion`), so the older 1.x package from apt will not work.

### 3. ESP32 firmware

Open `main.ino` in the Arduino IDE with ESP32 board support and the PubSubClient library installed. Set the hotspot SSID and password, the broker address (10.42.0.1) and each board's device ID, then flash all three boards.

## Usage

### Step 1: Calibrate (once per room or after moving a board)


Place the ESP32s at a known, measured spot, and enter the positions for each sensor as "ANCHORS" in client_sub.py


### Step 2: Survey

```bash
python3 client_sub.py
```

Walk the Pi slowly around the room. It beeps about once a second while more readings are needed, and the console shows which ESP32 areas still need coverage. A double beep means every area has enough readings, after which you can stop with Ctrl+C. Readings are appended to `position.csv`. Delete or rename that file before starting a fresh survey.

### Step 3: Model and map

```bash
python3 mlModel.py 
```

This prints the model fit and the recommended access point position, adds inferred rows to the CSV, and saves `position_heatmap.png`. If the Pi has a display attached, the map also opens in a window. Running it again on the same file gives the same result, because previously inferred rows are removed and corrected positions are restored before each run.

## Data files

### position.csv

| Column | Written by | Description |
|---|---|---|
| `x`, `y` | client_sub.py | Position in metres (for corrected rows, the position used for the map) |
| `avg_rssi` | client_sub.py | Mean of the three ESP32 readings, dBm |
| `rssi_<device_id>` | client_sub.py | Each ESP32's smoothed RSSI, dBm (empty on inferred rows) |
| `timestamp` | client_sub.py | Unix time, seconds |
| `interpolated` | mlModel.py | `True` for rows inferred by the model |
| `position_corrected` | mlModel.py | `True` if the noise filter replaced the position |
| `raw_x`, `raw_y` | mlModel.py | Original position of corrected rows |
| `rssi_std` | mlModel.py | Prediction uncertainty of inferred rows, dB |


 | How strongly uncertain spots are penalised in placement |
| `PLACE_RADIUS` | 0.3 m | Access point must be within this distance of a measured reading |
| `RSSI_RED`, `RSSI_GREEN` | −75, −55 dBm | Colour scale limits for the heat map |
| `MAP_RES` | 0.05 m | Heat map pixel size |
| `MAX_GAP` | 0.6 m | Map areas further than this from any reading are left blank |

## Analytics method

- **Distance from RSSI:** the log-distance path-loss model, RSSI = P₀ − 10·n·log₁₀(d), with P₀ and n fitted for each ESP32 during calibration.
- **Position:** linear trilateration gives a starting estimate, which is refined by weighted non-linear least squares and kept inside the room.
- **Noise filtering:** a speed gate flags any position the Pi could not have reached at walking pace. Each flagged position is replaced by the median of the six nearest-in-time valid positions; its RSSI is kept.
- **Model:** a path-loss baseline plus a scikit-learn Gaussian process (scaled RBF kernel + white-noise kernel) fitted to the remaining error. The model gives a predicted RSSI and an uncertainty anywhere in the room. The fit is reported as mean absolute error.
- **Placement:** the spot within 0.3 m of a measured reading with the highest predicted RSSI minus one standard deviation.

## Troubleshooting

| Symptom | Likely cause and fix |
|---|---|
| Positions stuck near the middle of one axis | The RSSI-to-distance constants don't fit those ESP32s. Run the calibration step. |
| A sweep along one axis shows up along the other | Device IDs and `ANCHORS` coordinates don't match. Stand next to each ESP32 and check which ID shows the strongest RSSI. |
| `Unknown ESP '<id>'` in the console | The topic's device ID isn't a key in `ANCHORS`. Rename the key to match. |
| No readings arriving | Check that the ESP32s joined the hotspot and that the broker allows outside connections. Test with `mosquitto_sub -h 10.42.0.1 -t 'esp32/#' -v`. |
| Buzzer hums or never goes quiet | It's powered from 5 V. Move VCC to pin 1 (3.3 V). |
| Large parts of the map are grey | Those areas weren't surveyed, or the positions fall outside the ESP32 rectangle. Calibrate and walk the whole room. |
