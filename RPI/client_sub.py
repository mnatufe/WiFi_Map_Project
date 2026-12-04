import paho.mqtt.client as mqtt
import time
import threading
import os
import numpy as np
import sys
import json
from collections import deque
from scipy.optimize import least_squares

TIMEOUT = 10
rssiVal = 0.0
#store time on prog star
last_message_time = time.time()
def calculate_rssi_distance(rssi):
    for i in range(len(rssi)):
        if rssi[i] == '-':
            rssi = float(rssi[i:i+4])  # Convert the substring starting from '-' to float
            break
    # Constants for the path loss model
    tx_power = -62.5  # RSSI value at 1 meter (in dBm)
    n = 2.8         # Path loss exponent (environmental factor (indoor))

    # Calculate distance using the path loss formula
    distance = 10 ** ((tx_power - rssi) / (10 * n))
    return distance

def on_connect(client, userdata, flags, rc):
   global flag_connected
   flag_connected = 1
   client_subscriptions(client)
   print("Connected to MQTT server")

def on_disconnect(client, userdata, rc):
   global flag_connected
   flag_connected = 0
   print("Disconnected from MQTT server")

# a callback functions
def callback_esp32_sensor1(client, userdata, msg):
    rssiVal  = msg.payload.decode('utf-8')
    print('ESP sensor data: ', rssiVal)
    calculated_distance = calculate_rssi_distance(rssiVal)
    print(f"Calculated distance from RSSI: {calculated_distance:.2f} meters")

def callback_esp32_sensor2(client, userdata, msg):
    rssiVal2  = msg.payload.decode('utf-8')
    print('ESP sensor data2: ', rssiVal)
    calculated_distance2 = calculate_rssi_distance(rssiVal2)
    print(f"Calculated distance from RSSI: {calculated_distance2:.2f} meters")

def callback_esp32_sensor3(client, userdata, msg):
    rssiVal3  = msg.payload.decode('utf-8')
    print('ESP sensor data3: ', rssiVal3)
    calculated_distance3 = calculate_rssi_distance(rssiVal3)
    print(f"Calculated distance from RSSI: {calculated_distance3:.2f} meters")


def callback_rpi_broadcast(client, userdata, msg):
    print('RPi Broadcast message:  ', str(msg.payload.decode('utf-8')))
    global last_message_time
    last_message_time = time.time()

def client_subscriptions(client):
    client.subscribe("esp32/+/rssi")
"""def check_timeout():
    while True:
        #Calculate time since last
      elapsed_time = time.time()-last_message_time
      #print(elapsed_time)
      if elapsed_time > TIMEOUT:
        print("WARNING: No MQTT message received for 10 seconds")
      time.sleep(1)
"""

# ---------------- Trilateration (new) ----------------

# Position of each ESP32 in meters. The keys must match the middle part of
# each ESP's topic, e.g. "esp32/esp1/rssi" -> "esp1".
ANCHORS = {
    "ESP32_1": (0.0, 0.0),
    "ESP32_2": (0.0, 4.72),    # 4.72 m from esp1 in +y
    "ESP32_3": (3.95, 0.0),    # 3.95 m from esp1 in +x
}
MAX_AGE = 5          # seconds; ignore distances older than this
CSV_FILE = "position.csv"

# Noise reduction: each ESP's RSSI is the median of its last RSSI_WINDOW readings
RSSI_WINDOW = 5

# Per-ESP calibration: RSSI = tx_power - 10 * n * log10(distance).
# Defaults are the old shared guess; run "python3 client_sub.py calibrate" to measure each ESP and
# save its own values to CAL_FILE, which is loaded automatically on the next normal run.
CAL_FILE = "calibration.json"
DEFAULT_CAL = {"tx_power": -62.5, "n": 2.8}
CAL_SECONDS = 15     # seconds of readings collected at each calibration spot

latest = {}          # esp_id -> (distance, rssi, time received)
recent = {k: deque(maxlen=RSSI_WINDOW) for k in ANCHORS}
cal = {k: dict(DEFAULT_CAL) for k in ANCHORS}
if os.path.exists(CAL_FILE):
    with open(CAL_FILE) as f:
        cal.update({k: v for k, v in json.load(f).items() if k in ANCHORS})
    print(f"Loaded calibration from {CAL_FILE}: {cal}")
else:
    print(f"No {CAL_FILE} found - using default calibration for every ESP (run with 'calibrate')")

calibrating = False
cal_buffer = {k: [] for k in ANCHORS}

def parse_rssi(rssi):
    # Same parsing as calculate_rssi_distance: number starting at the '-'
    for i in range(len(rssi)):
        if rssi[i] == '-':
            return float(rssi[i:i+4])
    return float(rssi)

def trilaterate(anchors, dists):
    (x1, y1), (x2, y2), (x3, y3) = anchors
    r1, r2, r3 = dists
    A = np.array([[2*(x2-x1), 2*(y2-y1)],
                  [2*(x3-x1), 2*(y3-y1)]])
    b = np.array([r1**2 - r2**2 + x2**2 - x1**2 + y2**2 - y1**2,
                  r1**2 - r3**2 + x3**2 - x1**2 + y3**2 - y1**2])
    return np.linalg.lstsq(A, b, rcond=None)[0]

def rssi_to_distance(esp_id, rssi):
    """Distance in metres from an RSSI reading, using that ESP's own calibration."""
    c = cal[esp_id]
    return 10 ** ((c["tx_power"] - rssi) / (10 * c["n"]))

ROOM_LO = np.min(list(ANCHORS.values()), axis=0)
ROOM_HI = np.max(list(ANCHORS.values()), axis=0)

def solve_position(ids, dists):
    """Best-fit position for the measured distances, kept inside the room (the ESP rectangle).
    Starts from the linear trilateration answer, then refines with non-linear least squares,
    weighting each ESP by 1/distance because RSSI distances get less reliable further away."""
    anchors = np.array([ANCHORS[i] for i in ids], dtype=float)
    dists = np.asarray(dists, dtype=float)
    start = np.clip(trilaterate(anchors, dists), ROOM_LO, ROOM_HI)
    resid = lambda p: (np.hypot(*(anchors - p).T) - dists) / np.maximum(dists, 0.3)
    return least_squares(resid, start, bounds=(ROOM_LO, ROOM_HI)).x

def save_position(x, y, avg_rssi, rssis):
    # rssis: individual RSSI values, in the same order as ANCHORS
    write_header = not os.path.exists(CSV_FILE)
    with open(CSV_FILE, "a") as f:
        if write_header:
            rssi_cols = ",".join(f"rssi_{i}" for i in ANCHORS)
            f.write(f"x,y,avg_rssi,{rssi_cols},timestamp\n")
        rssi_vals = ",".join(f"{r:.1f}" for r in rssis)
        f.write(f"{x:.2f},{y:.2f},{avg_rssi:.1f},{rssi_vals},{time.time():.2f}\n")

# ---------------- Coverage buzzer (MH-FMD) ----------------
# Wiring, Raspberry Pi 4 (physical pin numbers on the 40-pin header):
#   MH-FMD VCC -> pin 1  (3.3V)  Use 3.3V, not 5V: the module is active-low, and a 3.3V GPIO
#                                can't reliably switch it off when the module runs on 5V.
#   MH-FMD GND -> pin 9  (GND)
#   MH-FMD I/O -> pin 11 (GPIO17)
from gpiozero import Buzzer

BUZZER_PIN = 17           # BCM numbering (= physical pin 11)
READINGS_PER_ESP = 50     # positions needed in each ESP's area before coverage counts as sufficient
BEEP_INTERVAL = 1.0       # seconds between "keep going" beeps

buzzer = Buzzer(BUZZER_PIN, active_high=False, initial_value=False)   # MH-FMD sounds when I/O is LOW
coverage = {esp_id: 0 for esp_id in ANCHORS}
coverage_done = False
last_beep_time = 0.0

def update_coverage_buzzer(x, y):
    """Count each position towards the area of the nearest ESP. Short beep (at most once per
    BEEP_INTERVAL) while any ESP area still needs readings; two beeps once every area has enough."""
    global coverage_done, last_beep_time
    if coverage_done:
        return
    nearest = min(ANCHORS, key=lambda k: (x - ANCHORS[k][0])**2 + (y - ANCHORS[k][1])**2)
    coverage[nearest] += 1

    if all(c >= READINGS_PER_ESP for c in coverage.values()):
        coverage_done = True
        buzzer.beep(on_time=0.2, off_time=0.15, n=2, background=True)
        print(f"Coverage sufficient: {coverage}")
    elif time.time() - last_beep_time >= BEEP_INTERVAL:
        last_beep_time = time.time()
        buzzer.beep(on_time=0.05, off_time=0.05, n=1, background=True)
        needed = {k: READINGS_PER_ESP - c for k, c in coverage.items() if c < READINGS_PER_ESP}
        print(f"More readings needed near: {needed}")

def callback_rssi(client, userdata, msg):
    esp_id = msg.topic.split("/")[1]
    if esp_id not in ANCHORS:
        print(f"Unknown ESP '{esp_id}' on topic {msg.topic}; add it to ANCHORS")
        return

    rssi = parse_rssi(msg.payload.decode('utf-8'))
    if calibrating:
        cal_buffer[esp_id].append(rssi)
        return

    recent[esp_id].append(rssi)
    smoothed = float(np.median(recent[esp_id]))          # median of the last RSSI_WINDOW readings
    distance = rssi_to_distance(esp_id, smoothed)
    latest[esp_id] = (distance, smoothed, time.time())
    print(f"{esp_id}: RSSI {rssi:.0f} (median {smoothed:.1f}) -> {distance:.2f} m")

    # Only use readings that are recent enough
    now = time.time()
    fresh = {k: (d, r) for k, (d, r, t) in latest.items() if now - t < MAX_AGE}
    if len(fresh) < 3:
        return

    ids = list(ANCHORS)
    x, y = solve_position(ids, [fresh[i][0] for i in ids])
    rssis = [fresh[i][1] for i in ids]
    avg_rssi = sum(rssis) / len(rssis)
    print(f"Position: x = {x:.2f} m, y = {y:.2f} m, avg RSSI = {avg_rssi:.1f} dBm")
    save_position(x, y, avg_rssi, rssis)
    update_coverage_buzzer(x, y)

def run_calibration():
    """Stand the Pi at known spots, collect each ESP's RSSI, and fit that ESP's tx_power and n.
    Use at least 3 spots (5+ is better), spread out so each ESP is seen both near (~1 m) and far."""
    global calibrating
    samples = {k: [] for k in ANCHORS}      # esp_id -> [(distance, median rssi), ...]
    print("\nCALIBRATION: place the Pi at a known spot, type its position as 'x y' in metres "
          "and press Enter. Press Enter on an empty line when done.")
    while True:
        entry = input("Spot x y (blank to finish): ").strip()
        if not entry:
            break
        try:
            px, py = (float(v) for v in entry.replace(",", " ").split())
        except ValueError:
            print("  Type two numbers, e.g. 1.0 2.5")
            continue
        for k in ANCHORS:
            cal_buffer[k] = []
        calibrating = True
        print(f"  Hold still - collecting for {CAL_SECONDS} s...")
        time.sleep(CAL_SECONDS)
        calibrating = False
        for k, (ax, ay) in ANCHORS.items():
            d = np.hypot(px - ax, py - ay)
            if len(cal_buffer[k]) < 5:
                print(f"  {k}: only {len(cal_buffer[k])} readings - skipped")
            elif d < 0.3:
                print(f"  {k}: spot is too close to the ESP ({d:.2f} m) - skipped")
            else:
                med = float(np.median(cal_buffer[k]))
                samples[k].append((d, med))
                print(f"  {k}: {d:.2f} m away, median RSSI {med:.1f} dBm ({len(cal_buffer[k])} readings)")

    result = {}
    for k, pts in samples.items():
        ds = np.array([p[0] for p in pts])
        if len(pts) < 2 or np.ptp(np.log10(ds)) < 0.15:
            print(f"{k}: need spots at clearly different distances from it - keeping {cal[k]}")
            continue
        # RSSI = tx_power - 10*n*log10(d)  ->  straight-line fit of RSSI against log10(d)
        slope, intercept = np.polyfit(np.log10(ds), [p[1] for p in pts], 1)
        n = -slope / 10
        if not 1.5 <= n <= 6:
            print(f"{k}: fitted n = {n:.2f} looks wrong (expected 1.5-6) - keeping {cal[k]}")
            continue
        result[k] = {"tx_power": round(float(intercept), 2), "n": round(float(n), 2)}
        print(f"{k}: tx_power {intercept:.1f} dBm at 1 m, n {n:.2f}")
    if result:
        cal.update(result)
        with open(CAL_FILE, "w") as f:
            json.dump(cal, f, indent=2)
        print(f"Saved calibration to {CAL_FILE}")

# ------------------------------------------------------

# client = mqtt.Client("rpi_client1") #this should be a unique name
client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION1, 'rpi_client1')
flag_connected = 0

client.on_connect = on_connect
client.on_disconnect = on_disconnect
client.message_callback_add('esp32/+/rssi', callback_rssi)
client.message_callback_add('rpi/broadcast', callback_rpi_broadcast)
client.connect('10.42.0.1',1883)
# start a new thread
client.loop_start()
#threading.Thread(target=check_timeout, daemon=True).start()
client_subscriptions(client)
print("......client setup complete............")

if len(sys.argv) > 1 and sys.argv[1] == "calibrate":
    time.sleep(2)                    # let the MQTT connection come up
    run_calibration()
    client.loop_stop()
    sys.exit(0)


while True:
    time.sleep(4)
    if (flag_connected != 1):
        print("trying to connect MQTT server..")
