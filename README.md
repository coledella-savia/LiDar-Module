# LiDAR Crane

A simulated overhead-crane safety system. Three encoders track where the crane is, a lidar
measures what is underneath it, an ESP32 combines the two and publishes each scan over MQTT,
and a Python viewer on a laptop draws a live height map of the floor, showing the hook and
turning anything close to it red.

```
Encoders ──┐
           ├─► ESP32 ──► MQTT broker ──► map_view.py (laptop)
LiDAR ─────┘   (Wokwi)   test.mosquitto.org
```

---

## Files

**ESP32 firmware (Wokwi):**

| File | What it does |
|---|---|
| `sketch.ino` | `setup()` and `loop()`; the encoder interrupt, `QDEC` table and spinlock; converts clicks to mm |
| `main.h` | Shared definitions: the `Encoder` struct, `ScanMsg`, and `extern` declarations for `encs[]` and `encMux` |
| `lidar.cpp`, `lidar.h` | Asks the lidar chip for a scan every 100 ms, reads the reply, builds the JSON and queues it |
| `mqtt.cpp`, `mqtt.h` | Wi-Fi, MQTT connection and last will, and the network task (core 0) that publishes scans |
| `test_drive.cpp`, `test_drive.h` | Test tools: auto drive for the encoders and the loop-timing measurement |
| `libraries.txt` | Adds the PubSubClient MQTT library |

**Simulated hardware (Wokwi):**

| File | What it does |
|---|---|
| `lidar.chip.c`, `lidar.chip.json` | Custom chip: takes the crane position, returns 120 distances |
| `diagram.json` | Wiring: ESP32, three KY-040 encoders, the lidar chip |

**Laptop:**

| File | What it does |
|---|---|
| `map_view.py` | Live height map |

---

## Requirements

**Wokwi:** [wokwi.com](https://wokwi.com). The project is at
<https://wokwi.com/projects/483153203125842945>.

**Laptop:**

- Python 3.9 or newer, with tkinter (included with the python.org installer; with Homebrew run
  `brew install python-tk`)
- paho-mqtt 2.x:

  ```
  pip install paho-mqtt
  ```

- Internet access to `test.mosquitto.org` on port 1883

---

## Steps

1. **Open the Wokwi project** (link above), or set it up from the files:
   1. Create a new **ESP32** project and paste in `sketch.ino`.
   2. Add the other firmware files as new tabs (the arrow next to the file tabs → **New file**),
      using exactly these names: `main.h`, `lidar.h`, `lidar.cpp`, `mqtt.h`, `mqtt.cpp`,
      `test_drive.h`, `test_drive.cpp`.
   3. In the diagram editor, click **+** → **Custom Chip**, name it `lidar`, choose **C**.
      Paste `lidar.chip.json` and `lidar.chip.c` into its two tabs.
   4. Paste `diagram.json` over the diagram.
   5. Add a `libraries.txt` tab containing `PubSubClient`.
2. **Press Start** in Wokwi. The serial monitor should show:

   ```
   3-encoder ready
   Connecting to Wi-Fi
   MQTT connected
   ```

   and the **Chips Console** tab should show `Lidar ready`.
3. **Start the viewer** on your laptop:

   ```
   python map_view.py
   ```

   It prints `Connected to test.mosquitto.org, listening on lidarcrane/scan` and opens the map
   window. The status in the top right changes from *Waiting for data* to **Live**.
4. **Move the crane** (next section) and watch the map fill.

---

## Using it

### Moving the crane

Click an encoder in Wokwi, then use the arrow keys (or click the arrows on the knob):

| Encoder | ESP32 pins | Moves | Each click |
|---|---|---|---|
| Bridge (top) | CLK 32, DT 33 | Along the runway: picks the map **row** | 9.4 mm |
| Trolley (middle) | CLK 26, DT 27 | Across the bay: moves the hook sideways | 9.4 mm |
| Hoist (bottom) | CLK 18, DT 19 | Raises and lowers the hook | 9.4 mm |

About **106 clicks** of the bridge cross the full 1 m bay. Hold the arrow key to move
continuously. An axis can't go below its start position: turning further back is ignored.

### Auto drive

Auto drive moves all three encoders on their own, so the map fills with no clicking. It is
**off by default**. To turn it on, set this in `test_drive.cpp`:

```cpp
const bool AUTO_DRIVE = true;
```

It starts 5 seconds after power-up, then each axis goes back and forth:

| Axis | Clicks each way | Time per click | One pass |
|---|---|---|---|
| Bridge | 106 (~1 m) | 50 ms | 5.3 s |
| Trolley | 40 (~380 mm) | 100 ms | 4 s |
| Hoist | 20 (~190 mm) | 200 ms | 4 s |

Change the `autoAxes[]` table to adjust the speed (`clickMs`) or distance (`clicks`). Set
`clicks` to 0 to leave one axis still. You can still turn the knobs while it runs.

### Reading the map

The map is 20 × 20 cells, each 50 mm square, covering 1 m × 1 m. Rows run along the runway
(bridge), columns across the bay (trolley).

| Colour | Meaning |
|---|---|
| Grey | Not measured yet, or hidden behind an object |
| White | Floor (under 0.05 m) |
| Blue → cyan → green → yellow → orange | An object, coloured by height from 0.05 to 0.60 m |
| Red | Within 0.10 m of the hook's height: the load could hit it |

- **Blue outline:** the row the last scan filled.
- **Circled cross:** the hook's position. Its height above the floor is shown at the top.
- **Status label**, top right:

  | Status | Meaning |
  |---|---|
  | Waiting for data | No scan received yet |
  | Live | Scans are arriving |
  | Stale: no new data | No scan for more than 2 seconds |
  | Node offline | The ESP32 dropped off the broker (its last will) |

- **Reset** clears the map. New scans rebuild it.

### The test scene

The simulated lidar hangs 1000 mm above the floor and sees three boxes:

| Box | Along runway (mm) | Across bay (mm) | Height (mm) |
|---|---|---|---|
| A | 200–450 | 620–800 | 350 |
| B | 600–850 | 100–350 | 200 |
| C (tall, narrow) | 50–150 | 400–450 | 550 |

To change the scene, edit `BOXES[]` at the top of `lidar.chip.c`.

---

## How it works

1. **Encoders → position.** Each encoder change triggers an interrupt that reads both pins
   and looks up the direction in the `QDEC` table. A spinlock keeps the count safe between the
   interrupt and the main loop. Clicks × 9.4 mm, plus the start position, gives millimetres.
2. **Lidar → distances.** Every 100 ms the ESP32 sends the crane position to the lidar chip
   over UART2 (115,200 baud), for example `0,60,620`. The chip casts 120 beams, one degree apart
   from −59.5° to +59.5°, and replies with 120 distances in mm. Bins 61 and 62 are always 0
   because the hook blocks them.
3. **ESP32 → JSON → MQTT.** The ESP32 wraps the reply with the positions it was taken at and
   queues it. A separate network task on core 0 publishes it to `lidarcrane/scan`, so a slow
   network never stalls the encoders. Only the newest scan is kept.
4. **Viewer → map.** For each distance `d` at angle `θ`:
   - row = bridge_mm ÷ 50
   - column = (trolley_mm + d·sin θ) ÷ 50
   - height = 1000 − d·cos θ mm

   Each cell keeps its highest point.

### MQTT topics

| Topic | Payload |
|---|---|
| `lidarcrane/scan` | One scan as JSON, about 6–10 per second |
| `lidarcrane/online` | `online` when the node connects; `offline` (retained last will) if it drops off |

A scan looks like this:

```json
{"bridge_mm": 0, "trolley_mm": 60, "hoist_mm": 620, "start_angle_cdeg": -6000, "dist_mm": [1964, 1904, ...]}
```

`dist_mm` always has 120 values; `0` means no reading.

---

## Settings

Settings that appear in more than one file must match.

| Setting | Firmware | `lidar.chip.c` | `map_view.py` |
|---|---|---|---|
| Broker | `MQTT_HOST`, `MQTT_PORT` in `mqtt.cpp` | — | `BROKER`, `PORT` (or first argument) |
| Topics | `TOPIC_SCAN`, `TOPIC_ONLINE` in `mqtt.cpp` | — | `TOPIC_SCAN`, `TOPIC_ONLINE` |
| Distances per scan | 120 | `NUM_BINS` | `NUM_BINS` |
| Lidar height | — | `MOUNT_H_MM` (1000) | `MOUNT_H_MM` (1000) |
| Start positions | `START_MM` {0, 60, 620} in `lidar.cpp` | — | — |
| Scan rate | `SCAN_PERIOD_MS` (100) in `lidar.cpp` | — | — |
| mm per click | `calculate_wheel_distance()` in `sketch.ino` (π × 60 / 20 ≈ 9.4) | — | — |
| Auto drive | `AUTO_DRIVE`, `autoAxes[]` in `test_drive.cpp` | — | — |
| Map cell size | — | — | `CELL_MM` (50) |
| Near-hook distance | — | — | `CLOSE_M` (0.10) |

To use a different broker, change `MQTT_HOST` in `mqtt.cpp` and run the viewer with its name:

```
python map_view.py localhost
```
