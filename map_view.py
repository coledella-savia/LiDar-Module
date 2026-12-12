"""
Cole Della-Savia
LiDar Map Viewer
"""

import json, math, queue, sys, time
import tkinter as tk
import paho.mqtt.client as mqtt

# ---------- Settings ----------
# MQTT settings
BROKER = sys.argv[1] if len(sys.argv) > 1 else 'test.mosquitto.org'
PORT = 1883
TOPIC_SCAN = 'lidarcrane/scan2'
TOPIC_ONLINE = 'lidarcrane/online2'

# -------- Grid settings ---------
CELL_MM = 50           # grid cell size
N = 20                 # 20 x 20 cells = 1 m x 1 m
PX = 28                # cell pixel size
POLL_MS = 50           # how often to check for new records
STALE_S = 2.0          # label the map stale after this long without a record

# ------ Height Settings ------------
OBSTACLE_M = 0.05      # anything taller than this is an object, anything lower is the floor
MOUNT_H_MM = 1000      # scanner height above floor
H_MAX = 0.60           # height at the top of the colour scale
CLOSE_M = 0.10         # red when a surface is within this distance below the hook (or above it)

# ----- Colour Settings -----
FREE, UNKNOWN, CLOSE = '#ffffff', '#808080', '#e0202a'
HOOK_R = 9             # hook marker radius in pixels

# Height colours for object: blue -> cyan -> green -> yellow -> orange
RAMP = [(0.05, (40, 80, 200)), (0.15, (0, 170, 220)), (0.27, (40, 175, 70)),
        (0.42, (235, 200, 0)), (0.60, (245, 125, 0))]

# Data Settings
NUM_BINS = 120         # distances per scan
ANGLE_STEP_CDEG = 100  # 1 degree between bins, unless the scan says otherwise
F_UNREF, F_INCOMPLETE = 1, 2 


class MapModel:
    """The height map"""

    # Resets grid on launch
    def __init__(self):
        self.reset()

    # Sets every cell measurement to None
    def reset(self):
        self.high = [[None] * N for _ in range(N)]
        self.seen = set()
        self.hook_h = None                                # hook height above floor
        self.hook_pos = None                              # (bridge_mm, trolley_mm) of the hook

    def add(self, scan):
        """Add one scan. Returns the row it filled, or None if it was skipped."""
        bridge = int(scan['bridge_mm'])
        trolley = int(scan['trolley_mm'])
        hoist = int(scan['hoist_mm'])
        start = scan.get('start_angle_cdeg', -6000) / 100     # degrees from straight down
        step = scan.get('angle_step_cdeg', ANGLE_STEP_CDEG) / 100
        dist = scan['dist_mm']

        self.hook_h = (MOUNT_H_MM - hoist) / 1000         # hoist = hook distance below scanner
        self.hook_pos = (bridge, trolley)                 # the hook hangs straight under the trolley
        if scan.get('flags', 0) & (F_UNREF | F_INCOMPLETE):
            return None                                   # not mappable
        seq = scan.get('seq')                             # optional: skip repeats
        if seq is not None:
            if seq in self.seen:
                return None
            self.seen.add(seq)
        row = bridge // CELL_MM                           # integer mm: no float rounding errors
        if not 0 <= row < N:
            return None
        for i, d in enumerate(dist):
            if d <= 0:                                    # 0 = no reading
                continue
            a = math.radians(start + (i + 0.5) * step)   # bin centre, from straight down
            col = int(round(trolley + d * math.sin(a)) // CELL_MM) # Find column
            h = (MOUNT_H_MM - d * math.cos(a)) / 1000     # Find height
            # Store height if it's the highest point in the cell
            if 0 <= col < N and (self.high[row][col] is None or h > self.high[row][col]):
                self.high[row][col] = h
        return row


# Parse MQTT payload
def parse_scan(payload):
    try:
        scan = json.loads(payload)
        if len(scan['dist_mm']) != NUM_BINS:
            return None
        int(scan['bridge_mm']), int(scan['trolley_mm']), int(scan['hoist_mm'])
        return scan
    except (ValueError, KeyError, TypeError):
        return None


# Turns heights into colours by using the two nearest entries in RAMP
def height_colour(h):
    h = max(RAMP[0][0], min(H_MAX, h))
    for (h0, c0), (h1, c1) in zip(RAMP, RAMP[1:]):
        if h <= h1:
            f = (h - h0) / (h1 - h0)
            return '#%02x%02x%02x' % tuple(round(a + (b - a) * f) for a, b in zip(c0, c1))
    return '#%02x%02x%02x' % RAMP[-1][1]


class Viewer:
    # Builds the window
    def __init__(self, root, inbox):
        self.root, self.inbox = root, inbox
        self.model = MapModel()
        self.slice_row = None
        self.last_record = None
        self.node_state = 'unknown'    # from the "online" topic
        root.title('Lidar map')
        self.ox, self.oy = 40, 24
        # Tkinter drawing surface
        self.cv = tk.Canvas(root, width=self.ox + N * PX + 12, height=self.oy + N * PX + 72,
                            bg='white', highlightthickness=0)
        self.cv.pack(padx=10, pady=(10, 0))
        # One rectangle per cell
        self.cells = [[self.cv.create_rectangle(self.ox + c * PX, self.oy + r * PX,
                                                self.ox + (c + 1) * PX, self.oy + (r + 1) * PX,
                                                outline='#c8c8c8', fill=UNKNOWN)
                       for c in range(N)] for r in range(N)]
        for k in range(0, N + 1, 4):
            m = k * CELL_MM / 1000
            self.cv.create_text(self.ox + k * PX, self.oy + N * PX + 12, text=f'{m:.1f}')
            self.cv.create_text(self.ox - 8, self.oy + k * PX, text=f'{m:.1f}', anchor='e')
        self.cv.create_text(self.ox + N * PX / 2, self.oy + N * PX + 30, text='Across the bay (m)')
        self.cv.create_text(self.ox, 10, text='Along the runway (m)', anchor='w')
        # Link status, top right
        self.status = self.cv.create_text(self.ox + N * PX, 10, text='Waiting for data', anchor='e',
                                          fill='#808080')
        # Legend
        self.draw_legend(self.oy + N * PX + 50)
        self.slice = self.cv.create_rectangle(0, 0, 0, 0, outline='#1e88e5', width=2, state='hidden')
        # Hook marker: white disc with a black cross, drawn on top of the map
        self.hook = [self.cv.create_oval(0, 0, 0, 0, fill='white', outline='black', width=2),
                     self.cv.create_line(0, 0, 0, 0, width=2),
                     self.cv.create_line(0, 0, 0, 0, width=2)]
        for item in self.hook:
            self.cv.itemconfig(item, state='hidden')
        # Hook height, top centre
        self.hook_text = self.cv.create_text(self.ox + N * PX / 2, 10, text='', fill='#202020')

        # Button
        tk.Button(root, text='Reset', width=8, command=self.reset).pack(pady=10)

        self.redraw()
        self.poll()

    # Maps every scan that has arrived since the last check, then schedules the next check
    def poll(self):
        changed = False
        while not self.inbox.empty():
            kind, payload = self.inbox.get()
            if kind == 'online':
                self.node_state = payload
                continue
            scan = parse_scan(payload)
            if scan is None:                          # not one of our scans
                continue
            row = self.model.add(scan)
            self.last_record = time.monotonic()
            if row is not None:
                self.slice_row = row
            changed = True
        if changed:
            self.redraw()
        self.update_status()
        self.root.after(POLL_MS, self.poll)

    # Live / stale / offline label
    def update_status(self):
        if self.node_state == 'offline':
            text, colour = 'Node offline', CLOSE
        elif self.last_record is None:
            text, colour = 'Waiting for data', '#808080'
        elif time.monotonic() - self.last_record > STALE_S:
            text, colour = 'Stale: no new data', CLOSE
        else:
            text, colour = 'Live', '#2e7d32'
        self.cv.itemconfig(self.status, text=text, fill=colour)

    # Clears the map
    def reset(self):
        self.model.reset()
        self.slice_row = None
        self.redraw()

    def draw_legend(self, y):
        """One line under the map: height scale, then free / unknown / close swatches."""
        x = self.ox
        self.cv.create_text(x, y, text='Height', anchor='w')
        x += 46
        for i in range(100):
            h = OBSTACLE_M + (H_MAX - OBSTACLE_M) * i / 99
            self.cv.create_line(x + i, y - 6, x + i, y + 6, fill=height_colour(h))
        self.cv.create_text(x + 104, y, text=f'{OBSTACLE_M:.2f}–{H_MAX:.1f} m', anchor='w')
        x += 190
        for colour, label in ((FREE, 'Free'), (UNKNOWN, 'Unknown'), (CLOSE, 'Near hook')):
            self.cv.create_rectangle(x, y - 6, x + 12, y + 6, fill=colour, outline='#808080')
            self.cv.create_text(x + 16, y, text=label, anchor='w')
            x += 40 + 7 * len(label)
        self.draw_hook_symbol(x + 6, y, 6)
        self.cv.create_text(x + 16, y, text='Hook', anchor='w')

    def draw_hook_symbol(self, x, y, r):
        """A small copy of the hook marker, for the legend."""
        self.cv.create_oval(x - r, y - r, x + r, y + r, fill='white', outline='black', width=2)
        self.cv.create_line(x - r + 2, y, x + r - 2, y, width=2)
        self.cv.create_line(x, y - r + 2, x, y + r - 2, width=2)

    # Returns true when a height is within CLOSE_M of the hook
    def is_close(self, h):
        """True when the surface is within CLOSE_M of the hook's height, or higher than it."""
        hook = self.model.hook_h
        return hook is not None and h >= hook - CLOSE_M

    # Recolours every cell
    def redraw(self):
        for r in range(N):
            for c in range(N):
                h = self.model.high[r][c]
                if h is None:
                    fill = UNKNOWN                     # never seen
                elif h < OBSTACLE_M:
                    fill = FREE                        # floor
                elif self.is_close(h):
                    fill = CLOSE                       # obstacle near the hook's height
                else:
                    fill = height_colour(h)            # obstacle, coloured by height
                self.cv.itemconfig(self.cells[r][c], fill=fill)
        if self.slice_row is None:
            self.cv.itemconfig(self.slice, state='hidden')
        else:
            y = self.oy + self.slice_row * PX
            self.cv.coords(self.slice, self.ox, y, self.ox + N * PX, y + PX)
            self.cv.itemconfig(self.slice, state='normal')
            self.cv.tag_raise(self.slice)
        self.draw_hook()

    # Moves the hook marker to the crane's position and shows its height
    def draw_hook(self):
        pos, hook_h = self.model.hook_pos, self.model.hook_h
        if pos is None:
            for item in self.hook:
                self.cv.itemconfig(item, state='hidden')
            self.cv.itemconfig(self.hook_text, text='')
            return
        bridge, trolley = pos
        # Exact position, not snapped to a cell; kept on the map if it is just outside
        x = self.ox + min(max(trolley / CELL_MM, 0), N) * PX
        y = self.oy + min(max(bridge / CELL_MM, 0), N) * PX
        r = HOOK_R
        self.cv.coords(self.hook[0], x - r, y - r, x + r, y + r)
        self.cv.coords(self.hook[1], x - r + 3, y, x + r - 3, y)
        self.cv.coords(self.hook[2], x, y - r + 3, x, y + r - 3)
        for item in self.hook:
            self.cv.itemconfig(item, state='normal')
            self.cv.tag_raise(item)
        self.cv.itemconfig(self.hook_text, text=f'Hook {hook_h:.2f} m above floor')


# Connects to the broker and opens the tkinter window
def main():
    inbox = queue.Queue()                  # hands messages from the MQTT thread to the window

    def on_connect(client, userdata, flags, reason_code, properties=None):
        client.subscribe(TOPIC_SCAN, qos=1)
        client.subscribe(TOPIC_ONLINE, qos=1)
        print(f'Connected to {BROKER}, listening on {TOPIC_SCAN}')

    def on_message(client, userdata, msg):  # runs on paho's thread: don't touch tkinter here
        if msg.topic == TOPIC_ONLINE:
            inbox.put(('online', msg.payload.decode(errors='replace')))
        else:
            inbox.put(('scan', msg.payload))

    client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
    client.on_connect = on_connect
    client.on_message = on_message
    client.connect(BROKER, PORT)
    client.loop_start()                    # paho runs in the background

    root = tk.Tk()
    Viewer(root, inbox)
    root.mainloop()
    client.loop_stop()


if __name__ == '__main__':
    main()
