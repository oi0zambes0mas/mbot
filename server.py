import serial
import heapq
import time
import threading
from flask import Flask, jsonify, send_file

app = Flask(__name__)

# ── Configuration ─────────────────────────────────────────────
SERIAL_PORT    = '/dev/ttyACM0'
BAUD_RATE      = 115200
GRID_SIZE      = 30
WALL_THRESHOLD = 15
CMD_TIMEOUT    = 5
CMD_RETRIES    = 3

# ── Direction System ──────────────────────────────────────────
DIR       = [(-1,0), (0,1), (1,0), (0,-1)]
DIR_NAMES = ['N', 'E', 'S', 'W']

# ── State ─────────────────────────────────────────────────────
UNKNOWN = 0
FREE    = 1
WALL    = 2

grid          = [[UNKNOWN]*GRID_SIZE for _ in range(GRID_SIZE)]
visited       = set()
robot_pos     = [GRID_SIZE//2, GRID_SIZE//2]
robot_facing  = 0
start_pos     = tuple(robot_pos)
last_distance = 0
status_msg    = "Connecting to mBot..."
is_exploring  = False
serial_lock   = threading.Lock()
ser           = None

# ── Serial Connection (runs in background) ────────────────────
def connect():
    global ser, status_msg
    print("Connecting to mBot...")
    while True:
        try:
            s = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=CMD_TIMEOUT)
            time.sleep(2)
            s.reset_input_buffer()
            ser = s
            status_msg = "Connected to mBot!"
            print("✅ Connected to mBot!")
            return
        except Exception as e:
            status_msg = f"Waiting for mBot..."
            print(f"⏳ Waiting for mBot... ({e})")
            time.sleep(2)

# Start serial connection in background so Flask starts immediately
threading.Thread(target=connect, daemon=True).start()

# ── Send Command ──────────────────────────────────────────────
def send(cmd):
    global ser, status_msg
    if ser is None:
        status_msg = "mBot not connected yet..."
        return ''
    with serial_lock:
        for attempt in range(CMD_RETRIES):
            try:
                ser.reset_input_buffer()
                ser.write(f"{cmd}\n".encode())
                deadline = time.time() + CMD_TIMEOUT
                while time.time() < deadline:
                    if ser.in_waiting > 0:
                        return ser.readline().decode().strip()
                    time.sleep(0.05)
                print(f"⚠️  Timeout on '{cmd}', attempt {attempt+1}/{CMD_RETRIES}")
            except OSError:
                status_msg = "Reconnecting..."
                print("🔌 Serial dropped! Reconnecting...")
                ser = None
                threading.Thread(target=connect, daemon=True).start()
                time.sleep(3)
    return ''

# ── Sensor ────────────────────────────────────────────────────
def scan():
    global last_distance
    resp = send('SCAN')
    try:
        val = float(resp)
        last_distance = val if val > 0 else 999
    except:
        last_distance = 999
    return last_distance

# ── Movement ──────────────────────────────────────────────────
def move_forward():
    global robot_pos
    d = DIR[robot_facing]
    nr, nc = robot_pos[0]+d[0], robot_pos[1]+d[1]
    if 0 <= nr < GRID_SIZE and 0 <= nc < GRID_SIZE:
        send('F')
        robot_pos[0], robot_pos[1] = nr, nc
        grid[nr][nc] = FREE

def turn_left():
    global robot_facing
    send('TL')
    robot_facing = (robot_facing - 1) % 4

def turn_right():
    global robot_facing
    send('TR')
    robot_facing = (robot_facing + 1) % 4

def turn_to(target_facing):
    diff = (target_facing - robot_facing) % 4
    if diff == 1:   turn_right()
    elif diff == 3: turn_left()
    elif diff == 2: turn_right(); turn_right()

def mark_wall_ahead():
    d = DIR[robot_facing]
    wr, wc = robot_pos[0]+d[0], robot_pos[1]+d[1]
    if 0 <= wr < GRID_SIZE and 0 <= wc < GRID_SIZE:
        grid[wr][wc] = WALL

# ── Dijkstra ──────────────────────────────────────────────────
def dijkstra(start, goal):
    open_set  = [(0, start)]
    came_from = {}
    cost      = {start: 0}
    while open_set:
        _, current = heapq.heappop(open_set)
        if current == goal:
            path = []
            while current in came_from:
                path.append(current)
                current = came_from[current]
            path.append(start)
            return path[::-1]
        for dr, dc in DIR:
            nb = (current[0]+dr, current[1]+dc)
            if (0 <= nb[0] < GRID_SIZE and
                0 <= nb[1] < GRID_SIZE and
                grid[nb[0]][nb[1]] != WALL):
                nc2 = cost[current] + 1
                if nc2 < cost.get(nb, float('inf')):
                    cost[nb] = nc2
                    heapq.heappush(open_set, (nc2, nb))
                    came_from[nb] = current
    return None

def navigate_to(target):
    path = dijkstra(tuple(robot_pos), target)
    if not path: return
    for i in range(1, len(path)):
        dr = path[i][0]-path[i-1][0]
        dc = path[i][1]-path[i-1][1]
        turn_to(DIR.index((dr, dc)))
        move_forward()

# ── DFS Exploration ───────────────────────────────────────────
def run_explore():
    global is_exploring, status_msg
    is_exploring = True
    status_msg   = "Exploring maze..."
    grid[robot_pos[0]][robot_pos[1]] = FREE
    visited.add(tuple(robot_pos))
    stack = [tuple(robot_pos)]

    while stack and is_exploring:
        found = False
        for _ in range(4):
            dist  = scan()
            ahead = (robot_pos[0]+DIR[robot_facing][0],
                     robot_pos[1]+DIR[robot_facing][1])
            if dist <= WALL_THRESHOLD:
                mark_wall_ahead()
            elif (0 <= ahead[0] < GRID_SIZE and
                  0 <= ahead[1] < GRID_SIZE and
                  tuple(ahead) not in visited):
                move_forward()
                visited.add(tuple(robot_pos))
                stack.append(tuple(robot_pos))
                found = True
                status_msg = f"Exploring... {len(visited)} cells mapped"
                break
            turn_right()

        if not found:
            stack.pop()
            if stack:
                status_msg = f"Backtracking... {len(visited)} cells mapped"
                navigate_to(stack[-1])

    is_exploring = False
    status_msg   = f"Exploration complete! {len(visited)} cells mapped."

# ── Flask Routes ──────────────────────────────────────────────
@app.route('/')
def index():
    return send_file('index.html')

@app.route('/state')
def state():
    return jsonify({
        'robot_pos':    robot_pos,
        'facing':       robot_facing,
        'facing_name':  DIR_NAMES[robot_facing],
        'distance':     last_distance,
        'status':       status_msg,
        'is_exploring': is_exploring,
        'visited':      len(visited),
        'grid_size':    GRID_SIZE,
        'grid':         grid,
        'start':        list(start_pos),
        'connected':    ser is not None,
    })

@app.route('/cmd/forward')
def cmd_forward():
    dist = scan()
    if dist > WALL_THRESHOLD:
        move_forward()
        return jsonify({'ok': True, 'status': 'Moved forward'})
    return jsonify({'ok': False, 'status': f'Obstacle at {dist:.1f}cm!'})

@app.route('/cmd/backward')
def cmd_backward():
    global robot_facing
    robot_facing = (robot_facing + 2) % 4
    send('TR'); send('TR')
    dist = scan()
    if dist > WALL_THRESHOLD:
        move_forward()
    robot_facing = (robot_facing + 2) % 4
    send('TR'); send('TR')
    return jsonify({'ok': True, 'status': 'Moved backward'})

@app.route('/cmd/left')
def cmd_left():
    turn_left()
    return jsonify({'ok': True, 'status': 'Turned left'})

@app.route('/cmd/right')
def cmd_right():
    turn_right()
    return jsonify({'ok': True, 'status': 'Turned right'})

@app.route('/cmd/stop')
def cmd_stop():
    global is_exploring
    is_exploring = False
    send('STOP')
    return jsonify({'ok': True, 'status': 'Stopped'})

@app.route('/cmd/scan')
def cmd_scan():
    dist = scan()
    return jsonify({'ok': True, 'distance': dist, 'status': f'Distance: {dist:.1f}cm'})

@app.route('/cmd/explore')
def cmd_explore():
    if ser is None:
        return jsonify({'ok': False, 'status': 'mBot not connected!'})
    if is_exploring:
        return jsonify({'ok': False, 'status': 'Already exploring!'})
    threading.Thread(target=run_explore, daemon=True).start()
    return jsonify({'ok': True, 'status': 'Exploration started!'})

@app.route('/cmd/goto/<int:r>/<int:c>')
def cmd_goto(r, c):
    if grid[r][c] == WALL:
        return jsonify({'ok': False, 'status': 'That is a wall!'})
    path = dijkstra(tuple(robot_pos), (r, c))
    if not path:
        return jsonify({'ok': False, 'status': 'No path found!'})
    def run():
        global status_msg
        status_msg = f"Navigating to ({r},{c})..."
        for i in range(1, len(path)):
            dr = path[i][0]-path[i-1][0]
            dc = path[i][1]-path[i-1][1]
            turn_to(DIR.index((dr, dc)))
            move_forward()
        status_msg = f"Arrived at ({r},{c})!"
    threading.Thread(target=run, daemon=True).start()
    return jsonify({'ok': True, 'status': f'Navigating to ({r},{c})', 'steps': len(path)-1})

@app.route('/cmd/reset')
def cmd_reset():
    global grid, visited, robot_pos, robot_facing, start_pos, status_msg
    grid         = [[UNKNOWN]*GRID_SIZE for _ in range(GRID_SIZE)]
    visited      = set()
    robot_pos    = [GRID_SIZE//2, GRID_SIZE//2]
    robot_facing = 0
    start_pos    = tuple(robot_pos)
    status_msg   = "Map reset"
    return jsonify({'ok': True, 'status': 'Map reset!'})

# ── Run ───────────────────────────────────────────────────────
if __name__ == '__main__':
    print("\n🤖 mBot Control Server starting...")
    print("Open http://robot.local:5000 on your laptop\n")
    app.run(host='0.0.0.0', port=5000, threaded=True)
