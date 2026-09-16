#!/usr/bin/env python3
import argparse
import getpass
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import queue
import shutil
import subprocess
import threading
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk
import webbrowser


SCAN_SUFFIXES = {'.las', '.laz', '.e57'}


LEGACY_CONFIG_NAME = '.trimble_perspective_bridge.json'

# The console used to be named for one scanner vendor, and so did its
# settings file and two of its keys. Operators should not have to retype
# a working configuration because the name changed.
LEGACY_KEYS = {
    'perspective_exe': 'scanner_exe',
}


def migrate_config(data):
    """Carry values over from the names this app used to use."""
    for old_key, new_key in LEGACY_KEYS.items():
        if old_key in data and not data.get(new_key):
            data[new_key] = data.pop(old_key)
        data.pop(old_key, None)
    return data


def load_json(path, defaults):
    if not path.is_file():
        legacy = path.parent / LEGACY_CONFIG_NAME
        if not legacy.is_file():
            return defaults.copy()
        path = legacy
    with path.open('r', encoding='utf-8') as stream:
        data = migrate_config(json.load(stream))
    config = defaults.copy()
    config.update(data)
    return config


def save_json(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('w', encoding='utf-8') as stream:
        json.dump(data, stream, indent=2, sort_keys=True)


def newest_scan(scan_dir):
    if not scan_dir.is_dir():
        return None
    candidates = [
        path for path in scan_dir.iterdir()
        if path.is_file() and path.suffix.lower() in SCAN_SUFFIXES
    ]
    if not candidates:
        return None
    return max(candidates, key=lambda path: path.stat().st_mtime)


def file_is_stable(path, stable_age_sec):
    first = path.stat()
    if time.time() - first.st_mtime < stable_age_sec:
        return False
    time.sleep(0.5)
    second = path.stat()
    return first.st_size == second.st_size


def windows_http_url(config):
    host = config.get('windows_advertise_host') or config.get('listen_host')
    if host in {'', '0.0.0.0'}:
        host = 'WINDOWS_IP'
    return f'http://{host}:{int(config["listen_port"])}'


def dashboard_html():
    return """<!doctype html>
<html lang="en">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>TxDOT Inspection Console</title>
  <style>
    :root {
      --blue: #003f6b;
      --light-blue: #1788c9;
      --red: #bf0d3e;
      --ink: #17212f;
      --muted: #657386;
      --bg: #eef3f8;
      --card: #ffffff;
      --line: #d9e3ef;
    }
    * { box-sizing: border-box; }
    body {
      margin: 0;
      font-family: "Segoe UI", Arial, sans-serif;
      color: var(--ink);
      background: var(--bg);
    }
    header {
      background: linear-gradient(135deg, var(--blue), #075c91);
      color: white;
      padding: 28px 34px 24px;
      border-bottom: 6px solid var(--red);
    }
    .brand {
      display: flex;
      align-items: center;
      gap: 20px;
      max-width: 1180px;
      margin: 0 auto;
    }
    .mark {
      width: 112px;
      height: 72px;
      border-radius: 10px;
      background: white;
      color: var(--blue);
      display: grid;
      place-items: center;
      font-weight: 800;
      letter-spacing: .04em;
      line-height: 1.05;
      text-align: center;
      box-shadow: 0 10px 28px rgba(0,0,0,.18);
    }
    h1 { margin: 0; font-size: 30px; letter-spacing: .01em; }
    .subtitle { margin-top: 6px; color: #cfe8fa; font-size: 15px; }
    main {
      max-width: 1180px;
      margin: 24px auto;
      padding: 0 18px 32px;
    }
    .grid {
      display: grid;
      grid-template-columns: 1.1fr .9fr;
      gap: 18px;
    }
    .card {
      background: var(--card);
      border: 1px solid var(--line);
      border-radius: 10px;
      box-shadow: 0 10px 30px rgba(24, 43, 64, .07);
      padding: 18px;
    }
    .state {
      display: flex;
      justify-content: space-between;
      gap: 16px;
      align-items: flex-start;
    }
    .pill {
      display: inline-flex;
      align-items: center;
      gap: 8px;
      border-radius: 999px;
      background: #e8f4fb;
      color: var(--blue);
      border: 1px solid #c4dfef;
      padding: 8px 12px;
      font-weight: 700;
      white-space: nowrap;
    }
    .dot {
      width: 10px;
      height: 10px;
      border-radius: 50%;
      background: var(--light-blue);
      box-shadow: 0 0 0 4px rgba(23,136,201,.15);
    }
    h2 {
      margin: 0 0 12px;
      color: var(--blue);
      font-size: 16px;
      text-transform: uppercase;
      letter-spacing: .08em;
    }
    .big {
      font-size: 34px;
      font-weight: 800;
      color: var(--blue);
      margin: 8px 0 6px;
    }
    .detail { color: var(--muted); font-size: 15px; min-height: 22px; }
    .actions {
      display: grid;
      grid-template-columns: repeat(3, 1fr);
      gap: 10px;
      margin-top: 18px;
    }
    button {
      border: 0;
      border-radius: 8px;
      padding: 13px 14px;
      cursor: pointer;
      font-weight: 800;
      font-size: 14px;
      transition: transform .08s ease, filter .12s ease;
    }
    button:hover { filter: brightness(.96); }
    button:active { transform: translateY(1px); }
    .primary { background: var(--blue); color: white; }
    .danger { background: var(--red); color: white; }
    .secondary { background: #dfeaf3; color: var(--blue); }
    dl {
      display: grid;
      grid-template-columns: 160px 1fr;
      gap: 9px 12px;
      margin: 0;
    }
    dt { color: var(--muted); }
    dd { margin: 0; font-weight: 650; word-break: break-word; }
    .log {
      margin-top: 18px;
      background: #071524;
      color: #dbeafe;
      border-radius: 10px;
      padding: 14px;
      height: 260px;
      overflow: auto;
      font: 13px/1.45 Consolas, monospace;
    }
    .event { border-bottom: 1px solid rgba(255,255,255,.08); padding: 4px 0; }
    @media (max-width: 900px) {
      .grid { grid-template-columns: 1fr; }
      .actions { grid-template-columns: 1fr; }
      .brand { align-items: flex-start; }
      h1 { font-size: 24px; }
    }
  </style>
</head>
<body>
  <header>
    <div class="brand">
      <div class="mark">TxDOT<br>INSP</div>
      <div>
        <h1>Inspection Console</h1>
        <div class="subtitle">Start and watch the robot. Hand off a scan when it asks for one.</div>
      </div>
    </div>
  </header>
  <main>
    <div class="grid">
      <section class="card">
        <div class="state">
          <div>
            <h2>Mission State</h2>
            <div class="big" id="state">Loading...</div>
            <div class="detail" id="detail"></div>
          </div>
          <div class="pill"><span class="dot"></span><span id="health">Checking</span></div>
        </div>
        <div class="actions">
          <button class="primary" onclick="post('/ui/start')">Start Mission</button>
          <button class="danger" onclick="post('/ui/stop')">Stop Mission</button>
          <button class="secondary" onclick="post('/scan_finished', {reason:'dashboard released the robot to the next scan location'})">Next Scan Location</button>
          <button class="secondary" onclick="post('/ui/finish')">Finish Mission</button>
        </div>
      </section>
      <section class="card">
        <h2>System Snapshot</h2>
        <dl>
          <dt>Pending Scan</dt><dd id="pending">-</dd>
          <dt>Last Transfer</dt><dd id="transfer">-</dd>
          <dt>Last Request</dt><dd id="request">-</dd>
          <dt>Windows Bridge</dt><dd id="bridge-url">-</dd>
        </dl>
      </section>
    </div>
    <section class="card" style="margin-top:18px">
      <h2>Mission Log</h2>
      <div class="log" id="log"></div>
    </section>
  </main>
  <script>
    async function post(path, body = {}) {
      await fetch(path, {
        method: 'POST',
        headers: {'Content-Type': 'application/json'},
        body: JSON.stringify(body)
      });
      await refresh();
    }
    function text(value) {
      if (value === null || value === undefined || value === '') return '-';
      if (typeof value === 'object') return JSON.stringify(value);
      return String(value);
    }
    async function refresh() {
      try {
        const res = await fetch('/status');
        const data = await res.json();
        document.getElementById('health').textContent = data.ok ? 'Online' : 'Offline';
        document.getElementById('state').textContent = text(data.process_state);
        document.getElementById('detail').textContent = text(data.process_detail);
        document.getElementById('pending').textContent = data.pending_scan ? 'Yes' : 'No';
        document.getElementById('transfer').textContent = text(data.last_transferred);
        document.getElementById('request').textContent = text(data.last_scan_request);
        document.getElementById('bridge-url').textContent = text(data.bridge_url);
        const log = document.getElementById('log');
        log.innerHTML = (data.recent_events || []).map(e => `<div class="event">${e}</div>`).join('');
        log.scrollTop = log.scrollHeight;
      } catch (error) {
        document.getElementById('health').textContent = 'Offline';
        document.getElementById('detail').textContent = error;
      }
    }
    refresh();
    setInterval(refresh, 1000);
  </script>
</body>
</html>"""


class BridgeServer(ThreadingHTTPServer):

    def __init__(self, address, app):
        super().__init__(address, BridgeHandler)
        self.app = app


class BridgeHandler(BaseHTTPRequestHandler):

    # The dashboard polls /status once a second, so logging every request
    # buries the events that matter under hundreds of identical lines.
    QUIET_PATHS = ('/status', '/health', '/', '/favicon.ico')

    def log_message(self, fmt, *args):
        line = fmt % args
        if any(f' {path} ' in line for path in self.QUIET_PATHS):
            return
        self.server.app.log(f'HTTP: {line}')

    def do_GET(self):
        if self.path in {'/', '/dashboard'}:
            self.send_html(200, dashboard_html())
            return
        if self.path in {'/health', '/status'}:
            self.send_json(200, self.server.app.status_payload())
            return
        self.send_json(404, {'error': 'not found'})

    def do_POST(self):
        body = self.read_json()
        if self.path == '/scan_request':
            self.server.app.enqueue_scan_request(body)
            self.send_json(202, {'accepted': True})
            return
        if self.path == '/scan_finished':
            self.server.app.events.put(('scan_finished', body or {}))
            return self.send_json(200, {'ok': True})
        if self.path == '/waypoint_arrived':
            self.server.app.enqueue_waypoint_arrival(body)
            self.send_json(202, {'accepted': True})
            return
        if self.path == '/jetson_ready':
            self.server.app.enqueue_jetson_ready(body)
            self.send_json(202, {'accepted': True})
            return
        if self.path == '/process_status':
            self.server.app.enqueue_process_status(body)
            self.send_json(202, {'accepted': True})
            return
        if self.path == '/ui/start':
            self.server.app.enqueue_ui_start()
            self.send_json(202, {'accepted': True})
            return
        if self.path == '/ui/stop':
            self.server.app.enqueue_ui_stop()
            self.send_json(202, {'accepted': True})
            return
        if self.path == '/ui/finish':
            self.server.app.events.put(('ui_finish', {}))
            self.send_json(202, {'accepted': True})
            return
        self.send_json(404, {'error': 'not found'})

    def read_json(self):
        length = int(self.headers.get('content-length', '0'))
        if length == 0:
            return {}
        raw = self.rfile.read(length).decode('utf-8')
        return json.loads(raw)

    def send_json(self, status, payload):
        encoded = json.dumps(payload).encode('utf-8')
        self.send_response(status)
        self.send_header('content-type', 'application/json')
        self.send_header('content-length', str(len(encoded)))
        self.end_headers()
        self.wfile.write(encoded)

    def send_html(self, status, html):
        encoded = html.encode('utf-8')
        self.send_response(status)
        self.send_header('content-type', 'text/html; charset=utf-8')
        self.send_header('content-length', str(len(encoded)))
        self.end_headers()
        self.wfile.write(encoded)


class RobotConsoleApp:

    DEFAULTS = {
        'listen_host': '0.0.0.0',
        'windows_advertise_host': '',
        'listen_port': 8765,
        # Blank on purpose. A plausible-looking default here reads as a
        # working value and sends the operator chasing a password failure
        # when the real problem is the username. Both are filled in during
        # INSTALL Part 3 step 7, from `whoami` on the Jetson.
        'jetson_host': '',
        'jetson_user': '',
        'jetson_workspace': '~/ros2_ws',
        'jetson_mode': 'mission',
        'ssh_command': 'ssh',
        'ssh_force_tty': False,
        'remote_start_command': '',
        'remote_stop_command': '',
        'scanner_exe': '',
        'export_command': '',
        'export_dir': str(Path.home() / 'Documents' / 'ScannerExports'),
        'reduced_scan_dir': str(
            Path.home() / 'Documents' / 'JetsonScans'
        ),
        'jetson_max_points': 500000,
        'jetson_scan_dir': r'\\JETSON\scans',
        'stable_age_sec': 5.0,
        # Scans stay on the scanner during the mission; nothing is sent to
        # the Jetson, because no scan feeds localization or planning any
        # more. Turn these on only for offline debugging of the old path.
        'auto_transfer': False,
        'transfer_reduced_scan': False,
        'auto_scan_on_waypoint': True,
        # The robot parks in SCAN at each vantage and is released to the next
        # scan location only when the operator presses "Next scan location".
        # When this is off (default), a new scan export no longer
        # releases the robot on its own; the folder is still watched for the
        # log and optional transfer. Turn it on to restore the old behaviour
        # where a finished export advances the robot automatically.
        'advance_on_file_export': False,
        # Off by default: most runs never file an E57 through this app,
        # and a file dialog on every Finish Mission is pure friction.
        'file_scan_on_finish': False,
        # Mission area, sent to the Jetson with every Start Mission so it can
        # be changed from here instead of by editing the config on the robot.
        # Blank means "don't override": the Jetson's config/site.env applies.
        'exploration_radius_m': '',
        'mission_max_excursion_m': '',
        # Where the operator's end-of-mission E57 export is filed.
        'mission_output_dir': str(Path.home() / 'Documents' / 'MissionOutput'),
        'logo_path': '',
        'open_browser_on_start': True,
    }

    def __init__(self, config_path):
        self.config_path = Path(config_path).expanduser()
        self.config = load_json(self.config_path, self.DEFAULTS)
        self.events = queue.Queue()
        self.stop_event = threading.Event()
        self.last_transferred = None
        self.pending_scan = False
        self.last_scan_request = None
        # The robot stands still until it hears a scan finished, so this
        # counter is what releases it. It advances when a new export shows
        # up in the export folder, or when the operator says so.
        self.scans_completed = 0
        self.scan_state = 'idle'
        self.uploaded_e57 = None
        self.mission_finished = False
        self.last_seen_scan = None
        self.jetson_process = None
        self.jetson_ready = False
        self.process_state = 'Idle'
        self.process_detail = 'Waiting for Start'
        self.recent_events = []

        self.root = tk.Tk()
        self.root.title('TxDOT Inspection Console')
        self.root.geometry('1120x820')
        self.root.configure(bg='#f4f7fb')

        self.variables = {}
        self.log_text = None
        self.status_var = tk.StringVar(value='State: Starting')
        self.detail_var = tk.StringVar(value='Initializing Windows bridge...')
        self.jetson_status_var = tk.StringVar(value='Waiting')
        self.scanner_status_var = tk.StringVar(value='Waiting')
        self.upload_status_var = tk.StringVar(value='Waiting')
        self.logo_image = None
        self.logo_label = None
        self.server = None
        self.server_thread = None
        self.watch_thread = None

        self.build_ui()
        self.load_variables()
        self.start_background_services()
        self.root.protocol('WM_DELETE_WINDOW', self.close)
        self.root.after(250, self.process_events)

    def build_ui(self):
        style = ttk.Style()
        style.theme_use('clam')
        style.configure('.', font=('Segoe UI', 10))
        style.configure('TFrame', background='#f4f7fb')
        style.configure('Card.TFrame', background='white', relief='flat')
        style.configure('Header.TFrame', background='#003f6b')
        style.configure('HeaderTitle.TLabel', background='#003f6b',
                        foreground='white', font=('Segoe UI', 20, 'bold'))
        style.configure('HeaderSub.TLabel', background='#003f6b',
                        foreground='#d9ecff', font=('Segoe UI', 10))
        style.configure('State.TLabel', background='white',
                        foreground='#003f6b', font=('Segoe UI', 16, 'bold'))
        style.configure('Detail.TLabel', background='white',
                        foreground='#263746', font=('Segoe UI', 10))
        style.configure('Section.TLabel', background='#f4f7fb',
                        foreground='#003f6b', font=('Segoe UI', 11, 'bold'))
        style.configure('SectionTitle.TLabel', background='#f4f7fb',
                        foreground='#003f6b', font=('Segoe UI', 11, 'bold'))
        style.configure('Hint.TLabel', background='#f4f7fb',
                        foreground='#657386', font=('Segoe UI', 9))
        style.configure('CardTitle.TLabel', background='white',
                        foreground='#657386', font=('Segoe UI', 9, 'bold'))
        style.configure('CardValue.TLabel', background='white',
                        foreground='#003f6b', font=('Segoe UI', 14, 'bold'))
        style.configure('Primary.TButton', background='#003f6b',
                        foreground='white', padding=(14, 9))
        style.map('Primary.TButton', background=[('active', '#075c91')])
        style.configure('Danger.TButton', background='#bf0d3e',
                        foreground='white', padding=(14, 9))
        style.map('Danger.TButton', background=[('active', '#a80b36')])
        style.configure('Tool.TButton', padding=(12, 8))
        style.configure('TNotebook', background='#f4f7fb', borderwidth=0)
        style.configure('TNotebook.Tab', padding=(16, 8))

        outer = ttk.Frame(self.root, padding=14)
        outer.pack(fill='both', expand=True)

        header = ttk.Frame(outer, style='Header.TFrame', padding=16)
        header.pack(fill='x', pady=(0, 12))
        self.logo_label = ttk.Label(header, background='#003f6b')
        self.logo_label.pack(side='left', padx=(0, 16))
        title_block = ttk.Frame(header, style='Header.TFrame')
        title_block.pack(side='left', fill='x', expand=True)
        ttk.Label(
            title_block,
            text='TxDOT Inspection Console',
            style='HeaderTitle.TLabel',
        ).pack(anchor='w')
        ttk.Label(
            title_block,
            text='Start and watch the robot. Hand off a scan when it asks for one.',
            style='HeaderSub.TLabel',
        ).pack(anchor='w', pady=(4, 0))

        stripe = tk.Frame(outer, height=5, bg='#bf0d3e')
        stripe.pack(fill='x', pady=(0, 12))

        notebook = ttk.Notebook(outer)
        notebook.pack(fill='both', expand=True)

        mission_tab = ttk.Frame(notebook, padding=16)
        settings_tab = ttk.Frame(notebook, padding=16)
        notebook.add(mission_tab, text='Mission Control')
        notebook.add(settings_tab, text='Settings')

        state_card = ttk.Frame(mission_tab, style='Card.TFrame', padding=18)
        state_card.pack(fill='x', pady=(0, 14))
        ttk.Label(
            state_card,
            textvariable=self.status_var,
            style='State.TLabel',
        ).pack(anchor='w')
        ttk.Label(
            state_card,
            textvariable=self.detail_var,
            style='Detail.TLabel',
        ).pack(anchor='w', pady=(5, 0))

        cards = ttk.Frame(mission_tab)
        cards.pack(fill='x', pady=(0, 14))
        self.add_status_card(cards, 'Jetson / ROS2', self.jetson_status_var, 0)
        self.add_status_card(cards, 'Scanner', self.scanner_status_var, 1)
        self.add_status_card(cards, 'Scan Upload', self.upload_status_var, 2)

        actions = ttk.Frame(mission_tab)
        actions.pack(fill='x', pady=(0, 14))
        ttk.Button(
            actions,
            text='Start Mission',
            command=self.start_system,
            style='Primary.TButton',
        ).pack(side='left', padx=(0, 8))
        ttk.Button(
            actions,
            text='Stop Mission',
            command=self.stop_system,
            style='Danger.TButton',
        ).pack(side='left', padx=8)
        ttk.Button(
            actions,
            text='Next Scan Location',
            command=self.scan_finished_button,
            style='Tool.TButton',
        ).pack(side='left', padx=8)
        ttk.Button(
            actions,
            text='Finish Mission',
            command=self.finish_mission,
            style='Tool.TButton',
        ).pack(side='left', padx=8)
        ttk.Button(
            actions,
            text='Open Browser Dashboard',
            command=self.open_dashboard,
            style='Tool.TButton',
        ).pack(side='left', padx=8)

        ttk.Label(
            mission_tab,
            text='Mission Log',
            style='Section.TLabel',
        ).pack(anchor='w', pady=(4, 6))
        self.log_text = tk.Text(
            mission_tab,
            height=18,
            wrap='word',
            bg='#071524',
            fg='#dbeafe',
            insertbackground='white',
            relief='flat',
            padx=12,
            pady=10,
            font=('Consolas', 10),
        )
        self.log_text.pack(fill='both', expand=True)

        settings_top = ttk.Frame(settings_tab)
        settings_top.pack(fill='x', pady=(0, 12))
        ttk.Label(
            settings_top,
            text='Mission Configuration',
            style='Section.TLabel',
        ).pack(side='left')
        ttk.Button(
            settings_top,
            text='Save Config',
            command=self.save_config,
            style='Primary.TButton',
        ).pack(side='right')
        ttk.Button(
            settings_top,
            text='Launch Scanner Software',
            command=self.launch_scanner_software,
            style='Tool.TButton',
        ).pack(side='right', padx=(0, 8))

        form_canvas = tk.Canvas(
            settings_tab,
            bg='#f4f7fb',
            highlightthickness=0,
        )
        form_scroll = ttk.Scrollbar(
            settings_tab,
            orient='vertical',
            command=form_canvas.yview,
        )
        form_canvas.configure(yscrollcommand=form_scroll.set)
        form_canvas.pack(side='left', fill='both', expand=True)
        form_scroll.pack(side='right', fill='y')
        form = ttk.Frame(form_canvas)
        form_window = form_canvas.create_window((0, 0), window=form, anchor='nw')
        form.bind(
            '<Configure>',
            lambda event: form_canvas.configure(
                scrollregion=form_canvas.bbox('all'),
            ),
        )
        form_canvas.bind(
            '<Configure>',
            lambda event: form_canvas.itemconfigure(
                form_window,
                width=event.width,
            ),
        )

        # Grouped, because a flat list of two dozen fields hides the four
        # that actually have to be right. Everything below "Robot" is
        # either set once at install or belongs to the optional scan
        # hand-off, so those sections start collapsed.
        robot = self.add_section(
            form, 'Robot',
            'The four that have to be right before Start Mission works.',
        )
        self.add_entry(robot, 'jetson_host', 'Jetson host/IP', 'e.g. 192.168.50.5')
        self.add_entry(robot, 'jetson_user', 'Jetson SSH user', 'whoami on the Jetson')
        self.add_entry(robot, 'windows_advertise_host', 'This PC, as the Jetson sees it',
                       'ipconfig -> the adapter on Spot\'s Wi-Fi')
        self.add_entry(robot, 'jetson_mode', 'Mode',
                       'mission = the robot walks. test = it records what it would do.')

        area = self.add_section(
            form, 'Mission area',
            'Sent to the Jetson each time you press Start Mission. Blank uses '
            'the Jetson\'s config/site.env.',
        )
        self.add_entry(area, 'exploration_radius_m', 'Exploration radius (m)',
                       'How far from the start pose the robot explores.')
        self.add_entry(area, 'mission_max_excursion_m', 'Max distance from start (m)',
                       'The mission turns for home past this. Blank = radius + '
                       f'{self.EXCURSION_MARGIN_M:g} m when a radius is set.')

        scan = self.add_section(
            form, 'Scan hand-off',
            'The robot parks and waits for you at each vantage. All optional.',
        )
        self.add_check(scan, 'auto_scan_on_waypoint',
                       'Ask for a scan when the robot reaches a vantage')
        self.add_check(scan, 'advance_on_file_export',
                       'Release the robot when a new export appears '
                       '(off = wait for "Next scan location")')
        self.add_check(scan, 'file_scan_on_finish',
                       'Ask for a scan file when Finish Mission is pressed')
        self.add_path_entry(scan, 'scanner_exe', 'Scanner software EXE',
                            'Launched when a scan is asked for. Optional.', file=True)
        self.add_path_entry(scan, 'export_dir', 'Scanner export folder',
                            'Watched for finished scans.')
        self.add_path_entry(scan, 'mission_output_dir', 'Mission output folder',
                            'Where a filed scan is copied.')

        appearance = self.add_section(form, 'Appearance', collapsed=True)
        self.add_path_entry(appearance, 'logo_path', 'Agency logo image', file=True)
        self.add_check(appearance, 'open_browser_on_start',
                       'Open the browser dashboard on startup')

        connection = self.add_section(
            form, 'Connection (advanced)',
            'Set once at install. Leave the command fields blank to use the '
            'defaults the app builds.',
            collapsed=True,
        )
        self.add_entry(connection, 'jetson_workspace', 'Jetson workspace')
        self.add_entry(connection, 'listen_host', 'Listen host')
        self.add_entry(connection, 'listen_port', 'Listen port')
        self.add_entry(connection, 'ssh_command', 'SSH command')
        self.add_check(connection, 'ssh_force_tty',
                       'Force a remote TTY (-tt). Off: this app has no console '
                       'for ssh to drive.')
        self.add_entry(connection, 'remote_start_command', 'Remote start command',
                       'Blank = build and launch run_field.sh', width=80)
        self.add_entry(connection, 'remote_stop_command', 'Remote stop command',
                       'Blank = pkill the launch and the console bridge', width=80)

        transfer = self.add_section(
            form, 'Copy scans to the Jetson (legacy)',
            'Off by default. No scan feeds localization, mapping or planning, '
            'so nothing needs these unless you are debugging the old path.',
            collapsed=True,
        )
        self.add_check(transfer, 'auto_transfer', 'Automatically copy scans to the Jetson')
        self.add_check(transfer, 'transfer_reduced_scan', 'Copy the reduced scan only')
        self.add_path_entry(transfer, 'jetson_scan_dir', 'Jetson scan folder')
        self.add_path_entry(transfer, 'reduced_scan_dir', 'Reduced scan folder')
        self.add_entry(transfer, 'jetson_max_points', 'Reduced scan point cap')
        self.add_entry(transfer, 'stable_age_sec', 'Seconds a file must stop growing')
        self.add_entry(transfer, 'export_command', 'Optional export command',
                       'Only if your scanner has an automation CLI.', width=80)

    def add_status_card(self, parent, title, variable, column):
        card = ttk.Frame(parent, style='Card.TFrame', padding=14)
        card.grid(row=0, column=column, sticky='nsew', padx=(0 if column == 0 else 8, 0))
        parent.columnconfigure(column, weight=1)
        ttk.Label(card, text=title.upper(), style='CardTitle.TLabel').pack(anchor='w')
        ttk.Label(card, textvariable=variable, style='CardValue.TLabel').pack(
            anchor='w',
            pady=(8, 0),
        )

    def add_section(self, parent, title, subtitle='', collapsed=False):
        """A titled group of settings that can be folded away.

        Returns the frame to put the fields in. Sections that are set once
        at install start collapsed, so the tab opens on the handful of
        fields an operator actually revisits.
        """
        block = ttk.Frame(parent)
        block.pack(fill='x', pady=(14, 0))

        header = ttk.Frame(block)
        header.pack(fill='x')
        body = ttk.Frame(block)

        state = {'open': not collapsed}
        toggle = ttk.Label(header, text='', style='SectionTitle.TLabel')
        toggle.pack(anchor='w')

        def render():
            arrow = '\u25be' if state['open'] else '\u25b8'
            toggle.configure(text=f'{arrow}  {title}')
            if state['open']:
                body.pack(fill='x', pady=(6, 0))
            else:
                body.forget()

        def clicked(_event):
            state['open'] = not state['open']
            render()

        toggle.bind('<Button-1>', clicked)
        if subtitle:
            hint = ttk.Label(header, text=subtitle, style='Hint.TLabel')
            hint.pack(anchor='w', pady=(2, 0))
            hint.bind('<Button-1>', clicked)
        render()
        return body

    def add_field_row(self, parent, label, hint):
        """One labelled row, with the explanation under it rather than in it."""
        holder = ttk.Frame(parent)
        holder.pack(fill='x', pady=(6, 0))
        row = ttk.Frame(holder)
        row.pack(fill='x')
        ttk.Label(row, text=label, width=26).pack(side='left')
        if hint:
            ttk.Label(holder, text=hint, style='Hint.TLabel').pack(
                anchor='w', padx=(26 * 7, 0),
            )
        return row

    def add_entry(self, parent, key, label, hint='', width=50):
        row = self.add_field_row(parent, label, hint)
        var = tk.StringVar()
        ttk.Entry(row, textvariable=var, width=width).pack(
            side='left', fill='x', expand=True,
        )
        self.variables[key] = var

    def add_path_entry(self, parent, key, label, hint='', file=False):
        row = self.add_field_row(parent, label, hint)
        var = tk.StringVar()
        ttk.Entry(row, textvariable=var, width=50).pack(
            side='left', fill='x', expand=True,
        )

        # A conditional expression around the lambdas binds the condition,
        # not the call, so `file` has to be captured by the closure itself.
        def browse():
            self.pick_file(var) if file else self.pick_directory(var)

        ttk.Button(row, text='Browse', command=browse).pack(side='left', padx=6)
        self.variables[key] = var

    def add_check(self, parent, key, label):
        var = tk.BooleanVar()
        ttk.Checkbutton(parent, text=label, variable=var).pack(
            anchor='w', pady=3,
        )
        self.variables[key] = var

    def pick_file(self, var):
        value = filedialog.askopenfilename()
        if value:
            var.set(value)

    def pick_directory(self, var):
        value = filedialog.askdirectory()
        if value:
            var.set(value)

    def load_variables(self):
        for key, var in self.variables.items():
            var.set(self.config.get(key, self.DEFAULTS[key]))
        self.update_logo()

    def read_variables(self):
        # Start from what is already loaded, not from an empty dict:
        # settings that have no form field (ssh_force_tty, anything hand
        # edited into the JSON) would otherwise be silently dropped the
        # first time the operator pressed Start Mission.
        data = dict(self.DEFAULTS)
        data.update(self.config)
        for key, var in self.variables.items():
            value = var.get()
            if key == 'listen_port':
                value = int(value)
            elif key == 'jetson_max_points':
                value = int(value)
            elif key == 'stable_age_sec':
                value = float(value)
            data[key] = value
        return data

    def save_config(self):
        try:
            self.config = self.read_variables()
            save_json(self.config_path, self.config)
            self.update_logo()
            self.log(f'Saved config: {self.config_path}')
        except Exception as error:
            messagebox.showerror('Config Error', str(error))

    def start_background_services(self):
        self.save_config()
        host = self.config['listen_host']
        port = int(self.config['listen_port'])
        self.server = BridgeServer((host, port), self)
        self.server_thread = threading.Thread(
            target=self.server.serve_forever,
            daemon=True,
        )
        self.server_thread.start()
        self.watch_thread = threading.Thread(target=self.watch_exports, daemon=True)
        self.watch_thread.start()
        self.status_var.set(f'Listening on http://{host}:{port}')
        self.set_state('Idle', f'Listening on http://{host}:{port}')
        self.log(f'HTTP server listening on {host}:{port}')
        if self.config.get('open_browser_on_start', True):
            webbrowser.open(f'http://127.0.0.1:{port}/')

    def watch_exports(self):
        """Watch the export folder and log when a scan file appears.

        By default this no longer releases the robot: the robot parks in
        SCAN and is advanced to the next station only when the operator
        presses "Next scan location". Set advance_on_file_export to restore
        the old behaviour where a finished export releases the robot on its
        own. The scan file itself stays put; transfer is opt-in and off by
        default.
        """
        while not self.stop_event.is_set():
            try:
                scan = newest_scan(Path(self.config['export_dir']))
                if scan and scan != self.last_seen_scan:
                    if file_is_stable(scan, float(self.config['stable_age_sec'])):
                        self.last_seen_scan = scan
                        if self.config.get('advance_on_file_export', False):
                            self.events.put(
                                ('scan_finished', {'reason': f'new export {scan.name}'})
                            )
                        else:
                            self.events.put((
                                'log',
                                f'New export {scan.name}; robot stays in SCAN '
                                'until the operator presses "Next scan location".',
                            ))
                        if self.config.get('auto_transfer', False):
                            self.transfer_scan(scan)
                time.sleep(2.0)
            except Exception as error:
                self.events.put(('log', f'Watcher error: {error}'))
                time.sleep(5.0)

    def enqueue_scan_request(self, payload):
        self.events.put(('scan_request', payload))

    def enqueue_waypoint_arrival(self, payload):
        self.events.put(('waypoint_arrived', payload))

    def enqueue_jetson_ready(self, payload):
        self.events.put(('jetson_ready', payload))

    def enqueue_process_status(self, payload):
        self.events.put(('process_status', payload))

    def enqueue_ui_start(self):
        self.events.put(('ui_start', {}))

    def enqueue_ui_stop(self):
        self.events.put(('ui_stop', {}))

    def process_events(self):
        while True:
            try:
                event, payload = self.events.get_nowait()
            except queue.Empty:
                break
            if event == 'log':
                self.log(payload)
            elif event == 'scan_request':
                self.handle_scan_request(payload)
            elif event == 'waypoint_arrived':
                self.handle_waypoint_arrival(payload)
            elif event == 'jetson_ready':
                self.handle_jetson_ready(payload)
            elif event == 'process_status':
                self.handle_process_status(payload)
            elif event == 'scan_finished':
                self.handle_scan_finished(payload)
            elif event == 'ui_start':
                self.start_system()
            elif event == 'ui_stop':
                self.stop_system()
            elif event == 'ui_finish':
                self.finish_mission()
        self.root.after(250, self.process_events)

    def handle_jetson_ready(self, payload):
        self.jetson_ready = True
        self.jetson_status_var.set('ROS2 online')
        self.set_state('Jetson Ready', 'ROS is running; requesting reference scan')
        self.log(f'Jetson ready: {json.dumps(payload)}')

    def handle_process_status(self, payload):
        state = payload.get('state', 'Status')
        detail = payload.get('detail') or payload.get('reason') or ''
        self.set_state(state, detail)
        self.log(f'Process status: {json.dumps(payload)}')

    def handle_waypoint_arrival(self, payload):
        self.set_state('Waypoint Arrived', 'Robot reached a scan viewpoint')
        self.log(f'Jetson waypoint arrival: {json.dumps(payload)}')
        if self.config.get('auto_scan_on_waypoint', True):
            request = payload.copy()
            request.setdefault('scan_type', 'waypoint_rescan')
            self.handle_scan_request(request)

    def handle_scan_request(self, payload):
        self.pending_scan = True
        self.scan_state = 'scanning'
        self.last_scan_request = payload
        reason = payload.get('reason') or payload.get('scan_type') or 'scan requested'
        self.scanner_status_var.set('Scan requested')
        self.set_state('Scanning', reason)
        self.log(f'Scan requested: {reason}')
        self.request_scan()

    def handle_scan_finished(self, payload):
        """Release the robot, which is standing still waiting for this."""
        if self.scan_state != 'scanning':
            return
        self.scans_completed += 1
        self.scan_state = 'idle'
        self.pending_scan = False
        reason = payload.get('reason', 'scan finished')
        self.scanner_status_var.set(f'{self.scans_completed} scan(s) complete')
        self.set_state('Scan Complete', reason)
        self.log(f'Scan complete ({self.scans_completed}): {reason}')

    def scan_finished_button(self):
        self.handle_scan_finished(
            {'reason': 'operator released the robot to the next scan location'}
        )

    def request_scan(self):
        self.launch_scanner_software()
        command = self.config.get('export_command', '').strip()
        if not command:
            self.log(
                'No export command configured. Start/export the scan in '
                'your scanner software; this app will transfer the file it exports.'
            )
            return

        values = self.config.copy()
        values['timestamp'] = time.strftime('%Y%m%d_%H%M%S')
        try:
            expanded = command.format(**values)
            subprocess.Popen(expanded, shell=True)
            self.log(f'Ran export command: {expanded}')
        except Exception as error:
            self.log(f'Export command failed: {error}')

    def start_system(self):
        try:
            self.save_config()
            if not self.ssh_ready():
                return
            try:
                self.mission_area_env()
            except ValueError as error:
                self.set_state('Cannot Start', str(error))
                self.log(f'Start aborted: {error}')
                messagebox.showerror('Start Error', str(error))
                return
            self.jetson_ready = False
            self.jetson_status_var.set('Starting over SSH')
            self.set_state('Starting Jetson', 'Building and launching ROS over SSH')
            thread = threading.Thread(target=self.run_jetson_start, daemon=True)
            thread.start()
        except Exception as error:
            messagebox.showerror('Start Error', str(error))

    def stop_system(self):
        try:
            self.set_state('Stopping', 'Stopping ROS on the Jetson')
            thread = threading.Thread(target=self.run_jetson_stop, daemon=True)
            thread.start()
        except Exception as error:
            messagebox.showerror('Stop Error', str(error))

    def ssh_ready(self):
        """Stop before ssh turns a blank field into a confusing failure.

        With either field empty the target becomes ``@`` or ``user@``,
        and ssh reports a hostname error that reads nothing like "you
        never filled in the Settings tab".
        """
        missing = [
            label
            for key, label in (
                ('jetson_host', 'Jetson host/IP'),
                ('jetson_user', 'Jetson SSH user'),
            )
            if not str(self.config.get(key, '')).strip()
        ]
        if not missing:
            return True
        detail = ' and '.join(missing) + ' is not set (Settings tab)'
        self.jetson_status_var.set('Not configured')
        self.set_state('Cannot Start', detail)
        self.log(f'Start aborted: {detail}')
        messagebox.showerror('Start Error', detail)
        return False

    def run_jetson_start(self):
        # A second mission in the same session would otherwise start already
        # flagged as finished, and the Jetson would close it immediately.
        self.mission_finished = False
        self.uploaded_e57 = None
        command = self.remote_start_command()
        self.events.put(('log', f'Starting Jetson with: {command}'))
        try:
            self.jetson_process = subprocess.Popen(
                command,
                shell=True,
                stdin=subprocess.DEVNULL,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                bufsize=1,
            )
            assert self.jetson_process.stdout is not None
            for line in self.jetson_process.stdout:
                self.events.put(('log', 'JETSON: ' + line.rstrip()))
                if self.stop_event.is_set():
                    break
            code = self.jetson_process.wait()
            self.events.put(('log', f'Jetson start command exited: {code}'))
            if code == 255:
                # Naming the Windows account matters more than it looks.
                # An elevated prompt can be a different account with a
                # different C:\Users profile, so a key that works when
                # you test it by hand is simply absent here.
                # Two different accounts are involved and the old wording
                # named only the Windows one, which read as if the app were
                # logging into the Jetson as the wrong user.
                self.events.put((
                    'log',
                    'Exit 255: ssh could not log in to '
                    f'{self.ssh_target()} (the Jetson never ran anything). '
                    "ssh's own reason is the JETSON: line just above. "
                    'Usual causes: the Jetson is not up yet or this PC is not '
                    'on Spot\'s Wi-Fi ("timed out"), or the key is not accepted '
                    '("Permission denied"). The key is read from '
                    f'{Path.home() / ".ssh"}, which belongs to the Windows '
                    f'account "{getpass.getuser()}" running this app - not the '
                    'Jetson user. To see the full error, run in PowerShell: '
                    f'ssh {self.ssh_target()} "echo ok"',
                ))
        except Exception as error:
            self.events.put(('log', f'Jetson start failed: {error}'))

    def run_jetson_stop(self):
        if self.jetson_process and self.jetson_process.poll() is None:
            self.jetson_process.terminate()

        stop_command = self.remote_stop_command()
        self.events.put(('log', f'Stopping Jetson with: {stop_command}'))
        self.run_command(stop_command)
        self.events.put((
            'process_status',
            {'state': 'Stopped', 'detail': 'ROS stopped on the Jetson'},
        ))
        self.events.put(('log', 'Stop complete'))

    EXCURSION_MARGIN_M = 5.0

    def mission_area_env(self):
        """Mission-area overrides as `NAME=value ` pairs for the start command.

        Keeps the two limits consistent. The excursion limit ends the mission
        when the robot gets that far from the start, so if it were below the
        exploration radius the mission would stop before ever reaching the
        edge of the area it was told to cover.
        """
        def number(key, label):
            raw = str(self.config.get(key, '')).strip()
            if not raw:
                return None
            try:
                value = float(raw)
            except ValueError:
                raise ValueError(f'{label} must be a number of metres, not "{raw}"')
            if value <= 0.0:
                raise ValueError(f'{label} must be greater than zero')
            return value

        radius = number('exploration_radius_m', 'Exploration radius')
        excursion = number('mission_max_excursion_m', 'Max distance from start')
        if radius is not None and excursion is None:
            excursion = radius + self.EXCURSION_MARGIN_M
        elif radius is not None and excursion < radius:
            raise ValueError(
                f'Max distance from start ({excursion:g} m) is less than the '
                f'exploration radius ({radius:g} m); the mission would end '
                'before it reached the edge of the area'
            )

        # str(float()) always keeps a decimal point. ROS launch reads "15" as
        # an integer, and the planner and mission manager refuse to start when
        # a float parameter arrives as one.
        env = ''
        if radius is not None:
            env += f'EXPLORATION_RADIUS_M={float(radius)} '
        if excursion is not None:
            env += f'MISSION_MAX_EXCURSION_M={float(excursion)} '
        return env

    def remote_start_command(self):
        configured = self.config.get('remote_start_command', '').strip()
        if configured:
            return configured.format(**self.command_values())

        values = self.command_values()
        # PYTHONUNBUFFERED and stdbuf are what keep the Mission Log live.
        # colcon and ros2 launch see a pipe, not a terminal, and default
        # to block buffering: without these two the first output arrives
        # a kilobyte late and the start looks dead.
        remote = (
            f'cd {values["jetson_workspace"]} && '
            'export PYTHONUNBUFFERED=1; '
            'set +u; source /opt/ros/jazzy/setup.bash; set -u; '
            'stdbuf -oL -eL colcon build --symlink-install '
            '--packages-select defect_detection && '
            f'OPERATOR_CONSOLE_BRIDGE=true '
            f'OPERATOR_CONSOLE_URL={values["windows_url"]} '
            f'OPERATOR_CONSOLE_REFERENCE_SCAN_ON_START=true '
            f'{self.mission_area_env()}'
            f'stdbuf -oL -eL ./scripts/run_field.sh {values["jetson_mode"]}'
        )
        return self.ssh_command(
            remote, interactive=bool(self.config.get('ssh_force_tty', False))
        )

    def remote_stop_command(self):
        configured = self.config.get('remote_stop_command', '').strip()
        if configured:
            return configured.format(**self.command_values())
        # SIGINT, not the default SIGTERM. rclpy installs a handler for
        # SIGINT only, so SIGTERM kills the process without running
        # destroy_node - and LeaseKeepAlive(return_at_exit=True) then never
        # gives Spot's lease back. The next run fails to acquire it and the
        # error blames the tablet, which is not holding it at all. Give the
        # launch three seconds to unwind, then insist.
        launch = 'ros2 launch defect_detection defect_detection.launch.xml'
        remote = (
            f"pkill -INT -f '{launch}' || true; "
            "for i in 1 2 3 4 5 6; do "
            f"pgrep -f '{launch}' >/dev/null || break; sleep 0.5; done; "
            f"pkill -f '{launch}' || true; "
            "pkill -INT -f 'operator_console_bridge' || true; "
            # A Jetson started before the rename still runs the old node.
            "pkill -INT -f 'trimble_windows_bridge' || true"
        )
        return self.ssh_command(remote)

    def command_values(self):
        values = self.config.copy()
        values['windows_url'] = windows_http_url(self.config)
        return values

    def ssh_target(self):
        return f'{self.config["jetson_user"]}@{self.config["jetson_host"]}'

    def ssh_command(self, remote_command, interactive=False):
        """Build an ssh invocation that can never hang invisibly.

        This app is launched by pythonw, which has no console. Any ssh
        prompt - a password, a passphrase, an unknown host key - is
        written to a terminal that does not exist, so the process waits
        forever and the operator sees a Start Mission button that did
        nothing at all. BatchMode turns every one of those prompts into
        an error message that lands in the Mission Log instead.

        ``interactive`` forces a remote pseudo-terminal. It is off by
        default: -tt makes the *local* ssh client drive the console, and
        under pythonw there is no console to drive. Remote block
        buffering, the reason -tt was tempting, is fixed on the remote
        side instead - see remote_start_command.
        """
        flags = ' -tt' if interactive else ''
        options = (
            ' -o BatchMode=yes'
            ' -o ConnectTimeout=10'
            ' -o ServerAliveInterval=15'
        )
        return (
            f'{self.config["ssh_command"]}{flags}{options} {self.ssh_target()} '
            f'"{remote_command}"'
        )

    def run_command(self, command):
        try:
            completed = subprocess.run(
                command,
                shell=True,
                check=False,
                stdin=subprocess.DEVNULL,
                capture_output=True,
                text=True,
            )
            if completed.stdout:
                self.events.put(('log', completed.stdout.rstrip()))
            if completed.stderr:
                self.events.put(('log', completed.stderr.rstrip()))
            return completed.returncode
        except Exception as error:
            self.events.put(('log', f'Command failed: {error}'))
            return 1

    def launch_scanner_software(self):
        exe = self.config.get('scanner_exe', '').strip()
        if not exe:
            self.scanner_status_var.set('Scanner software path not set')
            self.log('Scanner software EXE is not configured')
            return
        try:
            subprocess.Popen([exe], shell=False)
            self.scanner_status_var.set('Scanner software launched')
            self.log(f'Launched scanner software: {exe}')
        except Exception as error:
            self.scanner_status_var.set('Launch failed')
            self.log(f'Could not launch scanner software: {error}')

    def open_dashboard(self):
        port = int(self.config.get('listen_port', 8765))
        webbrowser.open(f'http://127.0.0.1:{port}/')

    def transfer_latest_scan(self):
        scan = newest_scan(Path(self.config['export_dir']))
        if scan is None:
            self.log('No scan file found to transfer')
            return
        self.transfer_scan(scan)

    def transfer_scan(self, scan):
        self.scanner_status_var.set('Scan file found')
        self.set_state('Preparing Upload', f'Preparing {scan.name} for Jetson')
        transfer_source = scan
        if self.config.get('transfer_reduced_scan', True):
            transfer_source = self.create_reduced_scan(scan)
            if transfer_source is None:
                self.upload_status_var.set('Upload skipped')
                return

        self.set_state('Uploading Scan', f'Copying {transfer_source.name} to Jetson')
        destination_dir = Path(self.config['jetson_scan_dir'])
        destination_dir.mkdir(parents=True, exist_ok=True)
        destination = destination_dir / transfer_source.name
        shutil.copy2(transfer_source, destination)
        self.last_transferred = scan
        self.pending_scan = False
        self.set_state('Scan Uploaded', f'{transfer_source.name} is ready on Jetson')
        self.scanner_status_var.set('Scan exported')
        self.upload_status_var.set('Uploaded to Jetson')
        self.log(f'Transferred {transfer_source.name} -> {destination}')

    def create_reduced_scan(self, scan):
        suffix = scan.suffix.lower()
        if suffix not in {'.las', '.laz'}:
            self.log(
                f'Skipping Jetson transfer for {scan.name}: '
                'only LAS/LAZ can be reduced for ROS ingestion'
            )
            return None

        try:
            import laspy
        except ImportError:
            self.log(
                'laspy is not installed on Windows; copying full LAS/LAZ. '
                'Install with: python -m pip install laspy lazrs'
            )
            return scan

        max_points = int(self.config.get('jetson_max_points', 500000))
        if max_points <= 0:
            return scan

        reduced_dir = Path(self.config['reduced_scan_dir'])
        reduced_dir.mkdir(parents=True, exist_ok=True)
        reduced_path = reduced_dir / f'{scan.stem}_jetson{scan.suffix}'

        try:
            las = laspy.read(scan)
            point_count = len(las.points)
            if point_count <= max_points:
                shutil.copy2(scan, reduced_path)
                self.log(
                    f'Prepared full-size Jetson scan {reduced_path.name} '
                    f'({point_count} points)'
                )
                return reduced_path

            stride = max(1, int(point_count / max_points))
            reduced = laspy.LasData(las.header)
            reduced.points = las.points[::stride].copy()
            reduced.write(reduced_path)
            self.log(
                f'Reduced {scan.name}: {point_count} -> '
                f'{len(reduced.points)} points for Jetson'
            )
            return reduced_path
        except Exception as error:
            self.log(f'Could not reduce {scan.name}: {error}')
            return None

    def finish_mission(self):
        """Send the robot home and end the mission.

        This goes to the Jetson over SSH - the same link Start and Stop use -
        rather than waiting for the Jetson to poll this app over HTTP. That
        poll depends on Windows Firewall and on the address DHCP handed out,
        and when it silently failed the button did nothing at all while the
        robot kept exploring. The HTTP flag is still set, so both paths ask
        for the same thing and whichever arrives first wins.
        """
        if self.config.get('file_scan_on_finish', False):
            self.file_mission_scan()

        self.mission_finished = True
        if not self.ssh_ready():
            return
        self.set_state('Returning Home', 'Asking the robot to walk back to its start pose')
        self.log('Finish Mission: asking the robot to return home')
        threading.Thread(target=self.run_return_home, daemon=True).start()

    def run_return_home(self):
        workspace = self.config.get('jetson_workspace', '~/ros2_ws')
        command = self.ssh_command(
            f'cd {workspace} && ./scripts/mission_command.sh return_home'
        )
        self.events.put(('log', f'Sending return home with: {command}'))
        code = self.run_command(command)
        if code == 0:
            self.events.put((
                'process_status',
                {'state': 'Returning Home',
                 'detail': 'Robot is walking back to its start pose'},
            ))
        else:
            self.events.put((
                'log',
                f'Return home request failed (exit {code}). Stop Mission still '
                'works if you need the robot to stop where it is.',
            ))

    def file_mission_scan(self):
        """Optionally copy a scan file next to the mission outputs."""
        path = filedialog.askopenfilename(
            title='Select the mission scan exported from the scanner',
            filetypes=[('E57 point cloud', '*.e57'), ('All files', '*.*')],
        )
        if not path:
            return

        source = Path(path)
        target_dir = Path(self.config['mission_output_dir']).expanduser()
        try:
            target_dir.mkdir(parents=True, exist_ok=True)
            target = target_dir / (
                f'{time.strftime("%Y%m%d_%H%M%S")}_{source.name}'
            )
            shutil.copy2(source, target)
        except OSError as error:
            messagebox.showerror('Filing Error', str(error))
            self.log(f'Could not file {source.name}: {error}')
            return

        self.uploaded_e57 = str(target)
        self.upload_status_var.set(f'Filed {target.name}')
        self.log(f'Scan filed at {target}')

    def status_payload(self):
        return {
            'ok': True,
            'pending_scan': self.pending_scan,
            'scan_state': self.scan_state,
            'scans_completed': self.scans_completed,
            'uploaded_e57': self.uploaded_e57,
            'mission_finished': self.mission_finished,
            'last_transferred': (
                str(self.last_transferred) if self.last_transferred else None
            ),
            'last_scan_request': self.last_scan_request,
            'process_state': self.process_state,
            'process_detail': self.process_detail,
            'recent_events': self.recent_events[-80:],
            'bridge_url': windows_http_url(self.config),
        }

    def set_state(self, state, detail=''):
        self.process_state = state
        self.process_detail = detail
        self.status_var.set(f'State: {state}')
        self.detail_var.set(detail)

        state_lower = state.lower()
        if any(token in state_lower for token in ('starting', 'jetson', 'navigating', 'waypoint')):
            self.jetson_status_var.set(state)
        if 'scan' in state_lower:
            self.scanner_status_var.set(state)
        if any(token in state_lower for token in ('upload', 'preparing')):
            self.upload_status_var.set(state)

        if state_lower == 'idle':
            self.jetson_status_var.set('Not started')
            self.scanner_status_var.set('Not verified')
            self.upload_status_var.set('No active upload')

    LOGO_FORMATS = ('.png', '.gif', '.ppm', '.pgm')

    def load_logo(self, logo_path):
        """Read a logo, or say plainly why the file cannot be used.

        Tk reads PNG/GIF/PPM/PGM and nothing else without Pillow, so a JPEG
        fails with "couldn't recognize data in image file" - which reads
        like a corrupt download rather than an unsupported format.
        """
        if logo_path.suffix.lower() not in self.LOGO_FORMATS:
            try:
                from PIL import Image, ImageTk
            except ImportError:
                raise ValueError(
                    f'{logo_path.suffix or "that format"} is not supported. '
                    'Save the logo as PNG, or install Pillow '
                    '(py -m pip install pillow) to use JPEG.'
                ) from None
            return ImageTk.PhotoImage(Image.open(logo_path))
        return tk.PhotoImage(file=str(logo_path))

    def update_logo(self):
        if self.logo_label is None:
            return
        logo_path = Path(str(self.variables.get('logo_path', tk.StringVar()).get()))
        if logo_path.is_file():
            try:
                self.logo_image = self.load_logo(logo_path)
                max_width = 220
                max_height = 88
                x_subsample = max(1, int(self.logo_image.width() / max_width))
                y_subsample = max(1, int(self.logo_image.height() / max_height))
                sample = max(x_subsample, y_subsample)
                if sample > 1:
                    self.logo_image = self.logo_image.subsample(sample, sample)
                self.logo_label.configure(image=self.logo_image, text='')
                return
            except Exception as error:
                self.log(f'Could not load logo image: {error}')

        self.logo_image = None
        self.logo_label.configure(
            image='',
            text='TxDOT\nInspection',
            foreground='white',
            font=('Segoe UI', 13, 'bold'),
            justify='center',
        )

    def log(self, message):
        timestamp = time.strftime('%H:%M:%S')
        line = f'[{timestamp}] {message}\n'
        self.recent_events.append(f'[{timestamp}] {message}')
        self.recent_events = self.recent_events[-120:]
        if self.log_text is None:
            print(line, end='')
            return
        self.log_text.insert('end', line)
        self.log_text.see('end')

    def close(self):
        self.stop_event.set()
        if self.server:
            self.server.shutdown()
        self.root.destroy()

    def run(self):
        self.root.mainloop()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        '--config',
        default=str(Path.home() / '.robot_console.json'),
    )
    args = parser.parse_args()
    app = RobotConsoleApp(args.config)
    app.run()


if __name__ == '__main__':
    main()
