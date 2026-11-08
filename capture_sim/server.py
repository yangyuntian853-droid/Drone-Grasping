"""Loopback-only UI. Each request advances a bounded amount of simulation time."""
import csv
import io
import json
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path
from .config import Config
from .simulation import Simulation


def serve(port=8765, open_browser=False, config=None):
    sim = Simulation(config)
    web = Path(__file__).parent / 'web'
    html = (web / 'index.html').read_bytes()
    assets = {'/assets/' + name: (web / name).read_bytes() for name in (
        'scene3d.js', 'vendor/three.module.js', 'vendor/three.core.js',
        'vendor/OrbitControls.js',
    )}

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def send(self, data, content_type='application/json', status=200):
            if not isinstance(data, bytes):
                data = json.dumps(data, allow_nan=False).encode()
            self.send_response(status)
            self.send_header('Content-Type', content_type)
            self.send_header('Cache-Control', 'no-store')
            self.send_header('X-Content-Type-Options', 'nosniff')
            self.send_header('Content-Length', str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            route = self.path.split('?')[0]
            if route == '/': self.send(html, 'text/html; charset=utf-8')
            elif route in assets: self.send(assets[route], 'text/javascript; charset=utf-8')
            elif route == '/api/state': self.send(sim.snapshot())
            elif route == '/api/camera': self.send(sim.camera.jpeg(), 'image/jpeg')
            elif route == '/api/vacuum':
                state = sim.snapshot()
                self.send({'command': state.get('vacuum_command', {'enabled': False, 'mode': 'simulation', 'hardware_connected': False}), 'pressure_kpa': state.get('pressure_kpa'), 'phase': sim.phase})
            elif route == '/api/summary': self.send(sim.summary())
            elif route == '/api/log.csv':
                output = io.StringIO()
                if sim.records:
                    writer = csv.DictWriter(output, fieldnames=sim.records[0].keys())
                    writer.writeheader(); writer.writerows(sim.records)
                self.send(output.getvalue().encode('utf-8-sig'), 'text/csv; charset=utf-8')
            else: self.send({'error': 'Not found'}, status=404)

        def do_POST(self):
            nonlocal sim
            # Prevent another website from sending state-changing cross-origin requests.
            origin = self.headers.get('Origin')
            if origin and origin not in {f'http://127.0.0.1:{port}', f'http://localhost:{port}'}:
                self.send({'error': 'Origin rejected'}, status=403); return
            try:
                length = int(self.headers.get('Content-Length', '0'))
                if not 0 <= length <= 8192: raise ValueError('Request too large')
                body = json.loads(self.rfile.read(length) or b'{}')
                if not isinstance(body, dict): raise ValueError('Expected JSON object')
                if self.path == '/api/reset':
                    sim = Simulation(Config(**body)); self.send(sim.snapshot())
                elif self.path == '/api/step':
                    self.send(sim.advance(1/30))
                else: self.send({'error': 'Not found'}, status=404)
            except (ValueError, TypeError) as exc:
                self.send({'error': str(exc)}, status=400)

    server = HTTPServer(('127.0.0.1', port), Handler)
    print(f'Capture Lab: http://127.0.0.1:{port}', flush=True)
    if open_browser:
        import threading
        import webbrowser
        threading.Thread(target=webbrowser.open, args=(f'http://127.0.0.1:{port}',), daemon=True).start()
    try: server.serve_forever()
    except KeyboardInterrupt: pass
    finally: server.server_close()
