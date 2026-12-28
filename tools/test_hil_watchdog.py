"""Local fault injection. Pass the path to kestrel_headless. Requires pymavlink."""
import json
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import time

from pymavlink.dialects.v20 import common as mav


def check(executable):
    root = Path(__file__).resolve().parents[1]
    config = json.loads((root / 'config/px4_box60.json').read_text())
    with tempfile.TemporaryDirectory() as folder, socket.socket() as probe:
        probe.bind(('127.0.0.1', 0))
        addr = probe.getsockname()
        probe.close()
        vehicle = config['vehicles'][0]
        vehicle['hil_tcp']['bind'] = f'127.0.0.1:{addr[1]}'
        vehicle['udp_bind'] = '127.0.0.1:0'
        config['log_csv'] = str(Path(folder) / 'flight.csv')
        path = Path(folder) / 'test.json'
        path.write_text(json.dumps(config))
        args = [executable, '--config', str(path), '--duration', '8', '--realtime']
        proc = subprocess.Popen(args, cwd=root, stderr=subprocess.PIPE, text=True)
        try:
            for _ in range(100):
                try:
                    peer = socket.create_connection(addr, timeout=3)
                    break
                except ConnectionRefusedError:
                    if proc.poll() is not None:
                        raise RuntimeError(proc.stderr.read())
                    time.sleep(.04)
            else:
                raise TimeoutError('HIL port did not open')
            with peer:
                peer.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                codec = mav.MAVLink(None)
                while True:
                    packet = peer.recv(4096)
                    if not packet:
                        raise EOFError('no HIL sensor')
                    sensors = [m for m in codec.parse_buffer(packet) or []
                               if m.get_type() == 'HIL_SENSOR']
                    if sensors and sensors[-1].time_usec >= 1000000:
                        break
                t = sensors[-1].time_usec
                frame = codec.hil_actuator_controls_encode(t, [0.] * 16, 128, 0).pack(codec)
                peer.sendall(frame[:5])
                peer.sendall(frame[5:] + frame)
                # Keep the connection open but never answer another sensor.
                _, log = proc.communicate(timeout=10)
                print(log)
                if proc.returncode == 0 or 'stopped after 8 missing HIL replies' not in log or 'rejected: 1,' not in log:
                    raise AssertionError('watchdog did not reject duplicate and stop')
        finally:
            if proc.poll() is None:
                proc.kill()
                proc.wait()


if __name__ == '__main__':
    check(str(Path(sys.argv[1]).resolve()))
