"""Preflight for the local W2 HX5 Rev3. Only PING is sent on the bus."""
import fcntl
from pathlib import Path
import time

# Direct addresses on the follower bus (the two hands each have one bridge).
MODELS = {
    110: 260, 140: 261,
    1: 4150, 2: 4150, 3: 4030, 4: 4030, 5: 4030, 6: 4030, 7: 2000,
    31: 4150, 32: 4150, 33: 4030, 34: 4030, 35: 4030, 36: 4030, 37: 2000,
    81: 4130, 61: 1150, 62: 1050, 101: 4020, 103: 4020, 105: 4020,
}


def check_ports(port_name):
    by_id = Path('/dev/serial/by-id')
    devices = {
        port_name: 'usb-FTDI_USB__-__Serial_Converter_FOLLOWER-if00-port0',
        '/dev/ttyUSB0': 'usb-ROBOTIS_ORIN_BD_V0.2-if00-port0',
        '/dev/ttyUSB1': 'usb-ROBOTIS_ORIN_BD_V0.2-if01-port0',
    }
    if len(devices) != 3:
        raise RuntimeError('Follower, base and sensor must use separate ports')
    ports = set()
    for device, identity in devices.items():
        path = Path(device).resolve(strict=True)
        if path != (by_id / identity).resolve(strict=True) or path in ports:
            raise RuntimeError(f'Unexpected W2 HX5 serial mapping: {device} -> {path}')
        ports.add(path)
        latency = Path('/sys/bus/usb-serial/devices') / path.name / 'latency_timer'
        if latency.read_text().strip() != '1':
            raise RuntimeError(f'Check ROBOTIS 1 ms latency rule for {path}')
    for fd in Path('/proc').glob('[0-9]*/fd/*'):
        try:
            target = fd.readlink()
        except FileNotFoundError:
            continue
        if target in ports:
            raise RuntimeError(f'{target} in use by PID {fd.parts[2]}, refusing second bringup')


def check_responses(ping):
    for cycle in range(3):
        failed = []
        for dxl_id, expected in MODELS.items():
            time.sleep(0.008)
            model, result, error = ping(dxl_id)
            if result or error or model != expected:
                failed.append(f'ID {dxl_id}: model={model}/{expected}, comm={result}, error={error}')
        if failed:
            if len(failed) == 2 and failed[0].startswith('ID 110:') and failed[1].startswith('ID 140:'):
                failed.append('Both HX5 bridges failed while all 20 body devices responded')
            raise RuntimeError(f'W2 HX5 PING round {cycle+1} failed: ' + ', '.join(failed))
        time.sleep(0.02)


def preflight(port_name):
    # The launch context retains this lock through shutdown.
    lock = open('/run/w2_hx5_follower.lock', 'a', encoding='ascii')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        check_ports(port_name)
        from dynamixel_sdk import PacketHandler, PortHandler
        port = PortHandler(port_name)
        if not port.setBaudRate(4000000):
            raise RuntimeError(f'Cannot open {port_name} at 4 Mbps')
        try:
            time.sleep(0.1)
            handler = PacketHandler(2.0)
            check_responses(lambda dxl_id: handler.ping(port, dxl_id))
        finally:
            port.closePort()
    except Exception:
        lock.close()
        raise
    print('W2 HX5 preflight passed: 22 direct IDs x 3 PING rounds', flush=True)
    return lock
