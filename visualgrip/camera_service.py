#!/usr/bin/env python3
"""Loopback-only transport to the native Mech-Eye SDK. No robot or parameter writes."""
import ipaddress
import json
from pathlib import Path
import socket
import struct
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent

def error_packet(message):
    meta = json.dumps(dict(connected=False, model='', serial='', firmware='', error=message,
        image_width=0, image_height=0, cloud_width=0, cloud_height=0)).encode()
    return struct.pack('<4I', 0x31434756, len(meta), 0, 0) + meta

with socket.socket() as server:
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind(('127.0.0.1', 18762))
    server.listen(4)
    print('CAMERA_SERVICE_READY=127.0.0.1:18762', flush=True)
    while True:
        connection, _ = server.accept()
        with connection:
            connection.settimeout(190)
            try:
                request = bytearray()
                while not request.endswith(b'\n'):
                    part = connection.recv(1)
                    if not part or len(request) >= 128:
                        raise ValueError('Invalid request')
                    request.extend(part)
                if request == b'ping\n':
                    connection.sendall(b'VISUALGRIP_CAMERA_1\n')
                    continue
                operation, ip = request.decode('ascii').strip().split(' ')
                if operation not in ('connect', 'capture'):
                    raise ValueError('Unsupported read-only camera operation')
                ipaddress.IPv4Address(ip)
                with tempfile.TemporaryDirectory(prefix='visualgrip-camera-') as directory:
                    result = Path(directory) / 'result.bin'
                    subprocess.run([str(HERE/'build/camera_native'), ip, operation, str(result)],
                                   check=True, timeout=170)
                    with result.open('rb') as stream:
                        while chunk := stream.read(1024*1024):
                            connection.sendall(chunk)
            except Exception as exc:
                try:
                    connection.sendall(error_packet(str(exc)))
                except OSError:
                    pass
