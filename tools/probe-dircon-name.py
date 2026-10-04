#!/usr/bin/env python3
"""Temporarily advertise the existing cycling endpoint under another name."""

import argparse
import socket
import time
import uuid

from zeroconf import IPVersion, ServiceInfo, Zeroconf


def receive(sock, length):
    result = b""
    while len(result) < length:
        data = sock.recv(length - len(result))
        if not data:
            raise RuntimeError("DirCon connection closed during discovery")
        result += data
    return result


def verify_cycling_endpoint(address, port):
    with socket.create_connection((address, port), timeout=3) as sock:
        sock.sendall(bytes([1, 1, 0, 0, 0, 0]))  # Discover services only.
        header = receive(sock, 6)
        size = int.from_bytes(header[4:6], "big")
        if header[:4] != bytes([1, 1, 0, 0]) or size > 512 or size % 16:
            raise RuntimeError("Unexpected DirCon discovery response")
        data = receive(sock, size)
        services = {str(uuid.UUID(bytes=data[i:i + 16])) for i in range(0, size, 16)}
        if not {"00001818-0000-1000-8000-00805f9b34fb",
                "00001816-0000-1000-8000-00805f9b34fb"} <= services:
            raise RuntimeError("Endpoint does not expose cycling power and crank cadence")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", required=True, help="ESP32 IPv4 address")
    parser.add_argument("--source-name", default="Wahoo KICKR 0000")
    parser.add_argument("--name", default="Wahoo KICKR Test")
    parser.add_argument("--republish", action="store_true", help="Republish the exact existing name and TXT records")
    parser.add_argument("--duration", type=int, default=120, help="Seconds to advertise")
    args = parser.parse_args()
    if args.duration <= 0 or not 1 <= len(args.name.encode()) <= 63:
        parser.error("Use a positive duration and a name of 1–63 UTF-8 bytes")
    if not args.republish and args.name == args.source_name:
        parser.error("Probe name must differ from the existing instance name")
    service_type = "_wahoo-fitness-tnp._tcp.local."
    zc = Zeroconf(ip_version=IPVersion.V4Only)
    registered = False
    try:
        source = zc.get_service_info(service_type, args.source_name + "." + service_type, timeout=5000)
        if source is None or args.device not in source.parsed_addresses():
            raise RuntimeError("Cycling advertisement not found at the requested device")
        verify_cycling_endpoint(args.device, source.port)
        probe_name = args.source_name if args.republish else args.name
        probe = ServiceInfo(service_type, probe_name + "." + service_type,
                            addresses=[socket.inet_aton(args.device)], port=source.port,
                            properties=source.properties, server=source.server)
        # Wahoo's service type exceeds the DNS-SD 15-byte service-name limit.
        zc.register_service(probe, cooperating_responders=True, strict=False)
        registered = True
        print(f"Temporary name: {probe_name}; endpoint: {args.device}:{source.port}", flush=True)
        print("Open Zwift cycling Power Source and Cadence search. No control commands are sent.", flush=True)
        time.sleep(args.duration)
    except KeyboardInterrupt:
        pass
    finally:
        if registered:
            zc.unregister_service(probe)
            print("Temporary advertisement removed.", flush=True)
        zc.close()


if __name__ == "__main__":
    main()
