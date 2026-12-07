#!/usr/bin/env python3
"""Reset only one verified candleLight USB adapter, then restore 1 Mbps CAN.

No CAN application socket is opened and no robot command is sent.
"""
import argparse
import fcntl
import os
from pathlib import Path
import subprocess
import time

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('interface', choices=['can0', 'can1'])
args = parser.parse_args()
if os.geteuid() != 0:
    parser.error('Run with sudo python3; administrator access is required for USB recovery')

net = Path('/sys/class/net') / args.interface
if not (net / 'type').exists() or (net / 'type').read_text().strip() != '280':
    parser.error('The selected interface is not an existing CAN interface')
device = (net / 'device').resolve().parent
if ((device / 'idVendor').read_text().strip(),
        (device / 'idProduct').read_text().strip()) != ('1d50', '606f'):
    parser.error('Refusing to reset a device other than the expected candleLight adapter')
serial = (device / 'serial').read_text().strip()
known = {'004600264648570220393831', '003100224648570A20303731'}
if serial not in known:
    parser.error('Refusing to reset an unrecognized adapter serial')
bus = int((device / 'busnum').read_text())
number = int((device / 'devnum').read_text())
usb_node = Path(f'/dev/bus/usb/{bus:03d}/{number:03d}')
print(f'Recovering only {args.interface}: USB {device.name}, candleLight serial {serial}', flush=True)
subprocess.run(['ip', 'link', 'set', 'dev', args.interface, 'down'], check=False)
fd = os.open(usb_node, os.O_WRONLY)
try:
    # /usr/include/linux/usbdevice_fs.h: USBDEVFS_RESET = _IO('U', 20).
    try:
        fcntl.ioctl(fd, 0x5514, 0)
    except OSError as error:
        print(f"USB reset returned {error}; checking whether this exact adapter reappears", flush=True)
finally:
    os.close(fd)

deadline = time.monotonic() + 12
channel = None
while time.monotonic() < deadline:
    for candidate in Path('/sys/class/net').glob('can*'):
        try:
            parent = (candidate / 'device').resolve().parent
            if (parent / 'serial').read_text().strip() == serial:
                channel = candidate.name
                break
        except OSError:
            pass
    if channel is not None:
        break
    time.sleep(.2)
if channel is None:
    raise SystemExit('Adapter did not reappear. Inspect the platform USB data cable / hub / converter connection. No robot command was sent.')
subprocess.run(['ip', 'link', 'set', 'dev', channel, 'type', 'can', 'bitrate', '1000000'], check=True)
subprocess.run(['ip', 'link', 'set', 'dev', channel, 'up'], check=True)
subprocess.run(['ip', '-details', '-statistics', 'link', 'show', 'dev', channel], check=True)
print(f'Recovered {channel}; no robot enable, motion, mode, or reset command sent.', flush=True)
