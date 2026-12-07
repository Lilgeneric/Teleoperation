#!/usr/bin/env python3
# -*- coding: utf-8 -*-
from FPS_counter import FPSCounter
from buttons_parser import parse_buttons
import numpy as np
import threading
import time
import os
from pathlib import Path
import socket
import fcntl
import re
from ppadb.client import Client as AdbClient
import sys

def eprint(*args, **kwargs):
    RED = "\033[1;31m"  
    sys.stderr.write(RED)
    print(*args, file=sys.stderr, **kwargs)
    RESET = "\033[0;0m"
    sys.stderr.write(RESET)

def quest_app_is_resumed(text, package='com.rail.oculus.teleop'):
    # Android inserts configuration fields between component and state. Do not
    # assume the state is within a fixed number of dumpsys output lines.
    blocks = re.split(r'(?m)^\s*\* Hist\s+#', text)
    return any(('mActivityComponent=' + package + '/') in block
               and re.search(r'\bstate=RESUMED\b', block)
               for block in blocks)


class OculusReader:
    def __init__(self,
            ip_address=None,
            port = 5555,
            APK_name='com.rail.oculus.teleop',
            print_FPS=False,
            run=True
        ):
        self.running = False
        self.last_transforms = {}
        self.last_buttons = {}
        self._lock = threading.Lock()
        self._last_packet_monotonic = 0.0
        self._packet_sequence = 0
        self._logcat_connection = None
        self._stop_event = threading.Event()
        self._stream_error = None
        self._stream_restarts = 0
        self._raw_packet_count = 0
        self._invalid_packet_count = 0
        self.tag = 'wE9ryARX'

        # Shared by pose and both delta nodes; default remains USB.
        self.ip_address = ip_address or os.environ.get("QUEST_IP", "").strip() or None
        self.port = port
        self.APK_name = APK_name
        self.print_FPS = print_FPS
        if self.print_FPS:
            self.fps_counter = FPSCounter()
        self.device = self.get_device()
        self.install(verbose=False)
        if run:
            self.run()

    def __del__(self):
        self.stop()

    def run(self):
        if self.running:
            return
        self.running = True
        self._stop_event.clear()
        root = Path(os.environ.get('TELEOP_ROOT', Path(__file__).resolve().parents[3]))
        state = root / '.state'
        state.mkdir(parents=True, exist_ok=True)
        with (state / 'quest_app.lock').open('a') as app_lock:
            fcntl.flock(app_lock.fileno(), fcntl.LOCK_EX)
            activity = self.device.shell('dumpsys activity activities', timeout=3)
            if not quest_app_is_resumed(activity):
                # Resume the existing task. Force-stop used to interrupt native
                # tracking initialization whenever an overlay paused the app.
                self.device.shell('am start -n com.rail.oculus.teleop/com.rail.oculus.teleop.MainActivity -a android.intent.action.MAIN -c android.intent.category.LAUNCHER', timeout=10)
        self.thread = threading.Thread(target=self._stream_loop, daemon=True)
        self.thread.start()

    def _stream_loop(self):
        while self.running:
            try:
                self.device.shell(f'logcat -T 1 -v threadtime -s {self.tag}', self.read_logcat_by_line)
                error = 'logcat stream closed'
            except Exception as exc:
                error = str(exc)
            if not self.running:
                break
            with self._lock:
                self._stream_error = error
                self._stream_restarts += 1
            # Reconnect live logcat only; never replay buffered poses or reuse
            # their timestamps as fresh input after a transport interruption.
            self._stop_event.wait(.5)

    def stop(self):
        self.running = False
        self._stop_event.set()
        connection = getattr(self, '_logcat_connection', None)
        if connection is not None:
            try:
                connection.socket.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
        if hasattr(self, 'thread'):
            self.thread.join(timeout=2.0)

    def get_network_device(self, client):
        endpoint = f"{self.ip_address}:{self.port}"
        try:
            client.remote_connect(self.ip_address, self.port)
        except RuntimeError as error:
            raise RuntimeError(
                f"Quest wireless connection failed at {endpoint}; "
                "enable adb tcpip while connected by USB, then adb connect the endpoint"
            ) from error
        device = client.device(endpoint)
        if device is None:
            raise RuntimeError(f"Quest wireless device {endpoint} is not available to ADB")
        return device

    def get_usb_device(self, client):
        try:
            devices = client.devices()
        except RuntimeError:
            os.system('adb devices')
            devices = client.devices()
        expected = os.environ.get('QUEST_USB_SERIAL')
        for device in devices:
            if (expected and device.serial == expected) or (not expected and device.serial.count('.') < 3):
                return device
        eprint('Device not found. Make sure that device is running and is connected over USB')
        eprint('Run `adb devices` to verify that the device is visible.')
        exit(1)

    def get_device(self):
        # Default is "127.0.0.1" and 5037
        client = AdbClient(host="127.0.0.1", port=5037)
        if self.ip_address is not None:
            return self.get_network_device(client)
        else:
            return self.get_usb_device(client)

    def install(self, APK_path=None, verbose=True, reinstall=False):
        try:
            installed = self.device.is_installed(self.APK_name)
            if not installed or reinstall:
                if APK_path is None:
                    candidates = [Path(__file__).resolve().parent / 'APK' / 'teleop-debug.apk',
                                  Path(__file__).resolve().parent.parent / 'APK' / 'teleop-debug.apk']
                    try:
                        from ament_index_python.packages import get_package_share_directory
                        candidates.append(Path(get_package_share_directory('oculus_reader')) / 'APK' / 'teleop-debug.apk')
                    except (ImportError, LookupError):
                        pass
                    APK_path = next((str(p) for p in candidates if p.is_file()), None)
                    if APK_path is None:
                        raise FileNotFoundError('Cannot locate the repository teleop-debug.apk')
                success = self.device.install(APK_path, test=True, reinstall=reinstall)
                installed = self.device.is_installed(self.APK_name)
                if installed and success:
                    print('APK installed successfully.')
                else:
                    eprint('APK install failed.')
            elif verbose:
                print('APK is already installed.')
        except RuntimeError:
            eprint('Device is visible but could not be accessed.')
            eprint('Run `adb devices` to verify that the device is visible and accessible.')
            eprint('If you see "no permissions" next to the device serial, please put on the Oculus Quest and allow the access.')
            exit(1)

    def uninstall(self, verbose=True):
        try:
            installed = self.device.is_installed(self.APK_name)
            if installed:
                success = self.device.uninstall(self.APK_name)
                installed = self.device.is_installed(self.APK_name)
                if not installed and success:
                    print('APK uninstall finished.')
                    print('Please verify if the app disappeared from the list as described in "UNINSTALL.md".')
                    print('For the resolution of this issue, please follow https://github.com/Swind/pure-python-adb/issues/71.')
                else:
                    eprint('APK uninstall failed')
            elif verbose:
                print('APK is not installed.')
        except RuntimeError:
            eprint('Device is visible but could not be accessed.')
            eprint('Run `adb devices` to verify that the device is visible and accessible.')
            eprint('If you see "no permissions" next to the device serial, please put on the Oculus Quest and allow the access.')
            exit(1)

    @staticmethod
    def process_data(string):
        try:
            transforms_string, buttons_string = string.split('&')
        except ValueError:
            return None, None
        split_transform_strings = transforms_string.split('|')
        transforms = {}
        for pair_string in split_transform_strings:
            pair = pair_string.split(':')
            if len(pair) != 2:
                continue
            left_right_char = pair[0].strip() # is r or l
            try:
                values = np.asarray([float(v) for v in pair[1].split()], dtype=float)
            except ValueError:
                continue
            if values.size == 16 and np.isfinite(values).all():
                transforms[left_right_char] = values.reshape(4, 4)
        try:
            buttons = parse_buttons(buttons_string)
        except ValueError:
            return None, None
        return transforms, buttons

    def extract_data(self, line):
        match = re.search(r'(?<!\w)' + re.escape(self.tag) + r'(?:\(\s*\d+\))?\s*:\s?(.*)$', line)
        return match.group(1) if match else ''

    def get_stream_status(self):
        with self._lock:
            return {'packet_sequence': self._packet_sequence,
                    'raw_packets': self._raw_packet_count,
                    'invalid_packets': self._invalid_packet_count,
                    'stream_restarts': self._stream_restarts,
                    'stream_error': self._stream_error,
                    'stream_running': bool(self.running and getattr(self, 'thread', None)
                                           and self.thread.is_alive())}

    def get_transformations_and_buttons(self):
        with self._lock:
            return self.last_transforms, self.last_buttons

    def packet(self):
        """One immutable publication, including its host receipt time."""
        with self._lock:
            return (self.last_transforms, self.last_buttons, self._packet_sequence,
                    self._last_packet_monotonic, self._stream_restarts)

    def get_data_age(self):
        with self._lock:
            return time.monotonic() - self._last_packet_monotonic if self._packet_sequence else float("inf")

    def get_packet_sequence(self):
        with self._lock:
            return self._packet_sequence

    def read_logcat_by_line(self, connection):
        self._logcat_connection = connection
        file_obj = connection.socket.makefile()
        while self.running:
            try:
                line = file_obj.readline().strip()
                if not line:
                    break
                data = self.extract_data(line)
                if data:
                    with self._lock:
                        self._raw_packet_count += 1
                    transforms, buttons = OculusReader.process_data(data)
                    if not transforms or buttons is None:
                        with self._lock:
                            self._invalid_packet_count += 1
                        continue
                    with self._lock:
                        self.last_transforms, self.last_buttons = transforms, buttons
                        self._last_packet_monotonic = time.monotonic()
                        self._packet_sequence += 1
                        self._stream_error = None
                        sequence = self._packet_sequence
                        received = self._last_packet_monotonic
                    sink = getattr(self, 'packet_sink', None)
                    if sink is not None:
                        sink(sequence, received, transforms, buttons)
                    if self.print_FPS:
                        self.fps_counter.getAndPrintFPS()
            except UnicodeDecodeError:
                pass
            except (OSError, ValueError):
                break
        file_obj.close()
        connection.close()


def main():
    oculus_reader = OculusReader()

    while True:
        time.sleep(0.3)
        # print(oculus_reader.get_transformations_and_buttons())


if __name__ == '__main__':
    main()
