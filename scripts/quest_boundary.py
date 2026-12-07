"""Manage the Meta developer Boundary toggle for the lifetime of a Quest session."""
from contextlib import contextmanager
import json
import os
from pathlib import Path
import shutil
import subprocess
import threading
import uuid


ROOT = Path(__file__).resolve().parents[1]
BOUNDARY_ERRORS = (OSError, RuntimeError, subprocess.SubprocessError)
RETRY_SECONDS = 5


class BoundarySettingError(RuntimeError):
    """The headset was reachable but its developer setting could not be applied."""


class BoundaryReadiness(threading.Event):
    def __init__(self,target):
        super().__init__()
        self.detail=f'正在读取 {target} 的 Quest 边界开关'
        self.failure=None


def boundary_error(error):
    if isinstance(error,subprocess.TimeoutExpired):
        return f'{Path(error.cmd[0]).name} 在 {error.timeout:g} 秒内未响应'
    if isinstance(error,subprocess.CalledProcessError):
        lines=(error.stderr or error.stdout or '').strip().splitlines()
        return lines[-1][:240] if lines else f'{Path(error.cmd[0]).name} 返回 {error.returncode}'
    return str(error)


class QuestBoundary:
    def __init__(self, transport):
        self.serial = json.loads((ROOT/'config/quest_wifi.json').read_text())['serial']
        wifi = transport.get('QUEST_IP')
        self.target = f'{wifi}:5555' if wifi else transport['QUEST_USB_SERIAL']
        self.restore_file = ROOT/'.state'/f'quest_guardian_restore_{self.serial}'
        self.applied_boot = None

    def state(self):
        # Meta's developer toggle uses guardian_pause. MQST disable_guardian
        # is a separate persistent setting and cannot confirm this switch.
        result = subprocess.run(
            [str(ROOT/'scripts/adb.sh'), '-s', self.target, 'shell',
             'getprop ro.serialno; getprop sys.boot_completed; getprop debug.oculus.guardian_pause; '
             'cat /proc/sys/kernel/random/boot_id'],
            check=True, capture_output=True, text=True, timeout=5)
        lines = result.stdout.splitlines()
        if len(lines) != 4 or lines[:2] != [self.serial, '1'] or lines[2] not in ('', '0', '1'):
            raise RuntimeError('等待已登记的 Quest 开机并返回可识别的边界状态')
        try:
            boot = uuid.UUID(lines[3])
        except ValueError as error:
            raise RuntimeError('Quest 暂未返回可识别的系统启动标识') from error
        return boot, lines[2] == '1'

    def paused(self):
        return self.state()[1]

    def set_paused(self, paused):
        local = ROOT/'.tools/metavr/bin/metavr'
        tool = str(local) if local.is_file() else shutil.which('metavr')
        if not tool:
            raise BoundarySettingError('本机缺少 Meta VR CLI，请安装 metavr')
        command = 'disable' if paused else 'enable'
        env = dict(os.environ, ADB_VENDOR_KEYS=str(ROOT/'.state/android/adbkey'))
        try:
            subprocess.run([tool, '--device', self.target, '--json', 'device', 'boundary', command],
                           env=env, capture_output=True, text=True, check=True, timeout=20)
        except (subprocess.TimeoutExpired,subprocess.CalledProcessError) as error:
            # The tool may time out after writing the device. Read the same
            # registered headset before retrying an already applied change.
            if self.paused()==paused:return
            raise BoundarySettingError(boundary_error(error)) from error
        if self.paused() != paused:
            raise BoundarySettingError('Quest 边界开关回读与请求不一致')

    def acquire(self):
        boot, paused = self.state()
        # Reapply after a headset reboot. Respect a change made by the
        # wearer on the same boot instead of overriding it on every poll.
        if self.applied_boot == boot:
            return
        if not paused:
            # Persist ownership before changing the headset, including on a
            # lost reply or process crash. The session holds the motion lock.
            self.restore_file.touch(mode=0o600)
            self.set_paused(True)
            print('本场遥操已暂停 Quest 边界，头显回读已确认。', flush=True)
        self.applied_boot = boot

    def restore(self, force=False):
        if not force and not self.restore_file.exists():
            return
        if self.paused():
            self.set_paused(False)
        self.restore_file.unlink(missing_ok=True)
        print('Quest 边界已恢复，头显回读已确认。', flush=True)

    @contextmanager
    def session(self):
        done = threading.Event()
        ready = BoundaryReadiness(self.target)

        def monitor():
            previous = None
            setting_failures=0
            while not done.is_set():
                try:
                    self.acquire()
                    ready.failure=None
                    ready.set()
                    previous = None
                    setting_failures=0
                except BOUNDARY_ERRORS as error:
                    message = boundary_error(error)
                    ready.detail=f'{self.target} 边界回读待重试（{message}）'
                    setting_failures=setting_failures+1 if isinstance(error,BoundarySettingError) else 0
                    ready.failure=None
                    if setting_failures>=3:
                        ready.failure=f'Quest 已连接，但连续 {setting_failures} 次设置边界失败（{message}）。如需使用头显原边界，可加 --keep-quest-boundary 启动。'
                    ready.clear()
                    if message != previous:
                        print(f'Quest 边界设置待重试（{message}）。如需沿用系统边界，可用 --keep-quest-boundary 启动。', flush=True)
                    previous = message
                done.wait(RETRY_SECONDS)

        worker = threading.Thread(target=monitor, name='quest-boundary')
        worker.start()
        try:
            yield ready
        finally:
            done.set()
            worker.join()
            try:
                self.restore()
            except BOUNDARY_ERRORS as error:
                print(f'Quest 边界恢复待确认（{error}）。连接后运行 ./scripts/quest_session.sh boundary restore。', flush=True)
