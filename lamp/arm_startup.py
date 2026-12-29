"""One-shot LED-side coordinator. No serial I/O and no persistent option edits."""
import json
import os
import sys
import threading
from pathlib import Path


def revision(path):
    stat = path.stat()
    return stat.st_ino, stat.st_mtime_ns


def begin(arm):
    # Import the motion client only for a commissioned arm-first boot.
    source = Path(os.environ.get('LAMP_ARM_STARTUP_SRC', arm.root / 'offline/v4/src'))
    sys.path.insert(0, str(source))
    from boot4 import launch
    launch(arm)


class ArmWelcome:
    def __init__(self, root, config_version, now, runner=begin):
        self.root = root
        self.version = config_version
        self.start = now
        self.runner = runner
        self.started = False
        self.origin = ''
        self.command = None
        self.last_owner = None
        self.camera = False
        self.raised = False
        self.released = False
        self.engaging = False
        self.phase = 'waiting'
        self.reason = ''
        self.done = threading.Event()
        self.lock = threading.Lock()

    def finish(self, reason):
        with self.lock:
            if self.done.is_set():
                return
            self.reason = str(reason)
            self.phase = 'complete' if not reason else (
                'interrupted' if self.engaging or self.command else 'skipped')
            self.done.set()
            print('Arm welcome', self.phase, self.reason, flush=True)

    def run(self):
        try:
            self.runner(self)
        except (Exception, SystemExit) as exc:
            self.finish(str(exc) or type(exc).__name__)

    def prepare(self):
        # An install / manual service restart well after boot cannot arm a lift.
        if self.start > 60:
            self.finish('已过本次上电窗口')
            return
        try:
            self.previous = json.loads((self.root / 'scene-request.json').read_text())
            if not isinstance(self.previous, dict):
                raise ValueError('动作请求格式错误')
            threading.Thread(target=self.run, name='arm-welcome', daemon=True).start()
        except (OSError, ValueError, RuntimeError) as exc:
            self.finish(exc)

    def step(self, options, version, owner, now, wall):
        # A new lighting command or another live controller takes ownership,
        # including after a failed boot. A failed lift alone cannot do so.
        if version != self.version:
            self.released = True
            self.finish('灯光设置已切换')
        elif owner and (not self.origin or owner.get('cold_origin') != self.origin):
            # An observer can resume publishing after a rejected start.
            # Its passive status is not a manual lighting request.
            if owner.get('active') and owner.get('phase') not in ('pause','fault','fault_hold','recheck'):
                self.released = True
            self.finish('已有其他控制器')
        if self.done.is_set():
            return options
        if now - self.start > 600:
            self.finish('开机迎宾超时')
        elif not self.started:
            self.started = True
            self.prepare()
        if self.done.is_set():
            return options
        if not owner:
            if self.last_owner is not None and now-self.last_owner > 2:
                self.finish('五轴反馈中断')
            return options
        self.last_owner = now
        phase = owner.get('phase')
        if phase == 'inward' or any(owner.get('torque_on') or []):
            self.engaging = True
        if phase == 'fault_hold' and owner.get('relief_status') == 'review':
            # The controller is already stopped. Keep its validated elbow
            # offload transaction alive until it reports the final result.
            self.phase = 'relief'
            return options
        if phase in ('fault_hold', 'fault', 'pause') or owner.get('reason'):
            self.finish(owner.get('reason') or '五轴复核未通过')
            return options
        if phase == 'recheck' and owner.get('clean_seconds', 0) >= 30:
            self.camera = True
        self.phase = phase or 'waiting'
        q = self.command
        if not q:
            return options
        if owner.get('seq') != q['seq']:
            if now-q['stamp'] > 1:
                self.finish('迎宾请求已被替换')
            return options
        age = now-owner['arm_mono'] if 'arm_mono' in owner else wall-owner.get('at', 0)
        if not (owner.get('controller') == 'V4' and owner.get('session') == q['session']
                and owner.get('active') and owner.get('feedback_valid') and owner.get('five_only')
                and owner.get('ids') == [1, 2, 3, 4, 5] and owner.get('torque_on') == [1]*5
                and 0 <= age < .8):
            self.finish('缺少本次起身的有效五轴回读')
            return options
        if phase == 'read':
            if self.raised and owner.get('show_outcome') in ('followed', 'lost_person', 'no_person'):
                self.finish('')
            else:
                self.finish(owner.get('start_refused') or '未确认完整迎宾')
            return options
        # V4 sets wake_at only after all five targets have settled and LOOK
        # was measured. A timer, an old scene or an accepted request cannot open the LEDs.
        if (phase == 'waking' and owner.get('light') == 'wake' and owner.get('style') == 'greet'
                and q['stamp'] <= (owner.get('wake_at') or 0) <= now):
            self.raised = True
        return show_options(options, q)

    @property
    def dark(self):
        return not (self.raised or self.released)

    def report(self, now):
        return dict(arm_boot='' if self.done.is_set() else self.origin,
                    arm_at=now, arm_phase=self.phase, arm_reason=self.reason,
                    arm_waiting_for_light_command=self.dark and self.done.is_set())


def show_options(options, command):
    return dict(options, mode='auto', intent='show4', track=False, preflight=0,
                show4_token=command['seq'], show4_style='greet')
