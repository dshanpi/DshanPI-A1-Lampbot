"""One customer light scene per system boot, owned by the LED service."""
from pathlib import Path
import json
import os
import time

import moods


class StartupLight:
    def __init__(self, scene, root, boot_id, options, revision, now, wall):
        self.scene = ''
        self.start = now
        self.wall = wall
        self.revision = revision
        self.orphan_show = False
        self.arm = None
        self.pending = None
        if scene not in ('meet', 'sunrise', 'arm-first'):
            return
        intent = options.get('intent', 'normal')
        # A mechanical demo persists its lighting request until it returns to the desk.
        # If power was cut, recover the LED view while its motion owner is absent.
        self.orphan_show = options['mode'] == 'auto' and intent == 'show4'
        # The LED owner's exclusive flock serializes marker updates.
        marker = Path(root) / '.startup-light-boot'
        pending = Path(root) / '.arm-dark-boot'
        arm_first = (scene == 'arm-first' and os.environ.get('LAMP_ARM_INSTALLED_BOOT') != boot_id
                     and options['mode'] in ('on', 'auto') and intent in ('normal', 'on', 'read', 'smart'))
        key = json.dumps([boot_id, revision]) if arm_first else None
        try:
            already = marker.exists() and marker.read_text().strip() == boot_id
            if arm_first and pending.exists() and pending.read_text() == key:
                # No second attempt after a process restart. Do not turn a
                # previous aborted lift into ordinary illumination either.
                from arm_startup import ArmWelcome
                self.pending = pending
                self.arm = ArmWelcome(Path(root), revision, now)
                self.arm.finish('上次起身未确认，等待手动灯光指令')
                return
            if already:
                return
            if arm_first:
                tmp = pending.with_suffix('.new')
                tmp.write_text(key)
                tmp.replace(pending)
                self.pending = pending
            tmp = marker.with_suffix('.new')
            tmp.write_text(boot_id)
            tmp.replace(marker)
        except OSError as exc:
            print('Startup light marker:', exc, flush=True)
            if arm_first:
                from arm_startup import ArmWelcome
                self.arm = ArmWelcome(Path(root), revision, now)
                self.arm.finish('无法核对开机记录，等待手动灯光指令')
            return
        desk_ready = self.orphan_show or intent in ('normal', 'on', 'read', 'smart') or intent in moods.DUR
        if scene == 'arm-first':
            if arm_first:
                from arm_startup import ArmWelcome
                self.arm = ArmWelcome(Path(root), revision, now)
                self.scene = scene
            return
        if options['mode'] in ('on', 'auto') and desk_ready:
            self.scene = scene
            print(f"Startup light {scene} started for boot {boot_id}", flush=True)

    def apply(self, options, revision, owner, now, wall=None):
        if self.arm:
            result = self.arm.step(options, revision, owner, now, time.time() if wall is None else wall)
            if not self.arm.dark and self.pending is not None:
                try:
                    self.pending.unlink(missing_ok=True)
                except OSError as exc:
                    print('Arm light marker:', exc, flush=True)
                self.pending = None
            if self.arm.done.is_set():
                self.scene = ''
            return result
        if not (self.scene or self.orphan_show):
            return options
        observing = owner.get('controller') == 'cold-observer4' and owner.get('phase') == 'pause'
        elapsed = now - self.start
        if revision != self.revision or (owner.get('active') and not observing):
            if self.scene:
                print(f'Startup light {self.scene} interrupted after {elapsed:.1f}s', flush=True)
            self.scene = ''
            self.orphan_show = False
            return options
        if self.scene:
            if elapsed < moods.DUR[self.scene]:
                return dict(options, mode='auto', intent=self.scene, mood_start=self.wall,
                            track=False, preflight=0)
            print(f'Startup light {self.scene} completed after {elapsed:.1f}s', flush=True)
            self.scene = ''
        if self.orphan_show:
            return dict(options, mode='on', intent='normal', track=False, preflight=0)
        return options

    def first_light(self, frame, now):
        if self.arm:
            return bytes(len(frame)) if self.arm.dark else frame
        # The interactive effect ordinarily begins on an already lit desk.
        if not self.scene or now >= self.start + .8:
            return frame
        scale = moods.smooth((now - self.start) / .8)
        return bytes(round(channel * scale) for channel in frame)
