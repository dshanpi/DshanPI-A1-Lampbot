"""One customer light scene per system boot, owned by the LED service."""
from pathlib import Path

import moods


class StartupLight:
    def __init__(self, scene, root, boot_id, options, revision, now, wall):
        self.scene = ''
        self.start = now
        self.wall = wall
        self.revision = revision
        self.orphan_show = False
        if scene not in ('meet', 'sunrise'):
            return
        intent = options.get('intent', 'normal')
        # A mechanical demo persists its lighting request until it returns to the desk.
        # If power was cut, recover the LED view while its motion owner is absent.
        self.orphan_show = options['mode'] == 'auto' and intent == 'show4'
        # The LED owner's exclusive flock serializes marker updates.
        marker = Path(root) / '.startup-light-boot'
        try:
            if marker.exists() and marker.read_text().strip() == boot_id:
                return
            pending = marker.with_suffix('.new')
            pending.write_text(boot_id)
            pending.replace(marker)
        except OSError as exc:
            print('Startup light marker:', exc, flush=True)
            return
        desk_ready = self.orphan_show or intent in ('normal', 'on', 'read', 'smart') or intent in moods.DUR
        if options['mode'] in ('on', 'auto') and desk_ready:
            self.scene = scene
            print(f"Startup light {scene} started for boot {boot_id}", flush=True)

    def apply(self, options, revision, owner, now):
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
        # The interactive effect ordinarily begins on an already lit desk.
        if not self.scene or now >= self.start + .8:
            return frame
        scale = moods.smooth((now - self.start) / .8)
        return bytes(round(channel * scale) for channel in frame)
