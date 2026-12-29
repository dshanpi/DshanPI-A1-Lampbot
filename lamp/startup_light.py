"""One customer light scene per system boot, owned by the LED service."""
from pathlib import Path

import moods


class StartupLight:
    def __init__(self, scene, root, boot_id, options, revision, now, wall):
        self.scene = ''
        self.start = now
        self.wall = wall
        self.revision = revision
        if scene not in ('meet', 'sunrise'):
            return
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
        intent = options.get('intent', 'normal')
        desk_ready = intent in ('normal', 'on', 'read', 'smart') or intent in moods.DUR
        if options['mode'] in ('on', 'auto') and desk_ready:
            self.scene = scene
            print(f"Startup light {scene} started for boot {boot_id}", flush=True)

    def apply(self, options, revision, owner, now):
        if not self.scene:
            return options
        observing = owner.get('controller') == 'cold-observer4' and owner.get('phase') == 'pause'
        elapsed = now - self.start
        finished = elapsed >= moods.DUR[self.scene]
        if revision != self.revision or (owner.get('active') and not observing) or finished:
            result = 'completed' if finished else 'interrupted'
            print(f'Startup light {self.scene} {result} after {elapsed:.1f}s', flush=True)
            self.scene = ''
            return options
        return dict(options, mode='auto', intent=self.scene, mood_start=self.wall,
                    track=False, preflight=0)

    def first_light(self, frame, now):
        # The interactive effect ordinarily begins on an already lit desk.
        if not self.scene or now >= self.start + .8:
            return frame
        scale = moods.smooth((now - self.start) / .8)
        return bytes(round(channel * scale) for channel in frame)
