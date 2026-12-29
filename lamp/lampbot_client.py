"""Local Python API for a commissioned DshanPI-A1 reference lamp."""
import json
from pathlib import Path
import subprocess

from light_program import ACTIONS, TIMERS


class Lamp:
    def __init__(self, directory=None):
        self.directory = Path(directory or Path.home() / 'a1-lamp').resolve()

    def state(self):
        """Last LED-service snapshot. 'at' is Unix time in seconds."""
        return json.loads((self.directory / 'state.json').read_text(encoding='utf-8'))

    def scene(self, name, *, minutes=None):
        """Select a built-in lighting scene and return once its request is accepted."""
        if name not in ACTIONS:
            raise ValueError(f'Unknown lamp scene: {name}')
        args = [self.directory / 'deskctl', name]
        if minutes is not None:
            if name not in TIMERS or type(minutes) is not int or not 1 <= minutes <= 120:
                raise ValueError('Only focus and sunset accept 1 to 120 minutes')
            args.extend(['--minutes', str(minutes)])
        subprocess.run(args, cwd=self.directory, check=True)

    def demo(self):
        """Request one taught mechanical demo. Its final result is in the V4 log."""
        subprocess.run([self.directory / 'desk-demo'], cwd=self.directory, check=True)
