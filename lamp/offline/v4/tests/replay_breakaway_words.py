"""Replay single packet increases after the shaft reached the requested position."""
import argparse
import json
from pathlib import Path
from types import SimpleNamespace

from contact_show4 import FromLook
from follow_metrics4 import iter_follow_rows


def replay(path):
    # Each comparison starts with the previous word actually sent on the bus.
    # This measures the packet rule on fixed feedback, not future shaft motion.
    previous = {}
    counts = {axis: [] for axis in (1, 4)}
    for row in iter_follow_rows(path):
        data, now = row['data'], row['at']
        if row['stage'] != 'notice' or data.get('waiting_person'):
            previous.clear()
            continue
        if data.get('head_cue'):
            previous.pop(4, None)
        for axis, goal, word in data.get('issued_speed_words') or []:
            if axis not in counts or axis == 4 and data.get('head_cue'):
                continue
            prior = previous.get(axis)
            delta = goal - prior[1] if prior else 0
            direction = (delta > 0) - (delta < 0)
            continuing = prior and direction and prior[2] == direction and 0 < now-prior[0] <= .1
            turned = prior[4] if continuing else now
            previous[axis] = (now, goal, direction, word, turned)
            k = axis - 1
            if (not continuing or word-prior[3] < 20 or
                    direction*(goal-data['ticks'][k]) > 0):
                continue
            old_goals = data['goals'][:]
            old_goals[k] = prior[1]
            desired = old_goals[:]
            desired[k] = goal
            arm = SimpleNamespace(goal=old_goals, pos=data['ticks'], feedback=data['feedback'])
            # For a rising word with no remaining shaft travel, take-up is
            # excluded. The deceleration floor is at most the previous word.
            # Neither the unknown raw cap nor a speed estimate sets this bound.
            show = SimpleNamespace(c=SimpleNamespace(phase='notice'), a=arm,
                                   last=now, waiting_person=False, cue_path=None,
                                   follow_speed_words={axis: prior}, pitch_shaft_rate=0.,
                                   face_speed=0., follow=SimpleNamespace(velocity=0.,
                                       servo_filter=SimpleNamespace(shaft_rate=0.)))
            proposed = FromLook.smooth_follow_words(show, desired, {axis: word})[axis][3]
            counts[axis].append((word-prior[3], proposed-prior[3]))
    return {str(axis): dict(events=len(events),
                            observed_max=max((a for a, b in events), default=0),
                            replay_max=max((b for a, b in events), default=0),
                            replay_at_least_20=sum(b >= 20 for a, b in events))
            for axis, events in counts.items()}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('logs', nargs='+', type=Path)
    for log in parser.parse_args().logs:
        print(log.name, json.dumps(replay(log)))
