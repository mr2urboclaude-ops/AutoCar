"""Object finder for patrol photos: detect objects in each photo and say what's there.

  ros2 run my_rosorin find_objects                       # newest ~/patrol_photos folder, speak
  ros2 run my_rosorin find_objects ~/patrol_photos/<run> --quiet

For every photo it prints and speaks e.g. "Stop 2: I see a person, a couch and a TV.",
and saves a copy with labelled boxes as <name>_objects.jpg next to it.
"""
import glob
import os
import re
import sys

import cv2

from my_rosorin.vision_voice import Detector, Speaker, describe


def main():
    args = [a for a in sys.argv[1:] if not a.startswith('-') and not a.startswith('__')]
    quiet = '--quiet' in sys.argv
    if args:
        folder = os.path.expanduser(args[0])
    else:
        runs = sorted(glob.glob(os.path.expanduser('~/patrol_photos/*/')))
        if not runs:
            sys.exit('No patrol photos found in ~/patrol_photos')
        folder = runs[-1]
    photos = sorted(p for p in glob.glob(os.path.join(folder, '*.jpg')) if not p.endswith('_objects.jpg'))
    if not photos:
        sys.exit(f'No photos in {folder}')

    print(f'Looking at {len(photos)} photos in {folder}', flush=True)
    detector = Detector()
    speaker = None if quiet else Speaker()
    if speaker:
        speaker.say(f'Patrol report. {len(photos)} stops.')
    for path in photos:
        m = re.search(r'lap(\d+)_stop(\d+)', os.path.basename(path))
        label = f'Stop {m.group(2)}' if m else os.path.basename(path)
        found, annotated = detector.detect(cv2.imread(path))
        cv2.imwrite(path[:-4] + '_objects.jpg', annotated)
        sentence = f'{label}: I see {describe(found)}.'
        detail = ', '.join(f'{n} {c:.0%}' for n, c, _ in found)
        print(f'{sentence}   [{detail}]', flush=True)
        if speaker:
            speaker.say(sentence)


if __name__ == '__main__':
    main()
