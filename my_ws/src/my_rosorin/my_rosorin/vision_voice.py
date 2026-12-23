"""See and speak: YOLO object detection + offline English text-to-speech.

Used by find_objects (photos on disk) and patrol (live, at each stop).
Both run fully offline on the robot:
  - Detector: Ultralytics YOLO26 nano (80 everyday COCO classes), on the GPU.
  - Speaker:  sherpa-onnx VITS 'ljs' English voice -> USB speaker (paplay).
"""
import os
import subprocess
import tempfile
import wave
from collections import Counter

import numpy as np

YOLO_MODEL = os.path.expanduser('~/third_party/yolo/yolo26/yolo26n.pt')
VOICE_DIR = os.path.expanduser('~/third_party/sherpa-onnx/vits-ljs')

# irregular plurals for nicer speech ("two people", not "two persons")
PLURAL = {'person': 'people', 'mouse': 'mice', 'knife': 'knives', 'sheep': 'sheep', 'skis': 'skis',
          'scissors': 'scissors', 'couch': 'couches', 'bench': 'benches', 'wine glass': 'wine glasses',
          'bus': 'buses', 'toothbrush': 'toothbrushes', 'sandwich': 'sandwiches', 'dining table': 'tables'}
RENAME = {'tv': 'TV', 'dining table': 'table', 'cell phone': 'phone', 'potted plant': 'plant'}
NUMBER = ['no', 'one', 'two', 'three', 'four', 'five', 'six', 'seven', 'eight', 'nine']


class Detector:
    def __init__(self, model=YOLO_MODEL, conf=0.40):
        from ultralytics import YOLO       # heavy import: only when used
        self.model = YOLO(model)
        self.conf = conf

    def detect(self, bgr_image):
        """Returns (list of (name, confidence, box_xyxy), annotated BGR image)."""
        r = self.model.predict(bgr_image, conf=self.conf, verbose=False)[0]
        found = [(r.names[int(b.cls)], float(b.conf), [float(v) for v in b.xyxy[0]]) for b in r.boxes]
        return found, r.plot()


def describe(found):
    """[('person',..), ('person',..), ('couch',..)] -> 'two people and a couch'."""
    counts = Counter(name for name, _, _ in found)
    parts = []
    for name, n in counts.most_common():
        word = RENAME.get(name, name)
        if n == 1:
            article = 'an' if word[0].lower() in 'aeiou' else 'a'
            parts.append(f'{article} {word}')
        else:
            plural = RENAME.get(PLURAL.get(name, ''), PLURAL.get(name, word + 's'))
            parts.append(f'{NUMBER[n] if n < 10 else n} {plural}')
    if not parts:
        return 'nothing I recognize'
    return parts[0] if len(parts) == 1 else ', '.join(parts[:-1]) + ' and ' + parts[-1]


ONES = ['zero', 'one', 'two', 'three', 'four', 'five', 'six', 'seven', 'eight', 'nine', 'ten', 'eleven',
        'twelve', 'thirteen', 'fourteen', 'fifteen', 'sixteen', 'seventeen', 'eighteen', 'nineteen']
TENS = ['', '', 'twenty', 'thirty', 'forty', 'fifty', 'sixty', 'seventy', 'eighty', 'ninety']


def number_words(n):
    """0-999 as words; the voice's lexicon has no digits."""
    if n < 20:
        return ONES[n]
    if n < 100:
        return TENS[n // 10] + ('' if n % 10 == 0 else ' ' + ONES[n % 10])
    if n < 1000:
        return ONES[n // 100] + ' hundred' + ('' if n % 100 == 0 else ' and ' + number_words(n % 100))
    return str(n)


def speakable(text):
    import re
    return re.sub(r'\d+', lambda m: number_words(int(m.group())), text)


class Speaker:
    def __init__(self, voice_dir=VOICE_DIR, speed=1.0):
        import sherpa_onnx
        cfg = sherpa_onnx.OfflineTtsConfig(
            model=sherpa_onnx.OfflineTtsModelConfig(
                vits=sherpa_onnx.OfflineTtsVitsModelConfig(
                    model=os.path.join(voice_dir, 'vits-ljs.onnx'),
                    lexicon=os.path.join(voice_dir, 'lexicon.txt'),
                    tokens=os.path.join(voice_dir, 'tokens.txt')),
                num_threads=2),
            max_num_sentences=1)
        self.tts = sherpa_onnx.OfflineTts(cfg)
        self.speed = speed

    def say(self, text, wait=True):
        audio = self.tts.generate(speakable(text), sid=0, speed=self.speed)
        samples = (np.clip(np.array(audio.samples), -1, 1) * 32767).astype(np.int16)
        fd, path = tempfile.mkstemp(suffix='.wav')
        os.close(fd)
        with wave.open(path, 'wb') as w:
            w.setnchannels(1)
            w.setsampwidth(2)
            w.setframerate(audio.sample_rate)
            w.writeframes(samples.tobytes())
        env = dict(os.environ, XDG_RUNTIME_DIR=os.environ.get('XDG_RUNTIME_DIR', f'/run/user/{os.getuid()}'))
        # paplay = desktop sound server (USB speaker is the default); fall back to raw ALSA
        cmd = f'paplay {path} || aplay -q -D plughw:0,0 {path}; rm -f {path}'
        p = subprocess.Popen(['sh', '-c', cmd], env=env)
        if wait:
            p.wait()
        return p
