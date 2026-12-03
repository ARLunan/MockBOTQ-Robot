#!/usr/bin/env python3
"""
voice_command_node.py
ROS 2 voice-command node with spoken feedback:
  ReSpeaker XVF3800 (USB) -> Vosk (Alphacephei, offline) -> /cmd_vel
  Piper (offline TTS) -> XVF3800 playback (so its echo canceller hears the reference)

Example dialogue:
  You:   "robot forward two meters"      Robot: "Forward two meters."
  You:   "robot turn"                    Robot: "Left or right?"
  You:   "left"                          Robot: "Turning left ninety degrees."
  You:   "robot move"                    Robot: "Which way? Forward, back, left, or right?"
  You:   "robot forward eight meters"    Robot: "Forward five meters. Say yes to confirm."
  You:   "yes"                           Robot: "Going."
  You:   "stop"   (any time, even while the robot is talking)  Robot: "Stopped."

Camera questions (OAK-D Lite spatial detections):
  "robot what do you see"      -> "I see two people and a chair. The closest is a person,
                                   about two meters away, straight ahead."
  "robot how many people"      -> "I see two people."
  "robot is there a chair"     -> "Yes, a chair, about three meters away, to your left."
  "robot what is in front"     -> only things within 30 degrees and front_range_m

Topics:
  sub  /oak/nn/spatial_detections  vision_msgs/Detection3DArray  (param detections_topic)
  pub  /cmd_vel        geometry_msgs/Twist
  pub  /voice/heard    std_msgs/String   (raw recognized text)
  pub  /voice/status   std_msgs/String   (what the node decided to do)
  sub  /voice/say      std_msgs/String   (any node can make the robot speak)
"""
import json
import math
import os
import queue
import threading
import time
from dataclasses import dataclass, field

import numpy as np
import sounddevice as sd
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import Twist
from rclpy.qos import qos_profile_sensor_data
from rcl_interfaces.msg import ParameterDescriptor
from vosk import Model, KaldiRecognizer, SetLogLevel

try:
    from vision_msgs.msg import Detection3DArray
except ImportError:                      # vision_msgs missing: voice still works, camera doesn't
    Detection3DArray = None

NUMBERS = {
    "one": 1, "two": 2, "three": 3, "four": 4, "five": 5, "six": 6, "seven": 7,
    "eight": 8, "nine": 9, "ten": 10, "eleven": 11, "twelve": 12, "thirteen": 13,
    "fourteen": 14, "fifteen": 15, "sixteen": 16, "seventeen": 17, "eighteen": 18,
    "nineteen": 19, "twenty": 20, "thirty": 30, "forty": 40, "fifty": 50,
    "sixty": 60, "seventy": 70, "eighty": 80, "ninety": 90,
}
WORDS = {v: k for k, v in NUMBERS.items()}
STOP_WORDS = {"stop", "halt", "freeze"}
FORWARD = {"forward", "ahead"}
BACKWARD = {"back", "backward", "reverse"}
YES = {"yes", "confirm", "okay"}
NO = {"no", "cancel", "never"}
# --- vision: spoken words -> friendly object names ---------------------
VISION_NAMES = {
    "person": "person", "people": "person", "persons": "person", "human": "person",
    "chair": "chair", "chairs": "chair", "bottle": "bottle", "bottles": "bottle",
    "tv": "TV", "television": "TV", "monitor": "TV", "screen": "TV",
    "sofa": "sofa", "couch": "sofa", "table": "table", "tables": "table",
    "plant": "plant", "plants": "plant", "bicycle": "bicycle", "bike": "bicycle",
    "car": "car", "cars": "car", "cat": "cat", "cats": "cat", "dog": "dog", "dogs": "dog",
    "bird": "bird", "birds": "bird", "bus": "bus", "boat": "boat", "horse": "horse",
    "sheep": "sheep", "cow": "cow", "cows": "cow", "train": "train",
    "motorcycle": "motorcycle", "motorbike": "motorcycle",
    "airplane": "airplane", "plane": "airplane", "truck": "truck", "trucks": "truck",
    "laptop": "laptop", "laptops": "laptop", "phone": "phone", "cup": "cup", "cups": "cup",
    "book": "book", "books": "book", "backpack": "backpack", "bag": "backpack",
    "umbrella": "umbrella", "bed": "bed", "keyboard": "keyboard", "mouse": "mouse",
    "remote": "remote", "clock": "clock", "vase": "vase", "bowl": "bowl", "bench": "bench",
    "banana": "banana", "apple": "apple", "microwave": "microwave", "oven": "oven",
    "sink": "sink", "toilet": "toilet", "refrigerator": "refrigerator", "fridge": "refrigerator",
    "ball": "ball", "scissors": "scissors",
}
VISION_WORDS = {"what", "do", "you", "see", "describe", "how", "many", "is", "there",
                "find", "look", "front", "around"}
# Label names the camera model may use -> what the robot says (anything else is said as is).
FRIENDLY = {"aeroplane": "airplane", "diningtable": "table", "dining table": "table",
            "pottedplant": "plant", "potted plant": "plant", "tvmonitor": "TV", "tv": "TV",
            "motorbike": "motorcycle", "cell phone": "phone", "couch": "sofa",
            "sports ball": "ball", "hair drier": "hair dryer"}
IRREGULAR_PLURALS = {"person": "people", "sheep": "sheep", "bus": "buses", "mouse": "mice",
                     "knife": "knives", "scissors": "scissors", "bench": "benches"}
# COCO 80-class list (YOLO models, incl. depthai yolov6-nano); index = class id.
COCO_LIST = [
    "person", "bicycle", "car", "motorcycle", "airplane", "bus", "train", "truck", "boat",
    "traffic light", "fire hydrant", "stop sign", "parking meter", "bench", "bird", "cat",
    "dog", "horse", "sheep", "cow", "elephant", "bear", "zebra", "giraffe", "backpack",
    "umbrella", "handbag", "tie", "suitcase", "frisbee", "skis", "snowboard", "sports ball",
    "kite", "baseball bat", "baseball glove", "skateboard", "surfboard", "tennis racket",
    "bottle", "wine glass", "cup", "fork", "knife", "spoon", "bowl", "banana", "apple",
    "sandwich", "orange", "broccoli", "carrot", "hot dog", "pizza", "donut", "cake", "chair",
    "couch", "potted plant", "bed", "dining table", "toilet", "tv", "laptop", "mouse",
    "remote", "keyboard", "cell phone", "microwave", "oven", "toaster", "sink",
    "refrigerator", "book", "clock", "vase", "scissors", "teddy bear", "hair drier",
    "toothbrush"]
DEFAULT_LABELS = COCO_LIST

VOCAB = sorted(
    {"robot", "go", "move", "drive", "turn", "rotate", "left", "right", "and",
     "meter", "meters", "degree", "degrees", "second", "seconds", "hundred"}
    | STOP_WORDS | FORWARD | BACKWARD | YES | NO | set(NUMBERS) | VISION_WORDS
    | set(VISION_NAMES)
)


def parse_number(tokens):
    """'one hundred eighty' -> 180, 'forty five' -> 45, none -> None."""
    value, found = 0, False
    for t in tokens:
        if t in NUMBERS:
            value += NUMBERS[t]
            found = True
        elif t == "hundred":
            value = max(value, 1) * 100
            found = True
    return value if found else None


def say_number(n):
    """180 -> 'one hundred eighty' so Piper reads it the way the user said it."""
    n = int(round(n))
    if n in WORDS:
        return WORDS[n]
    parts = []
    if n >= 100:
        parts.append(f"{WORDS.get(n // 100, str(n // 100))} hundred")
        n %= 100
    if n:
        parts.append(WORDS.get(n) or f"{WORDS[n - n % 10]} {WORDS[n % 10]}")
    return " ".join(parts)


def plural(n, unit):
    return f"{say_number(n)} {unit}{'' if n == 1 else 's'}"


@dataclass
class Plan:
    """A fully specified motion, or a question to ask when something is missing."""
    twist: Twist = field(default_factory=Twist)
    duration: float = 0.0
    distance: float = 0.0     # meters, for the confirmation rule
    capped: bool = False      # duration was cut to max_duration
    spoken: str = ""          # e.g. "Forward two meters."
    question: str = ""        # set when the command is incomplete
    awaiting: str = ""        # "direction" | "turn_direction"
    tokens: list = field(default_factory=list)


# ======================================================================
# Text to speech
# ======================================================================
class Speaker:
    """Piper TTS on a worker thread. say() never blocks the speech recognizer."""

    def __init__(self, logger, voice_path, device, out_rate, out_channels,
                 volume=1.0, length_scale=1.0):
        from piper import PiperVoice
        from piper.config import SynthesisConfig
        self.log = logger
        self.voice = PiperVoice.load(voice_path)
        self.syn = SynthesisConfig(volume=volume, length_scale=length_scale)
        self.device, self.out_rate, self.out_channels = device, out_rate, out_channels
        self.q = queue.Queue()
        self.speaking = threading.Event()
        self.abort = threading.Event()
        self.cache = {}                     # short fixed phrases are synthesized once
        threading.Thread(target=self._run, daemon=True).start()

    def say(self, text, interrupt=False):
        if interrupt:
            self.cancel()
        self.q.put(text)

    def cancel(self):
        """Drop anything queued and cut off the current sentence (barge-in on 'stop')."""
        while not self.q.empty():
            try:
                self.q.get_nowait()
            except queue.Empty:
                break
        self.abort.set()

    def _synth(self, text):
        if text in self.cache:
            return self.cache[text]
        chunks = list(self.voice.synthesize(text, syn_config=self.syn))
        if not chunks:
            return np.zeros(0, dtype=np.float32)
        audio = np.concatenate([c.audio_float_array for c in chunks]).astype(np.float32)
        audio = resample(audio, chunks[0].sample_rate, self.out_rate)
        if len(text) < 40:
            self.cache[text] = audio
        return audio

    def _run(self):
        while True:
            text = self.q.get()
            self.abort.clear()
            try:
                audio = self._synth(text)
                if self.abort.is_set() or audio.size == 0:
                    continue
                frames = np.repeat(audio[:, None], self.out_channels, axis=1)
                self.speaking.set()
                with sd.OutputStream(device=self.device, samplerate=self.out_rate,
                                     channels=self.out_channels, dtype="float32") as out:
                    block = self.out_rate // 20                    # 50 ms, so abort is quick
                    for i in range(0, len(frames), block):
                        if self.abort.is_set():
                            break
                        out.write(frames[i:i + block])
            except Exception as e:                                 # never kill the thread
                self.log.error(f"TTS failed for '{text}': {e}")
            finally:
                if self.q.empty():
                    self.speaking.clear()


def resample(x, src, dst):
    if src == dst:
        return x
    try:
        from scipy.signal import resample_poly
        g = math.gcd(int(src), int(dst))
        return resample_poly(x, dst // g, src // g).astype(np.float32)
    except ImportError:                                            # linear fallback
        n = int(len(x) * dst / src)
        return np.interp(np.linspace(0, len(x) - 1, n), np.arange(len(x)), x).astype(np.float32)


class SilentSpeaker:
    """Used when TTS is disabled or Piper fails to load; keeps the node running."""
    speaking = threading.Event()

    def say(self, text, interrupt=False):
        pass

    def cancel(self):
        pass


# ======================================================================
# Vision: turn camera detections into spoken sentences (pure logic, no ROS)
# ======================================================================
@dataclass
class Det:
    name: str                 # friendly name, e.g. "person"
    score: float
    dist: float = None        # meters; None when the camera had no valid depth
    bearing: float = 0.0      # degrees, positive = to the robot's right


def load_labels(path):
    """Read the class list from a depthai_ros_driver NN json (mappings.labels); else the built-in COCO list."""
    if not path:
        return DEFAULT_LABELS
    with open(path) as f:
        data = json.load(f)
    stack = [data]
    while stack:
        cur = stack.pop()
        if isinstance(cur, dict):
            if isinstance(cur.get("labels"), list):
                return cur["labels"]
            stack.extend(cur.values())
    raise ValueError(f"no 'labels' list found in {path}")


def article(name):
    return ("an " if name[0].lower() in "aeiou" else "a ") + name


def plural_name(name):
    return IRREGULAR_PLURALS.get(name, name + "s")


def count_phrase(name, n):
    return article(name) if n == 1 else f"{say_number(n)} {plural_name(name)}"


def join_and(parts):
    return parts[0] if len(parts) == 1 else ", ".join(parts[:-1]) + " and " + parts[-1]


def say_distance(d):
    if d is None:
        return "distance unknown"
    if d < 0.7:
        return "very close"
    half = max(1.0, round(d * 2) / 2)
    if half > 10:
        return "more than ten meters away"
    whole = int(half)
    text = f"{say_number(whole)} and a half" if half != whole else say_number(whole)
    return f"about {text} {'meter' if half == 1 else 'meters'} away"


class Describer:
    """Keeps a short history of detections and answers questions about them."""

    def __init__(self, min_score=0.5, max_age=1.5, window=1.0,
                 ahead_deg=10.0, side_deg=30.0, front_range=3.0):
        self.min_score, self.max_age, self.window = min_score, max_age, window
        self.ahead_deg, self.side_deg, self.front_range = ahead_deg, side_deg, front_range
        self.frames = []          # (time, [Det]) newest last
        self.last_t = None
        self.lock = threading.Lock()

    def update(self, dets, now):
        dets = [d for d in dets if d.score >= self.min_score]
        with self.lock:
            self.frames.append((now, dets))
            self.last_t = now
            self.frames = [f for f in self.frames if now - f[0] <= self.window]

    def _snapshot(self, now):
        """(detections, error). Uses the busiest frame of the last second so a single
        missed detection doesn't make the robot 'lose' a person."""
        with self.lock:
            if self.last_t is None:
                return None, "I haven't received anything from the camera."
            if now - self.last_t > self.max_age:
                return None, "The camera isn't responding."
            best = []
            for t, dets in self.frames:
                if now - t <= self.window and len(dets) >= len(best):
                    best = dets
        return sorted(best, key=lambda d: (d.dist is None, d.dist or 0.0)), None

    def where(self, d):
        a, side = abs(d.bearing), ("right" if d.bearing > 0 else "left")
        if a <= self.ahead_deg:
            direction = "straight ahead"
        elif a <= self.side_deg:
            direction = f"ahead, slightly to the {side}"
        else:
            direction = f"to your {side}"
        return f"{article(d.name)}, {say_distance(d.dist)}, {direction}"

    def describe(self, now):
        dets, err = self._snapshot(now)
        if err:
            return err
        if not dets:
            return "I don't see anything I recognize."
        if len(dets) == 1:
            return f"I see {self.where(dets[0])}."
        counts = {}
        for d in dets:                                   # nearest class first
            counts[d.name] = counts.get(d.name, 0) + 1
        parts = [count_phrase(k, v) for k, v in list(counts.items())[:5]]
        if len(counts) > 5:
            parts.append("some other things")
        return f"I see {join_and(parts)}. The closest is {self.where(dets[0])}."

    def count(self, name, now):
        dets, err = self._snapshot(now)
        if err:
            return err
        if name is None:                                 # "how many" with no object
            return f"I see {say_number(len(dets))} things." if dets else \
                "I don't see anything I recognize."
        n = sum(d.name == name for d in dets)
        return f"I see {count_phrase(name, n)}." if n else \
            f"I don't see any {plural_name(name)}."

    def find(self, name, now):
        dets, err = self._snapshot(now)
        if err:
            return err
        hits = [d for d in dets if d.name == name]
        if not hits:
            return f"No, I don't see {article(name)}."
        if len(hits) == 1:
            return f"Yes, {self.where(hits[0])}."
        return (f"Yes, I see {count_phrase(name, len(hits))}. "
                f"The closest is {self.where(hits[0])}.")

    def front(self, now):
        dets, err = self._snapshot(now)
        if err:
            return err
        ahead = [d for d in dets if abs(d.bearing) <= self.side_deg
                 and d.dist is not None and d.dist <= self.front_range]
        if not ahead:
            return "I don't see anything in front of me."
        return f"In front of me there is {self.where(ahead[0])}." if len(ahead) == 1 else \
            (f"In front of me I see "
             f"{join_and([count_phrase(k, sum(d.name == k for d in ahead)) for k in dict.fromkeys(d.name for d in ahead)])}. "
             f"The closest is {self.where(ahead[0])}.")


# ======================================================================
# ROS 2 node
# ======================================================================
class VoiceCommandNode(Node):
    def __init__(self):
        super().__init__("voice_command")
        p = self.declare_parameter
        self.model_path = os.path.expanduser(
            p("model_path", "~/models/vosk-model-small-en-us-0.15").value)
        self.audio_input = p("audio_input", True).value        # False = no mic; type commands on /voice/text
        self.device = self.audio_dev("device", "reSpeaker")   # name substring or index
        self.channels = p("channels", 2).value                 # 2-ch USB firmware
        self.asr_channel = p("asr_channel", 1).value           # ch1 = ASR-tuned beam
        self.rate = p("sample_rate", 16000).value
        self.wake_word = p("wake_word", "robot").value
        self.lin = p("linear_speed", 0.2).value                # m/s
        self.ang = p("angular_speed", 0.6).value               # rad/s
        self.default_dur = p("default_duration", 2.0).value    # s
        self.max_dur = p("max_duration", 10.0).value           # s, safety cap
        # --- dialogue / TTS ---
        self.tts_enabled = p("tts_enabled", True).value
        self.voice_path = os.path.expanduser(
            p("voice_path", "~/models/piper/en_US-lessac-medium.onnx").value)
        self.out_device = self.audio_dev("output_device", "reSpeaker")  # play via XVF3800 for AEC
        self.out_rate = p("output_rate", 16000).value
        self.out_channels = p("output_channels", 2).value
        self.tts_volume = p("tts_volume", 1.0).value
        self.tts_speed = p("tts_length_scale", 1.0).value      # >1 = slower speech
        self.confirm_over_m = p("confirm_over_meters", 3.0).value  # ask yes/no above this
        self.answer_timeout = p("answer_timeout", 6.0).value   # s to answer a question
        self.announce_done = p("announce_done", False).value
        self.echo_guard = p("echo_guard", 0.4).value           # s to ignore audio after speaking

        # --- vision (OAK-D Lite via depthai_ros_driver, spatial NN) ---
        self.det_topic = p("detections_topic", "/oak/nn/spatial_detections").value
        self.labels_file = p("labels_file", "").value          # "" = built-in COCO list
        self.x_right = p("camera_x_right", True).value         # False if +x points left
        self.describer = Describer(
            min_score=p("min_score", 0.5).value,
            max_age=p("detection_max_age", 1.5).value,
            front_range=p("front_range_m", 3.0).value)
        try:
            self.labels = load_labels(self.labels_file)
        except Exception as e:
            self.get_logger().error(f"labels_file unusable ({e}); using built-in list")
            self.labels = DEFAULT_LABELS
        if Detection3DArray is not None:
            self.create_subscription(Detection3DArray, self.det_topic,
                                     self.detections_cb, qos_profile_sensor_data)
        else:
            self.get_logger().warn("vision_msgs not installed; camera questions disabled")

        self.cmd_pub = self.create_publisher(Twist, "cmd_vel", 10)
        self.heard_pub = self.create_publisher(String, "voice/heard", 10)
        self.status_pub = self.create_publisher(String, "voice/status", 10)
        self.create_subscription(String, "voice/say", lambda m: self.speak(m.data), 10)
        self.create_subscription(String, "voice/text", self.text_cb, 10)   # typed commands

        self.lock = threading.Lock()
        self.active_twist = Twist()
        self.until = 0.0
        self.moving = False
        self.pending = None            # Plan awaiting an answer
        self.pending_kind = ""         # "direction" | "turn_direction" | "confirm"
        self.pending_expires = 0.0
        self.quiet_until = 0.0
        self.create_timer(0.1, self.motion_tick)               # 10 Hz command stream

        self.speaker = SilentSpeaker()
        if self.tts_enabled:
            try:
                self.speaker = Speaker(self.get_logger(), self.voice_path, self.out_device,
                                       self.out_rate, self.out_channels,
                                       self.tts_volume, self.tts_speed)
                self.get_logger().info(f"Piper voice loaded from {self.voice_path}")
            except Exception as e:
                self.get_logger().error(f"Piper unavailable ({e}); continuing without speech")

        self.stream = None
        self.rec = None
        self.running = True
        if self.audio_input:
            SetLogLevel(-1)
            self.get_logger().info(f"Loading Vosk model from {self.model_path}")
            model = Model(self.model_path)
            grammar = json.dumps(VOCAB + ["[unk]"])                # restrict to command words
            self.rec = KaldiRecognizer(model, self.rate, grammar)

            self.audio_q = queue.Queue(maxsize=50)
            self.running = True
            self.stream = sd.InputStream(
                device=self.device, channels=self.channels, samplerate=self.rate,
                dtype="int32", blocksize=4000, callback=self.audio_cb)
            self.stream.start()
            threading.Thread(target=self.asr_loop, daemon=True).start()
            self.get_logger().info("Listening...")
        else:
            self.get_logger().info("audio_input is false: type commands with "
                                   "ros2 topic pub --once /voice/text std_msgs/String \"{data: 'robot what do you see'}\"")
        self.speak("Ready.")

    def audio_dev(self, name, default):
        """Audio device: a name substring ("reSpeaker") or a PortAudio index (1)."""
        v = self.declare_parameter(name, default, ParameterDescriptor(dynamic_typing=True)).value
        return int(v) if isinstance(v, str) and v.strip().isdigit() else v

    def text_cb(self, msg):
        text = msg.data.lower().strip()
        if text:
            self.heard_pub.publish(String(data=text))
            self.on_text(text, during_speech=self.speaker.speaking.is_set())

    # ---------- speech out ----------
    def speak(self, text, interrupt=False):
        self.get_logger().info(f'say: "{text}"')
        self.speaker.say(text, interrupt=interrupt)

    # ---------- audio in ----------
    def audio_cb(self, indata, frames, t, status):
        if status:
            self.get_logger().warn(str(status), throttle_duration_sec=5.0)
        try:
            self.audio_q.put_nowait(indata[:, self.asr_channel].copy())
        except queue.Full:
            pass  # drop rather than lag behind real time

    def asr_loop(self):
        was_speaking = False
        while self.running:
            try:
                block = self.audio_q.get(timeout=0.5)
            except queue.Empty:
                continue
            speaking = self.speaker.speaking.is_set()
            if was_speaking and not speaking:
                # Flush whatever the mic caught of our own voice, then pause briefly.
                self.rec.Reset()
                self.quiet_until = time.monotonic() + self.echo_guard
            was_speaking = speaking
            if not speaking and time.monotonic() < self.quiet_until:
                continue

            pcm16 = (block >> 16).astype(np.int16).tobytes()   # 32-bit -> 16-bit for Vosk
            if self.rec.AcceptWaveform(pcm16):
                text = json.loads(self.rec.Result()).get("text", "").strip()
                if text and text != "[unk]":
                    self.heard_pub.publish(String(data=text))
                    self.on_text(text, during_speech=speaking)
            else:
                # Fast path: "stop" from the partial result, even while the robot talks.
                partial = json.loads(self.rec.PartialResult()).get("partial", "")
                if STOP_WORDS & set(partial.split()):
                    self.stop("partial: " + partial)
                    self.rec.Reset()

    # ---------- dialogue ----------
    def on_text(self, text, during_speech=False):
        tokens = [t for t in text.split() if t != "[unk]"]
        if STOP_WORDS & set(tokens):
            return self.stop(text)
        if during_speech:
            return  # only "stop" may interrupt the robot (avoids reacting to its own voice)

        if self.pending and time.monotonic() > self.pending_expires:
            self.clear_pending()
        if self.pending:
            return self.on_answer(tokens, text)

        if self.wake_word:
            if self.wake_word not in tokens:
                return
            tokens = tokens[tokens.index(self.wake_word) + 1:]
        if self.try_vision(tokens):
            return
        self.execute_or_ask(self.parse(tokens), text)

    # ---------- vision ----------
    def detections_cb(self, msg):
        dets = []
        for d in msg.detections:
            det = self.to_det(d)
            if det:
                dets.append(det)
        self.describer.update(dets, time.monotonic())

    def to_det(self, d):
        if not d.results:
            return None
        res = d.results[0]
        hyp = getattr(res, "hypothesis", res)            # vision_msgs 4.x vs 3.x layouts
        cid = getattr(hyp, "class_id", None)
        if cid is None:
            cid = getattr(hyp, "id", None)
        try:
            idx = int(cid)
            if not 0 <= idx < len(self.labels):
                return None                              # unknown class id: don't announce it
            raw = self.labels[idx]
        except (TypeError, ValueError):
            raw = str(cid)
        if raw == "background":
            return None
        name = FRIENDLY.get(raw, raw)
        # depthai driver: 3D position (meters, camera optical frame) is results[0].pose.pose;
        # bbox.center is in pixels. Older layouts put the position in bbox.center.
        pose = getattr(getattr(res, "pose", None), "pose", None)
        pos = pose.position if pose is not None else d.bbox.center.position
        dist, bearing = None, 0.0
        if math.isfinite(pos.z) and pos.z > 0.05:        # zero/NaN depth = no valid reading
            dist = math.sqrt(pos.x ** 2 + pos.y ** 2 + pos.z ** 2)
            bearing = math.degrees(math.atan2(pos.x if self.x_right else -pos.x, pos.z))
        return Det(name, float(getattr(hyp, "score", 1.0)), dist, bearing)

    def try_vision(self, words_list):
        """Handle 'what do you see', 'how many people', 'is there a chair', ... """
        words = set(words_list)
        name = next((VISION_NAMES[t] for t in words_list if t in VISION_NAMES), None)
        now = time.monotonic()
        if "how" in words and "many" in words:
            reply = self.describer.count(name, now)
        elif "describe" in words or "around" in words or (
                "what" in words and words & {"see", "front", "ahead", "is"}):
            reply = (self.describer.front(now) if words & {"front", "ahead"}
                     else self.describer.describe(now))
        elif words & {"find", "look"} or ("is" in words and "there" in words):
            if name:
                reply = self.describer.find(name, now)
            elif "look" in words:
                reply = self.describer.describe(now)
            else:
                reply = "Find what? Say an object, like chair or person."
        else:
            return False
        self.status_pub.publish(String(data=f"vision: {reply}"))
        self.speak(reply)
        return True

    def on_answer(self, tokens, text):
        kind, plan = self.pending_kind, self.pending
        if self.wake_word and self.wake_word in tokens:
            # User started a new command instead of answering.
            self.clear_pending()
            return self.on_text(text)
        words = set(tokens)
        if words & NO:
            self.clear_pending()
            return self.speak("Okay, cancelled.")
        if kind == "confirm":
            if words & YES:
                self.clear_pending()
                return self.start(plan, "Going.")
            return self.speak("Please say yes or no.")
        # A missing direction: merge the answer with the original words and re-parse.
        if kind == "turn_direction" and not words & {"left", "right"}:
            return self.speak("Left or right?")
        if kind == "direction" and not words & (FORWARD | BACKWARD | {"left", "right"}):
            return self.speak("Forward, back, left, or right?")
        self.clear_pending()
        self.execute_or_ask(self.parse(plan.tokens + tokens), text)

    def execute_or_ask(self, plan, text):
        if plan.question and not plan.awaiting:          # "didn't catch that"
            return self.speak(plan.question)
        if plan.question:
            return self.ask(plan, plan.awaiting, plan.question)
        if plan.distance > self.confirm_over_m or plan.capped:
            return self.ask(plan, "confirm", f"{plan.spoken} Say yes to confirm.")
        self.start(plan, plan.spoken)

    def ask(self, plan, kind, question):
        with self.lock:
            self.pending, self.pending_kind = plan, kind
            # Clock starts after the question has been spoken (~0.08 s per character).
            self.pending_expires = time.monotonic() + len(question) * 0.08 + self.answer_timeout
        self.status_pub.publish(String(data=f"asking ({kind}): {question}"))
        self.speak(question)

    def clear_pending(self):
        with self.lock:
            self.pending, self.pending_kind = None, ""

    def parse(self, tokens):
        plan = Plan(tokens=list(tokens))
        words = set(tokens)
        n = parse_number(tokens)
        if words & (FORWARD | BACKWARD):
            back = bool(words & BACKWARD)
            plan.twist.linear.x = (-1.0 if back else 1.0) * self.lin
            label = "Backing up" if back else "Forward"
            if n and words & {"meter", "meters"}:
                plan.duration, plan.distance = n / self.lin, float(n)
                plan.spoken = f"{label} {plural(n, 'meter')}."
            elif n:
                plan.duration = float(n)
                plan.spoken = f"{label} for {plural(n, 'second')}."
                plan.distance = n * self.lin
            else:
                plan.duration = self.default_dur
                plan.spoken = f"{label}."
        elif words & {"left", "right"}:
            left = "left" in words
            plan.twist.angular.z = (1.0 if left else -1.0) * self.ang  # REP-103: +z = left
            side = "left" if left else "right"
            if n and words & {"degree", "degrees"}:
                plan.duration = math.radians(n) / self.ang
                plan.spoken = f"Turning {side} {plural(n, 'degree')}."
            elif n:
                plan.duration = float(n)
                plan.spoken = f"Turning {side} for {plural(n, 'second')}."
            else:
                plan.duration = math.radians(90) / self.ang
                plan.spoken = f"Turning {side} ninety degrees."
        elif words & {"turn", "rotate"}:
            plan.question, plan.awaiting = "Left or right?", "turn_direction"
        elif not tokens or words & {"go", "move", "drive"} or n:
            plan.question = "Which way? Forward, back, left, or right?"
            plan.awaiting = "direction"
        else:
            plan.question, plan.awaiting = "Sorry, I didn't catch that.", ""

        if plan.duration > self.max_dur:
            plan.duration, plan.capped = self.max_dur, True
            plan.spoken = plan.spoken.rstrip(".") + f", limited to {plural(self.max_dur, 'second')}."
        return plan

    def start(self, plan, spoken):
        with self.lock:
            self.active_twist = plan.twist
            self.until, self.moving = time.monotonic() + plan.duration, True
        msg = (f"{' '.join(plan.tokens)} -> vx={plan.twist.linear.x:.2f} "
               f"wz={plan.twist.angular.z:.2f} for {plan.duration:.1f}s")
        self.get_logger().info(msg)
        self.status_pub.publish(String(data=msg))
        self.speak(spoken)

    def stop(self, why):
        with self.lock:
            was_active = self.moving or self.pending is not None
            self.until, self.moving = 0.0, False
            self.pending, self.pending_kind = None, ""
        self.cmd_pub.publish(Twist())
        self.status_pub.publish(String(data=f"STOP ({why})"))
        self.get_logger().warn(f"STOP ({why})")
        # Cut off whatever the robot was saying; only acknowledge if something changed,
        # so a repeated "stop stop stop" doesn't produce a stream of replies.
        self.speaker.cancel()
        if was_active:
            self.speak("Stopped.")

    # ---------- motion ----------
    def motion_tick(self):
        finished = False
        with self.lock:
            if time.monotonic() < self.until:
                self.cmd_pub.publish(self.active_twist)
            elif self.moving:
                self.moving = False
                self.cmd_pub.publish(Twist())                    # explicit zero at end
                finished = True
        if finished and self.announce_done:
            self.speak("Done.")

    def destroy_node(self):
        self.running = False
        self.cmd_pub.publish(Twist())
        self.speaker.cancel()
        if self.stream is not None:
            self.stream.stop()
            self.stream.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = VoiceCommandNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
