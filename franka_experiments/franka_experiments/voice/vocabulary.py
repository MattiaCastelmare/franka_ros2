"""What the voice commander hears and says: config/voice_commander.yaml (Vocabulary), the parser of a
transcription into commands, the filters of what the ASR heard, and the phrases."""

from __future__ import annotations

import difflib
import os
import re
from dataclasses import dataclass
from typing import Dict, Iterable, List, Optional, Tuple

from franka_experiments.voice.franka_stop import REASONS


#: Command actions and how many arguments each takes, in execution order within an utterance
_ACTION_ARGS = {'shutdown': 0, 'end': 0, 'pause': 0, 'defaults': 0, 'set': 2, 'goto': 1,
                'collab': 0, 'connect': 0, 'forget': 0, 'mark': 0, 'status': 0, 'resume': 0,
                'start': 0}
_ACTION_ORDER = {action: i for i, action in enumerate(_ACTION_ARGS)}
#: what still gets through over the node's own voice
_OVERLAP_ACTIONS = ('shutdown', 'end', 'pause')
# what an utterance Whisper is unsure of may still do: hold the arm, nothing that moves it
_UNSURE_ACTIONS = ('pause',)
VOCABULARY_FILE = 'voice_commander.yaml'
TAUGHT_MIN_POINTS = 3       # utils/taught_path.MIN_POINTS (not imported: this part has no ROS/numpy deps)


def _text(value) -> str:
    """A yaml scalar as the launch writes it (True → 'true')."""
    if isinstance(value, bool):
        return 'true' if value else 'false'
    return '' if value is None else str(value)


def vocabulary_path() -> str:
    """config/voice_commander.yaml: the installed one, else the source tree's (tests)."""
    try:
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory('franka_experiments'),
                            'config', VOCABULARY_FILE)
        if os.path.exists(path):
            return path
    except Exception:  # noqa: BLE001 - not installed: the source tree
        pass
    return os.path.normpath(os.path.join(os.path.dirname(__file__), '..', '..', 'config',
                                         VOCABULARY_FILE))


@dataclass
class Vocabulary:
    """config/voice_commander.yaml, checked: what the node hears and says, and its parameters."""

    node: Dict[str, object]
    voice_keys: List[str]                            # launch args chosen by voice, in order
    choose: Dict[str, str]                           # launch arg → what to say to choose it
    defaults: Dict[str, str]                         # "franka default": launch arg → value
    fixed: Dict[str, Dict[str, str]]                 # mode → launch args always passed
    keywords: Dict[str, Tuple[str, ...]]             # word → (action, *args)
    alone: Dict[str, Tuple[str, ...]]                # word → command, only as the whole command
    fuzzy_cutoff: float
    wake_required: bool
    wake_words: Tuple[str, ...]                      # the wake word first, then its aliases
    wake_exempt: Tuple[str, ...]                     # actions accepted without the wake word
    negations: frozenset
    negated: Dict[Tuple[str, str], str]              # (arg, value said) → value set
    mode_phrases: Dict[str, str]
    unknown_mode: str
    setting_phrases: Dict[Tuple[str, str], str]
    phrases: Dict[str, str]
    quick: Tuple[str, ...] = ()                      # phrases synthesised at startup (keys of phrases)

    @classmethod
    def load(cls, path: str = '') -> 'Vocabulary':
        import yaml
        path = path or vocabulary_path()
        with open(path, encoding='utf-8') as fh:
            raw = yaml.safe_load(fh)
        voice_keys = [_text(k).lower() for k in raw['launch']]
        defaults = {_text(k).lower(): _text(v).lower() for k, v in (raw.get('defaults') or {}).items()}
        if defaults and set(defaults) != set(voice_keys):
            raise ValueError(f'{path}: defaults needs exactly the launch: arguments {voice_keys}, '
                             f'has {sorted(defaults)}')
        def commands(table):
            out = {}
            for word, cmd in (table or {}).items():
                cmd = tuple(_text(c).lower() for c in cmd)
                if cmd[0] not in _ACTION_ARGS or len(cmd) != 1 + _ACTION_ARGS[cmd[0]]:
                    raise ValueError(f"{path}: keyword '{word}': {list(cmd)} is not one of "
                                     f"{[f'{a} + {n} args' for a, n in _ACTION_ARGS.items()]}")
                if cmd[0] == 'set' and cmd[1] not in voice_keys:
                    raise ValueError(f"{path}: keyword '{word}' sets '{cmd[1]}', not in launch:")
                out[_text(word).lower()] = cmd
            return out
        keywords = commands(raw['keywords'])
        alone = commands(raw.get('alone'))
        wake = raw.get('wake') or {}
        wake_exempt = tuple(_text(a).lower() for a in wake.get('exempt') or [])
        if not set(wake_exempt) <= set(_ACTION_ARGS):
            raise ValueError(f'{path}: wake.exempt {list(wake_exempt)}: actions are '
                             f'{list(_ACTION_ARGS)}')
        if wake.get('required') and not wake.get('words'):
            raise ValueError(f'{path}: wake.required needs wake.words')
        phrases = raw['phrases']
        choose = {_text(k).lower(): _text(v) for k, v in (phrases.get('choose') or {}).items()}
        if set(choose) != set(voice_keys):
            raise ValueError(f'{path}: phrases.choose needs exactly the launch: arguments '
                             f'{voice_keys}, has {sorted(choose)}')
        triples = lambda rows: {(_text(a).lower(), _text(b).lower()): _text(c)  # noqa: E731
                                for a, b, c in rows}
        return cls(
            node=dict(raw['node']),
            voice_keys=voice_keys,
            choose=choose,
            defaults=defaults,
            fixed={_text(mode): {_text(k): _text(v) for k, v in (args or {}).items()}
                   for mode, args in (raw.get('fixed') or {}).items()},
            keywords=keywords,
            alone=alone,
            fuzzy_cutoff=float(raw.get('fuzzy_cutoff', 0.8)),
            wake_required=bool(wake.get('required', False)),
            wake_words=tuple(dict.fromkeys(_text(w).lower() for w in wake.get('words') or [])),
            wake_exempt=wake_exempt,
            negations=frozenset(_text(w).lower() for w in raw['negation']['words']),
            negated=triples(raw['negation']['inverse']),
            mode_phrases={_text(k): _text(v) for k, v in phrases['modes'].items()},
            unknown_mode=_text(phrases['unknown_mode']),
            setting_phrases=triples(phrases['settings']),
            phrases={_text(k): _text(v) for k, v in phrases['messages'].items()},
            quick=tuple(_text(k) for k in phrases.get('quick') or ()),
        )


VOCAB = Vocabulary.load()
VOICE_KEYS = tuple(VOCAB.voice_keys)
PHRASES = VOCAB.phrases
_KEYWORDS = VOCAB.keywords
_NEGATED = VOCAB.negated
_NEGATIONS = VOCAB.negations
_FUZZY_CUTOFF = VOCAB.fuzzy_cutoff


def _match(token: str) -> Optional[str]:
    """The keyword *token* is, allowing for small ASR misspellings ('filters', 'stopp')."""
    if token in _KEYWORDS:
        return token
    if len(token) < 3:
        return None
    best = difflib.get_close_matches(token, _KEYWORDS.keys(), n=1, cutoff=_FUZZY_CUTOFF)
    return best[0] if best else None


def _sounds(token: str) -> str:
    """How a word sounds, roughly: the spellings Whisper used for "kuka" on the robot 25/11/2026
    ("cook a", "cooka", "cuca") all become "kuka"."""
    for a, b in (('ck', 'k'), ('c', 'k'), ('q', 'k'), ('oo', 'u'), ('ou', 'u')):
        token = token.replace(a, b)
    return token


def _is_wake(token: str) -> bool:
    if token in VOCAB.wake_words:
        return True
    if len(token) >= 3 and difflib.get_close_matches(token, VOCAB.wake_words, n=1,
                                                     cutoff=_FUZZY_CUTOFF):
        return True
    # by sound, 4 letters at least: "cook" ("kuk") alone stays a word
    sound = _sounds(token)
    return len(sound) >= 4 and bool(difflib.get_close_matches(
        sound, [_sounds(w) for w in VOCAB.wake_words], n=1, cutoff=_FUZZY_CUTOFF))


def wake_split(tokens: List[str]) -> Optional[int]:
    """Index of the first token after the wake word (two tokens joined count: "ku ka"), or None."""
    for i, token in enumerate(tokens):
        if _is_wake(token):
            return i + 1
        if i + 1 < len(tokens) and _is_wake(token + tokens[i + 1]):
            return i + 2
    return None


def _words(text: str) -> List[str]:
    return re.sub(r"[^a-z]+", ' ', text.lower().replace("'", '')).split()


def prompt_echo(text: str, prompt: str) -> bool:
    """Whisper writing its prompt back: on unclear sound (a far voice, a noise, the node's own
    voice) it repeats the text it was given as said before. An utterance made only of the
    prompt's words is that ("Kuka, pause. Kuka, pause." with the old prompt, 26/11/2026)."""
    words, known = _words(text), set(_words(prompt))
    return bool(words) and bool(known) and set(words) <= known


def short_command(text: str, max_words: int = 3) -> bool:
    """A command said on its own: the wake word among the first three words ("ok kuka", and
    "This is Kuka Collab.": Whisper put its prompt's start before it, 27/11/2026), then at most
    max_words words ("Kuka collab.", "Kuka cbf circle"), not a sentence that mentions it."""
    tokens = _words(text)
    start = wake_split(tokens)
    return start is not None and start <= 3 and len(tokens) - start <= max_words


def asr_sure(text: str, logprob: float, min_logprob: float, min_logprob_short: float) -> bool:
    """Whisper sure enough of the utterance: its mean log-probability over min_logprob, or over
    the lower min_logprob_short for a short command (26/11/2026: "Kuka collab." came at -0.57 to
    -0.69 and was dropped 7 times; the talk around it that named a command was long)."""
    return logprob >= min_logprob or (logprob >= min_logprob_short and short_command(text))


def echo_of(text: str, phrases, min_share: float = 0.5) -> bool:
    """The node's own phrase heard back: at least min_share of the words are in one of the phrases
    it just said ("Too far, I'm going to work first." for "Too far, going to work first.")."""
    words = _words(text)
    return not words or any(
        sum(w in known for w in words) >= min_share * len(words)
        for known in (set(_words(phrase)) for phrase in phrases))


def operator_over_voice(text: str, snr_db: Optional[float], min_snr_db: float, phrases) -> bool:
    """A command (wake word, Whisper sure: checked before) heard over the node's voice or its echo
    tail that is the operator's, not the node's: louder than its echo and not one of its phrases.
    27/11/2026: 7 commands said right after a short reply ("Set.", "At home.") were dropped,
    Kuka start x3, default, go work, tracking, circle, at 13-20 dB; the node's voice came back at
    6-12 dB, once as "Kuka status" at 9 dB over "Running. Real robot, circle..."."""
    return snr_db is not None and snr_db >= min_snr_db and not echo_of(text, phrases)


def parse_commands(text: str, wake: Optional[bool] = None) -> List[Tuple[str, ...]]:
    """Commands in a transcription, in execution order: shutdown, pause, mode changes, pose, status,
    start.

    wake (default: the yaml's wake.required): only the words after the wake word count; without
    it, only the wake.exempt actions.

    Mode changes keep the order they were said in (the last one wins); "no"/"without"/... one
    word before a mode keyword, or two with no other keyword in between, inverts it, and drops
    a pose ("don't go home"). Of two poses the last one said wins. Two words written apart by
    the ASR are tried joined too ("check point"). A word of `alone` ("and") counts only as the
    whole command after the wake word.
    """
    tokens = re.sub(r"[^a-z]+", ' ', text.lower().replace("'", '')).split()
    if VOCAB.wake_required if wake is None else wake:
        start = wake_split(tokens)
        if start is None:
            return [c for c in _parse_tokens(tokens) if c[0] in VOCAB.wake_exempt]
        tokens = tokens[start:]
        if len(tokens) == 1 and tokens[0] in VOCAB.alone:      # "franka and": the whole command
            return [VOCAB.alone[tokens[0]]]
    return _parse_tokens(tokens)


def _parse_tokens(tokens: List[str]) -> List[Tuple[str, ...]]:
    found: List[Tuple[int, Tuple[str, ...]]] = []
    i = 0
    while i < len(tokens):
        word, width = _match(tokens[i]), 1
        if (word is None and i + 1 < len(tokens) and tokens[i] not in _NEGATIONS
                and _match(tokens[i + 1]) is None):
            word = _match(tokens[i] + tokens[i + 1])
            width = 2 if word else 1
        if word is not None:
            cmd = _KEYWORDS[word]
            negated = (i >= 1 and tokens[i - 1] in _NEGATIONS) or (
                i >= 2 and tokens[i - 2] in _NEGATIONS and _match(tokens[i - 1]) is None)
            if cmd[0] == 'set' and negated:
                inverse = _NEGATED.get(cmd[1:])
                cmd = ('set', cmd[1], inverse) if inverse else None
            elif cmd[0] == 'goto' and negated:
                cmd = None
            if cmd is not None:
                found.append((len(found), cmd))
        i += width
    found.sort(key=lambda item: (_ACTION_ORDER[item[1][0]], item[0]))
    commands: List[Tuple[str, ...]] = []
    gotos = [cmd for _, cmd in found if cmd[0] == 'goto']
    for _, cmd in found:
        if cmd[0] != 'set' and cmd in commands:
            continue
        if cmd[0] == 'goto' and cmd != gotos[-1]:
            continue
        commands.append(cmd)
    return commands


# ============================================================================
# Phrases
# ============================================================================

def setting_phrase(key: str, value: str) -> str:
    return VOCAB.setting_phrases.get((key, value), f"{key.replace('_', ' ')} {value}")


def _sentence(text: str) -> str:
    return text[:1].upper() + text[1:]


def mode_phrase(mode: str) -> str:
    if not mode:
        return ''
    return VOCAB.mode_phrases.get(mode, VOCAB.unknown_mode.format(mode=mode))


def announcement(args: Dict[str, str]) -> str:
    """The mode, then the launch arguments chosen so far by name, in the yaml's order, as one
    sentence ("Simulation, pick and place, MPC, filter, tracking."): commas, not full stops,
    which Kokoro reads as long pauses."""
    names = [setting_phrase(key, args[key]) for key in VOCAB.voice_keys if args.get(key)]
    parts = [p for p in [mode_phrase(args.get('mode', ''))] + names if p]
    return _sentence(', '.join(parts)) + '.' if parts else ''


def ready_phrase(args: Dict[str, str], failed: Iterable[str] = ()) -> str:
    """At startup: "Real robot, ready.", or what failed instead of "ready": "Real robot, camera
    not ready." (the table on the terminal has the details)."""
    failed = list(failed)
    head = announcement(args).rstrip('.')
    said = (PHRASES['checks_failed'].format(names=' and '.join(failed)) if failed
            else PHRASES['ready'])
    return f'{head}, {said[:1].lower()}{said[1:]}' if head else said


def startup_phrases(args: Dict[str, str], poses: Iterable[str]) -> List[str]:
    """The phrases to synthesise at startup, in this order: the startup phrase, the answers to the usual commands,
    the FR3 stop reasons said after "Robot halted." (voice/franka_stop.py)."""
    out = [ready_phrase(args)]
    for key in VOCAB.quick:
        template = PHRASES.get(key, '')
        names = re.findall(r'\{(\w+)\}', template)
        if not names:
            out.append(_sentence(template))
        elif names == ['pose']:
            out += [_sentence(template.format(pose=pose)) for pose in poses]
    for _needle, _key, spoken, _terminal in REASONS:
        for key in ('robot_halted_reason', 'robot_halted_only'):
            out.append(_sentence(PHRASES[key].format(reason=spoken)))
    return [t for t in dict.fromkeys(out) if t]


def missing_phrase(missing: List[str]) -> str:
    """What to say for the launch arguments not chosen yet ("Say nominal or MPC, …")."""
    return PHRASES['missing'].format(choices=', '.join(VOCAB.choose[k] for k in missing))
