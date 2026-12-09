"""Voice command parsing, without ROS: wake words, intents, poses, hands, gestures and the robot's sentences
(used by nodes/voice_commands.py; tested in test/test_voice_commands.py)."""
import re

# Wake-word spellings: "franka" and "hey robot" as the recognisers write them (1/12/2026, the FR3: the KUKA's list was "kuka" and
# its mishearings; "robot" and its mishearings stay the same).
NAME = (r'(?:robot|robots|robo|robert|roberts|rabbit|rabbits|robott|robbot|arab|arob|arobot'
        r'|franka|frankа|franca|franco|frank|franks|frankie|franky|franck|francka|frunka|fronka|branka|blanka|planka|franca\'s)')
# "hey robot" anywhere, or the name alone within the first three words ("Okay so Kooka grasp").
WAKE = r'(?:\b(?:hey|hay|hi|hello|ok|okay|ehi|eh|hei)\s+' + NAME + r'\b|^(?:\w+\s+){0,2}' + NAME + r'\b)'
INTENTS = [  # the first that matches
    # The user's verdict on the LAST grasp ("no grasp" / "bad grasp" / "good grasp"), over the robot's own; checked before
    # every other intent, it moves nothing.
    ('label_bad', r'\b(no|bad|wrong|failed|missed) (grasp|grasped|grab|grabbed|take|taken)\b|\bgrasp (failed|wrong|bad|no)\b|\bnot (taken|held)\b'),
    ('label_good', r'\b(good|nice|great|correct|yes) (grasp|grasped|grab|take|taken)\b|\bgrasp (ok|okay|good|yes)\b|\b(it s|its) (taken|held)\b'),
    # "kuka, gestures" / "gestures off": the thumb-up / fist start-stop commands (and the tracker's hand model). Off at start.
    ('gestures_off', r'\b(no|without|disable|turn off|switch off) (the )?(gesture|gestures|jester|jesters)\b|\b(gesture|gestures) (off|out)\b'),
    # "kuka, gesture" = GESTURE mode (follow/gesture.py); the thumb-up / fist commands via "thumb gestures" / "gestures on".
    ('gestures_on', r'\b(thumb|thumbs) (gesture|gestures|up)\b|\b(gesture|gestures) on\b'),
    ('gesture', r'\b(gesture|gestures|gesture mode|jester|jesters|gestured)\b'),
    # 27/11 "kuka, inspect there" = over the spot the index finger points at (follow/inspect.py)
    ('inspect', r'\b(inspect|inspects|inspected|inspection|inspector)\b'),
    ('status', r'\b(what are you doing|what is your (state|status)|status|state|mode|modality|what mode|which mode)\b'),  # 11/11: "franka, mode"
    ('no', r'\b((say|said|says|see|sea|so|si|set) ?(no|now|know)|sino|seno|saino|shake (your )?head|shake)\b'),  # 11/11 lab: "Who can see no?", "Kuga Sino"  # 11/11: the head shake of an offer out of reach
    ('pose', r'\b(work|candle|handover|hand over|handle|kendo|candles|kindle)\b'),  # "Kooka book handle" = go candle (11/11)
     # Named poses (pose_server); a "come" ending the utterance is home.
    ('home', r'\b(go home|go back|come back|home|rest|park)\b|\bcome\W*$'),
    ('grasp_off', r"\b(stop|do not|don t|dont|no more|not)\b.*\b(grasp|grasping|grab|grabbing|take|taking|pick|picking)\b"),
    ('stop', r"\b(stop|halt|freeze|wait|stay|pause|do not move|don t move|dont move|enough)\b"),
    ('resume', r'\b(continue|resume|go on|carry on)\b'),  # 11/11 lab: not "again" ("Again, turn the signal." started the follow)
    ('give', r'\b(give|hand it|pass it|pass me|hand me|return it|bring it|let go|release)\b'),
    ('grasp', r'\b(grasp|grasping|grasped|grasps|gras|grass|gasp|ras|rasp|giraffe|giraffes|graph|brass|blast|flask|glass|crass|grab|crisp|rasp|girasp|take|pick|hand ?over|get it|get this|hold this)\b'),  # 20/11: no 'catch' ('catch you later' = grasp)  # 11/11 lab: Moonshine's grasp
    ('follow', r'\b(follow|following|followed|follows|track|furlough|folo|follo|falo|fallo|holo|hollow|fondo)\b'),  # 13/11: not "come" (it was "home")  # 12/11 lab: "Kooka, Furlough.", "Kuka folo", "Coca holo"
    ('hand', r'\b(left|last|right)\b|\b(any|either|both|nearest|closest) hands?\b'),
]
SAY = {'follow': 'Following your hand.', 'grasp': 'Okay, I will take it.', 'grasp_off': 'Okay, I will not take it.',
       'give': 'Okay, I will give it to you.', 'stop': 'Stopping.', 'home': 'Going home.',
       'inspect': 'Point at it with your index finger.'}
PHASE_SAY = {'HOME': 'I am waiting at home.', 'CONFIRM': 'I am looking at your hand.', 'FOLLOW': 'I am following your hand.',
             'HOLD': 'I am waiting for your hand.', 'DESCEND': 'I am taking the object.', 'PUSH': 'I am taking the object.',
             'GRIP': 'I am taking the object.', 'LIFT': 'I have the object.', 'RETURN': 'I am going back home.',
             'OFFER': 'I am giving you the object.', 'PRESENT': 'You can take the object.', 'STOP': 'I am stopped.'}
# No 'Got it.' at the LIFT: the follow node's verdict (/handover/grasp_result) says it (on_result).
EVENTS = {'SHAKE': 'Please come closer.',  # spoken when the phase starts (11/11: no 'Here you are.')
          'OFFER': 'Giving you the object.', 'RELEASED': 'Released.'}  # 11/11: the give after a grasp
# What can be said while a task runs, said after the phase sentence (both prepared by voice_speech).
GUIDE = {'follow': 'Say stop, or grasp.', 'grasp_object': 'Say stop, or give me.', 'other': 'Only stop now.', 'no': 'Say stop first, then no.'}
GUIDE_FIXED = ['I am moving. Wait, or say stop.', 'Gesture mode. Close your hand, or say stop.']
QUIET = set()  # 11/11 lab: everything said to kuka gets an answer; only the '... reached.' stay silent without the param chatty


STOP_SOUND = r'(stop|stopp|stock|stuck|stob|stap|stup|halt|freeze)'
FILLER = {'ok', 'okay', 'please', 'now', 'so', 'and', 'um', 'uh', 'a', 'the', 'then', 'to', 'yes', 'well'}


def normalise(text):
    t = re.sub(r'\s+', ' ', re.sub(r"[^a-z0-9 ]", ' ', text.lower().replace("'", ' '))).strip()
    return re.sub(r'(?<=[a-z])stop\b', ' stop', t)  # 11/11 lab: "kuka stop" written as "Mukastop": stop is the safe side


def side_of(text):
    """The hand named in a normalised command text: 'left' | 'right' | 'auto' | None."""
    if re.search(r'\b(any|either|both|nearest|closest) hands?\b', text):
        return 'auto'
    m = re.search(r'\b(left|last|right)\b', text)  # 11/11 lab test: "Last hand"
    return None if m is None else ('left' if m.group(1) == 'last' else m.group(1))


def pose_of(text):
    """The named pose in "go home | go work | go candle | go handover" (config/poses.yaml), or None."""
    m = re.search(r'\b(home|work|candle|handover|hand over|handle|kendo|candles|kindle)\b', text)  # "Hook up and go, Kendo."
    return None if m is None else {'hand over': 'handover', 'handle': 'candle', 'kendo': 'candle', 'candles': 'candle',
                                   'kindle': 'candle'}.get(m.group(1), m.group(1))


def gesture_command(event, task_on):
    """A held gesture -> 'start' | 'stop' | None (11/11 evening, the user): THUMB UP starts the task (the last one asked, follow
    or grasp) when none is running; a raised FIST stops, always (also in the middle of a task, also with nothing running)."""
    if event == 'fist':
        return 'stop'
    if event == 'thumbs_up' and not task_on:
        return 'start'
    return None


def intent_of(text):
    """The intent of a normalised command text, or None."""
    for name, pattern in INTENTS:
        if re.search(pattern, text):
            return name
    return None


def split_commands(text, stop_without_wake=True, require_wake=True, bare_commands=True):
    """22/11 (the user, 171304 at 445 s: "Kuka, stop. Kuka, release." did the stop only): an utterance with the name more than once is
    split at each name, the commands done in order. Only when EVERY piece is a command on its own (no wake alone, nothing not
    understood): talk with a name-like word in it ("look at the robot") stays one utterance."""
    ms = list(re.finditer(r'\b' + NAME + r'\b', text, re.IGNORECASE))
    if len(ms) < 2:
        return [text]
    cuts = [0] + [m.start() for m in ms[1:]] + [len(text)]
    segs = [text[a:b].strip(' ,.;') for a, b in zip(cuts, cuts[1:])]
    segs = [x for x in segs if x]
    ok = all(parse(x, False, stop_without_wake, require_wake, bare_commands)[0] not in (None, 'wake', 'unknown') for x in segs)
    return segs if ok and len(segs) > 1 else [text]


def parse(text, awake=False, stop_without_wake=True, require_wake=True, bare_commands=True):
    """(intent | 'wake' | 'unknown' | None, rest). None: not for the robot. awake: the wake words came in the utterance before.
    require_wake false: an utterance of one or two words that is a command ("grasping", "following") counts without the wake words."""
    t = normalise(text)
    # A stop anywhere in an utterance stops, wake words or not (the safe side).
    t = re.sub(r'^sup$', 'stop', t)  # 11/11 lab test: a lone "stop" came out as "Sup"
    # 17/11 calibration: "Kukaseno" (kuka, say no) came as one word: the name glued to the command is split
    t = re.sub(r'\b(franka|franca|frank|franco)(seno|sino|saino|follow|grasp|gras|go|home|work|candle)', r'\1 \2', t)
    # Anything that sounds like stop, also glued to another word, stops: a false stop costs nothing, a missed one can hurt.
    if stop_without_wake and re.search(STOP_SOUND, t) and not re.search(dict(INTENTS)['grasp_off'], t):
        return 'stop', t
    # A short utterance ending in "top" (at most 3 words besides fillers) is a stop; "on top of the table" is not.
    core_ = [w for w in t.split() if w not in FILLER]
    if stop_without_wake and core_ and core_[-1] in ('top', 'tops') and len(core_) <= 3:
        return 'stop', t
    # A short utterance (<= 5 words) starting with "say no" is the head shake without the name too.
    if re.match(r'^(say|said|says) (no|know)\b', t) and len(t.split()) <= 5:
        return 'no', t
    m = re.search(WAKE, t)
    # bare_commands: a command of at most 2 words counts without the name (talk is longer). False with Whisper (which
    # hears the name reliably): the name is needed for everything but stop.
    if (m is None and require_wake and bare_commands and 0 < len(t.split()) <= 2
            and intent_of(t) in ('follow', 'grasp', 'home', 'pose', 'give', 'hand', 'no')):
        return intent_of(t), t
    if m is not None:
        rest = t[m.end():].strip()
        # The name with only filler words ("Kuka, go.") opens the wake window, as the name alone.
        if not rest or set(rest.split()) <= {'go', 'please', 'now', 'ok', 'okay', 'so', 'and', 'the', 'to', 'uh', 'um', 'eh'}:
            return 'wake', ''
        return intent_of(rest) or 'unknown', rest
    if awake and t:
        return intent_of(t) or 'unknown', t
    words = t.split()
    if stop_without_wake and 'stop' in words and (len(words) <= 3 or set(words) <= {'stop', 'it', 'now', 'please', 'robot'}):
        return 'stop', t
    # 11/11 lab: "Okay, go home." (3 words) was dropped: the filler words do not count
    core = [w for w in words if w not in FILLER]
    if not require_wake and 0 < len(core) <= 3 and intent_of(t):
        return intent_of(t), t
    # In a short utterance (<= 5 words) a named pose in its last 3 words counts whatever came before (the name misheard);
    # only the poses, so talk cannot start the following.
    if not require_wake and 3 < len(core) <= 5 and intent_of(' '.join(core[-3:])) in ('pose', 'home', 'no'):
        tail = ' '.join(core[-3:])
        return intent_of(tail), tail
    # Repetitions said as one utterance ("go home go home ...") count only if the utterance is made of commands: the
    # command at least once every 4 words.
    if not require_wake and len(core) > 3:
        found = {intent_of(' '.join(core[i:i + 3])) for i in range(len(core) - 2)} - {None}
        if len(found) == 1:
            intent = found.pop()
            if intent in ('home', 'pose', 'follow', 'grasp', 'no') and len(re.findall(dict(INTENTS)[intent], ' '.join(core))) >= max(2, len(core) / 4):
                return intent, ' '.join(core)
    # A give to a named hand ("give it to my left hand") is specific enough to be taken without the wake words.
    if not require_wake and intent_of(t) in ('give', 'hand') and side_of(t) in ('left', 'right'):
        return intent_of(t), t
    return None, t


class GripperAnnouncer:
    """What to say about the gripper, from the world state (1/12 lab, lab_voice_20261201_105250: the person took the object right
    after a stop; with the hand at the pads the estimator went empty -> object -> empty -> armed -> empty in 10 s, and every change was
    said at once: "I dropped it", "I have the object", "I dropped it", "Gripper ready", the gripper closed all the time).

    A change is said only once the gripper state has stayed the same for stable_s and the palm has been farther than near_m from the
    gripper for clear_s (with the hand at the pads the estimator is not reliable), against the last state said, so a flicker says
    nothing. The object leaving the gripper within give_s of a give (OFFER / PRESENT / RELEASED) is the person taking it: not a drop.
    """
    GIVE = ('OFFER', 'PRESENT', 'RELEASED')
    GRASP = ('DESCEND', 'PUSH', 'GRIP', 'LIFT')

    def __init__(self, stable_s=1.0, clear_s=1.0, armed_clear_s=1.0, near_m=0.30, give_s=6.0):
        # 1/12 (the user): 1 s for every change; a 'Gripper ready.' wrong (the hand at the pads) is corrected when the gripper reads
        # closed again within ready_fix_s
        self.stable_s, self.clear_s, self.armed_clear_s, self.near_m, self.give_s = stable_s, clear_s, armed_clear_s, near_m, give_s
        self.spoken = None                    # the last gripper state said (or taken as known without saying it)
        self.state, self.state_t = None, -1e9
        self.near_t = -1e9                    # last time the palm was near the gripper
        self.give_t = -1e9                    # last time in a give phase
        self.grasp_t = -1e9                   # last time in a grasp phase
        self.left_t = None                    # when the gripper first stopped reading 'closed_object' after it was said
        self.ready_t, self.ready_fix_s = -1e9, 10.0   # when 'Gripper ready.' was said

    def hand(self, now, distance):
        """The palm - gripper distance [m], None when not measured."""
        if distance is not None and distance < self.near_m:
            self.near_t = now

    def update(self, now, gripper, phase, result_kind=None, result_age_s=1e9):
        """The world state's gripper ('armed' | 'closed_empty' | 'closed_object' | 'unknown') and phase. Returns a sentence or None."""
        if phase in self.GIVE:
            self.give_t = now
        if phase in self.GRASP:
            self.grasp_t = now
        if gripper in (None, 'unknown'):
            return None
        if gripper != self.state:
            self.state, self.state_t = gripper, now
        if self.spoken == 'closed_object' and gripper != 'closed_object' and self.left_t is None:
            self.left_t = now
        if gripper == self.spoken and now - self.state_t >= self.stable_s:
            self.left_t = None                # back to the state said: a flicker, forgotten
        if self.spoken is None:               # the first state known: nothing to say about it
            self.spoken = gripper
            return None
        clear = self.armed_clear_s if gripper == 'armed' else self.clear_s
        if gripper == self.spoken or now - self.state_t < self.stable_s or now - self.near_t < clear:
            return None
        old, self.spoken = self.spoken, gripper
        left_t, self.left_t = self.left_t, None
        verdict_said = result_age_s <= 4.0 or now - self.grasp_t <= 4.0   # a grasp's verdict has its own sentence
        if old == 'closed_object' and gripper == 'closed_empty':
            if (left_t is not None and left_t - self.give_t <= self.give_s) or verdict_said:
                return None                   # taken by the person (the give says it), or the grasp verdict said it
            return 'I dropped it. Rearm the gripper.'
        if gripper == 'armed' and old != 'armed':
            self.ready_t = now
            return 'Gripper ready.'
        if old == 'armed' and gripper.startswith('closed') and now - self.ready_t <= self.ready_fix_s:
            return 'Sorry, the gripper is still closed.'   # the 'ready' just said was wrong (no grasp ran: it never fired)
        # A closed passive gripper cannot take an object without firing: empty -> object is the estimator's mistake (1/12 lab: the
        # hand rearming the fingers, 3 s after a give), except as the correction of a 'lost' / 'missed' verdict.
        if old == 'closed_empty' and gripper == 'closed_object' and result_kind in ('lost', 'missed') and result_age_s <= 15.0:
            return 'Sorry, I have the object after all.'
        return None
