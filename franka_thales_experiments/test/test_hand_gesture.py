"""Fist / open hand from landmarks, the gesture filter and the hand named by voice (11/11/2026)."""
from types import SimpleNamespace as P

from franka_thales_experiments.utils.voice_parsing import gesture_command, parse, pose_of, side_of
from franka_thales_experiments.utils.hand_gesture import GestureFilter, classify, raised


def hand(tip):
    """Wrist at the origin, knuckles at y 1, the four fingertips at y tip."""
    lm = [P(x=0.0, y=0.0) for _ in range(21)]
    for k, (t, m) in enumerate(((8, 5), (12, 9), (16, 13), (20, 17))):
        lm[m], lm[t] = P(x=0.1 * k, y=1.0), P(x=0.1 * k, y=tip)
    return lm


def test_classify():
    assert classify(hand(1.9)) == 'open'
    assert classify(hand(1.0)) == 'fist'
    assert classify(hand(1.45)) is None
    assert classify(None) is None


def test_filter_gives_once_after_hold():
    f = GestureFilter(hold_s=0.8)
    out = [f.update('fist', 0.1 * k) for k in range(20)]
    assert out.count('fist') == 1 and out.index('fist') >= 8
    out = [f.update('open', 2.0 + 0.1 * k) for k in range(12)]
    assert out.count('open') == 1
    assert f.update('open', 9.0) is None  # after a gap the hold starts again


def test_gesture_command():
    assert gesture_command('fist', True) == 'stop' and gesture_command('fist', False) == 'stop'
    assert gesture_command('thumbs_up', False) == 'start' and gesture_command('thumbs_up', True) is None
    assert gesture_command('open', False) is None


def test_hand_named():
    assert parse('Hey robot, give it to my left hand.')[0] == 'give' and side_of(parse('Hey robot, give it to my left hand.')[1]) == 'left'
    assert parse('hey robot, right hand')[0] == 'hand' and side_of('right hand') == 'right'
    assert parse('hey robot, any hand')[0] == 'hand' and side_of('any hand') == 'auto'
    assert parse('hey robot, take it')[0] == 'grasp' and side_of('take it') is None


def test_raised_only_with_fingers_up():
    up = [P(x=p.x, y=-p.y) for p in hand(1.9)]       # image y grows downwards: fingers up
    side = [P(x=p.y, y=p.x) for p in hand(1.9)]      # fingers to the side: a hand that offers an object
    assert raised(up) and not raised(side) and not raised(hand(1.9))
    assert raised(up, elbow=(0.0, 0.5), wrist=(0.0, 0.0)) and not raised(up, elbow=(-0.5, 0.0), wrist=(0.0, 0.0))


def test_misheard_wake_words_11_11():
    assert parse('Arab following')[0] == 'follow'
    assert parse('But give it to my left hand')[0] is None  # "but" is too common to be a wake word
    assert parse('Stop.')[0] == 'stop'


def test_without_wake_words():
    assert parse("Here I'll give it my left hand", require_wake=False)[0] == 'give'
    assert parse('following', require_wake=False)[0] == 'follow'
    assert parse('I will give you a hand', require_wake=False)[0] is None
    assert parse("Here I'll give it my left hand")[0] is None  # require_wake true (default): nothing without "hey robot"


def test_franka_wake_word():
    assert parse('Franka, grasp.')[0] == 'grasp' and parse('Franca follow')[0] == 'follow' and parse('franka stop')[0] == 'stop'
    assert parse('franka, left hand')[0] == 'hand' and side_of('left hand') == 'left'
    assert parse('left hand', require_wake=False)[0] == 'hand'


def test_named_poses():
    for text, pose in (('Franka, go home.', 'home'), ('franka go to ready', 'ready'), ('Franka, go work.', 'work'), ('Franka, go to work.', 'work'), ('Franca, go handover', 'handover')):
        intent, rest = parse(text)
        assert intent in ('pose', 'home') and pose_of(rest) == pose, text
    assert parse('go candle', require_wake=False)[0] is None


def test_lab_transcriptions_11_11():
    assert parse('Frank go home')[0] == 'home'
    assert parse('Okay, go home.', require_wake=False)[0] == 'home'
    assert parse('franka go to work', require_wake=False)[0] == 'pose'   # 22/12: the work pose
    assert parse('franka it does not work', require_wake=False)[0] != 'pose'
    assert parse("I don't know if it's true or not", require_wake=False)[0] is None
    assert parse('So you can see, you can see, you', require_wake=False)[0] is None


def test_look_at_is_franka():
    assert parse('Franky go home')[0] == 'home'
    assert parse('Franky, go to ready.')[0] == 'pose'


def test_lab_transcriptions_11_11_b():
    assert parse('Franky the work')[0] == 'unknown' and pose_of('the work') is None
    assert parse('Franco go candle')[0] == 'unknown'
    assert parse('No no no no no no no no no', require_wake=False)[0] is None


def test_any_name_before_a_short_command():
    assert parse('Look up go ready', require_wake=False)[0] == 'pose'
    assert parse("I'm ready for the money robber. United Europe robber. Cool game. Go work.", require_wake=False)[0] is None
    assert parse('Franco what are the legal Might', require_wake=False)[0] in (None, 'unknown')


def test_glued_stop():
    assert parse('Mukastop')[0] == 'stop' and parse('Scooga stop')[0] == 'stop'


def test_say_no():
    assert parse('franka, say no')[0] == 'no' and parse('say no', require_wake=False)[0] == 'no'
    assert parse('No no no no no no no no no', require_wake=False)[0] is None
    assert parse('franka follow')[0] == 'follow' and parse('franka grasp')[0] == 'grasp' and parse('stop')[0] == 'stop'


def test_see_no():
    assert parse('Franco see no?', require_wake=False)[0] == 'no'


def test_sino():
    assert parse('Kuga Sino', require_wake=False)[0] is None and parse('Hold up, say no.', require_wake=False)[0] == 'no'
    assert parse('Okay, see you next.', require_wake=False)[0] is None


def test_grasp_spellings():
    assert parse('franka grass')[0] == 'grasp' and parse('Frank graph')[0] == 'grasp'


def test_grasp_lab_11_11():
    for text in ('Coca-gras', 'Mkat brass.', "That's a blast.", 'The flask.'):
        assert parse(text, require_wake=False)[0] == 'grasp', text


def test_said_no():
    assert parse('Could have said no', require_wake=False)[0] == 'no'


def test_handle_is_not_an_fr3_pose():
    i, r = parse('Franka book handle')
    assert i == 'unknown' and pose_of(r) is None


def test_lab_10x_test_11_11():
    P = lambda x: parse(x, require_wake=False)[0]
    assert P('Stop stop stop stop stop go go stop stop stop stop') == 'stop'
    assert P('Frank go home stop') == 'stop'
    assert P('Go home go home go home go home go home go home go home') == 'home'
    assert P('Go go ready go go ready go go ready go go ready go go ready') == 'pose'
    assert P('Okay no ready okay good ready good ready good ready good ready good ready good ready') == 'pose'
    assert P('Coca, grass, coca, grass, coca, grass, coca, grass, coca, grass.') == 'grasp'
    assert P('I was following the discussion') is None
    assert P('go home and then follow me and go home') is None  # two different commands: nothing


def test_lab_test_2_11_11():
    P = lambda x: parse(x, require_wake=False)[0]
    assert P('Puga gasp') == 'grasp' and P('Koka giraffe') == 'grasp' and P('Giraffes') == 'grasp'
    assert P('Sup') == 'stop' and P('Last hand') == 'hand' and side_of('last hand') == 'left'


def test_every_stop_sound_stops():
    for x in ('Cool as stock', 'Pugga stopped', 'Mukastop', 'Stop.', 'franka stuck', 'stops', 'halt'):
        assert parse(x)[0] == 'stop', x


def test_filter_ignores_single_wrong_frames():
    f = GestureFilter(hold_s=0.8)
    labels = ['thumbs_up', 'thumbs_up', 'fist', 'thumbs_up', 'thumbs_up'] * 6  # one frame in five read wrong, 30 Hz
    out = [f.update(x, k / 30.0) for k, x in enumerate(labels)]
    assert out.count('thumbs_up') == 1 and 'fist' not in out
    # the same gesture again only after the hand has let it go
    out = [f.update('thumbs_up', 1.0 + k / 30.0) for k in range(30)]
    assert 'thumbs_up' not in out
    out = [f.update(None, 2.0 + k / 30.0) for k in range(30)] + [f.update('thumbs_up', 3.0 + k / 30.0) for k in range(30)]
    assert out.count('thumbs_up') == 1


def test_filter_at_10_fps():
    f = GestureFilter(hold_s=0.8)
    out = [f.update('thumbs_up', 0.1001 * k) for k in range(30)]
    assert out.count('thumbs_up') == 1 and 7 <= out.index('thumbs_up') <= 10


def test_fist_is_never_a_start():
    f = GestureFilter(hold_s=0.8)
    mixed = ['thumbs_up', 'thumbs_up', 'thumbs_up', 'fist'] * 10  # a fist read as a thumb up 3 frames in 4
    out = [f.update(x, k / 30.0) for k, x in enumerate(mixed)]
    assert 'thumbs_up' not in out
    f = GestureFilter(hold_s=0.8)
    half = ['fist', 'thumbs_up'] * 15
    out = [f.update(x, k / 30.0) for k, x in enumerate(half)]
    assert out.count('fist') == 1 and 'thumbs_up' not in out


def test_mode_and_unsupported_pose():
    assert parse('franka, mode')[0] == 'status' and parse('Hook up and go, Kendo.', require_wake=False)[0] is None and pose_of('go kendo') is None
