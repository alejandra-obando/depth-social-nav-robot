from protocol import HEADER_LEN, unpack_state
from robot_core.app import Robot
from robot_core.core.engine import TickOutput
from robot_core.core.state import GlobalState
from pc_voice import PCVoice


class Speaker:
    def __init__(self):
        self.said = []

    def say(self, name):
        self.said.append(name)


class Server:
    def __init__(self):
        self.states = []

    def received(self):
        return []

    def publish(self, message):
        self.states.append(unpack_state(message[HEADER_LEN:]))


class Engine:
    """Says whatever it is told on each tick."""

    def __init__(self, script):
        self.script = list(script)

    def tick(self, t_ns):
        return TickOutput(GlobalState(t_ns=t_ns), self.script.pop(0))

    def odom_history(self):
        return []


def run(script):
    server = Server()
    robot = Robot(server, Speaker(), engine=Engine(script))
    for i in range(len(script)):
        robot.step(i * 50_000_000)
    return server.states


def test_each_robot_phrase_is_played_once_on_the_pc():
    speaker = Speaker()
    voice = PCVoice(speaker)
    for state in run([[], ["ready_follow"], [], [], ["lost"], [], ["lost"], []]):
        voice.hear(state)
    assert speaker.said == ["ready_follow", "lost", "lost"]


def test_the_phrase_is_not_lost_if_its_state_is_lost():
    speaker = Speaker()
    PCVoice(speaker).hear(run([["corner"], [], []])[-1])
    assert speaker.said == ["corner"]


def test_if_robot_core_restarts_it_speaks_again():
    speaker = Speaker()
    voice = PCVoice(speaker)
    for state in run([["ready_follow"], ["too_far"]]) + run([[], ["ready_follow"]]):
        voice.hear(state)
    assert speaker.said == ["ready_follow", "too_far", "ready_follow"]
