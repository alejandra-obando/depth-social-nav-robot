"""Event-driven FSM with a rule table (docs/architecture_v2.md §6).

Complete: phase 1 (FOLLOW, LOST, APPROACH, SIGNAL), the turn (TURN_AROUND, WAIT_PERSON), phase 2
(GUIDE, DONE), DYNAMIC_BLOCKED (waits until the corridor is clear and goes back to the previous state;
meanwhile it ignores tracking events) and the freeze on LINK_DOWN.
The other states are declared STUBS (APPROACH_BLOCKED): they have an authority and a camera but no
behaviour. Whoever implements them adds rows to RULES and TIMERS.

Rules of one tick:
  1. LINK_DOWN freezes: time does not advance, there are no timers and every other event is ignored.
     LINK_OK unfreezes and the FSM resumes where it was.
  2. Events are processed by priority (navigation before tracking) and there is at most ONE
     transition per tick: if navigation changes the state, it wins.
  3. The FSM decides what the robot says (rules, timers and state entry).
"""
from __future__ import annotations

from collections.abc import Callable, Iterable
from dataclasses import dataclass

from .events import Event, EventType
from .state import FsmInfo, State

T_SEARCH = 1.5       # [s] in LOST before stopping, speaking and sweeping (§8)
T_REPEAT = 5.0       # [s] between repeated phrases
T_SIGNAL = 3.0       # [s] that SIGNAL lasts

STUBS = frozenset({State.APPROACH_BLOCKED})

# Special target of a rule or timer: go back to the state it came from (`previous`).
BACK = "BACK"
T_EXCUSE = 4.0       # [s] in DYNAMIC_BLOCKED before repeating "excuse me" (only once)
T_BLOCK_MAX = 10.0   # [s] safety net: navigation should leave after 8 s with OBSTACLE_CLEAR

# Cameras per state (§4): (mask, D415 fps, C270 fps). bit0 = D415, bit1 = C270.
_D415 = (1, 25, 25)
_BOTH = (3, 12, 12)
_C270 = (3, 3, 25)
CAMERA = {
    State.FOLLOW: _D415, State.LOST: _D415, State.APPROACH: _D415, State.APPROACH_BLOCKED: _D415,
    State.SIGNAL: _D415, State.DYNAMIC_BLOCKED: _D415,
    State.TURN_AROUND: _BOTH,
    State.GUIDE: _C270, State.WAIT_PERSON: _C270, State.DONE: _C270,
}
# GUIDE near the start (navigation.fine_tuning): the D415 goes up to see the arrival tag.
CAMERA_FINE = _BOTH


@dataclass(frozen=True)
class Rule:
    source: State
    event: EventType
    target: State | str | None = None   # BACK: to the previous state; None: no state change, only the voice
    voice: str | None = None
    when: Callable[[Event], bool] | None = None
    voice_pause: float = 0.0          # [s] minimum before repeating this rule's voice
    once: bool = False                # the rule only acts the first time


@dataclass(frozen=True)
class Timer:
    state: State
    after: float                      # [s] since entering the state
    every: float | None = None        # None: only once
    voice: str | None = None
    target: State | str | None = None


RULES = (
    # FOLLOW
    Rule(State.FOLLOW, EventType.PERSON_SEEN, voice="ready_follow", once=True),
    Rule(State.FOLLOW, EventType.PERSON_LOST, State.LOST),
    Rule(State.FOLLOW, EventType.PERSON_FAR, voice="too_far", voice_pause=T_REPEAT),
    Rule(State.FOLLOW, EventType.CORNER_LIDAR, State.APPROACH),
    # Which corners are reported (and from how far) is decided by the PC (tracking.yaml).
    Rule(State.FOLLOW, EventType.CORNER_SEEN, State.APPROACH),
    # LOST
    Rule(State.LOST, EventType.PERSON_SEEN, State.FOLLOW, voice="found"),
    # The person steps aside and uncovers the tag: they may already be "lost".
    Rule(State.LOST, EventType.CORNER_SEEN, State.APPROACH),
    # Corner manoeuvre (core/manoeuvre.py)
    Rule(State.APPROACH, EventType.CORNER_REACHED, State.SIGNAL),
    Rule(State.APPROACH_BLOCKED, EventType.CORNER_REACHED, State.SIGNAL),
    Rule(State.TURN_AROUND, EventType.TURN_COMPLETE, State.WAIT_PERSON),
    Rule(State.WAIT_PERSON, EventType.PERSON_BEHIND, State.GUIDE),
    # Phase 2: if the person stops walking behind, the robot waits for them.
    Rule(State.GUIDE, EventType.START_REACHED, State.DONE),
    Rule(State.GUIDE, EventType.PERSON_NOT_BEHIND, State.WAIT_PERSON),
    # Blocked by a dynamic object (core/social_navigation.py). No tracking rules in DYNAMIC_BLOCKED:
    # PERSON_LOST, PERSON_NOT_BEHIND & co. are ignored (the PC sends them again).
    Rule(State.FOLLOW, EventType.DYNAMIC_OBSTACLE, State.DYNAMIC_BLOCKED),
    Rule(State.APPROACH, EventType.DYNAMIC_OBSTACLE, State.DYNAMIC_BLOCKED),
    Rule(State.GUIDE, EventType.DYNAMIC_OBSTACLE, State.DYNAMIC_BLOCKED),
    # someone between the robot and the person hides the tag (social_navigation, "hides_the_person")
    Rule(State.LOST, EventType.DYNAMIC_OBSTACLE, State.DYNAMIC_BLOCKED),
    Rule(State.DYNAMIC_BLOCKED, EventType.OBSTACLE_CLEAR, BACK),
)

TIMERS = (
    Timer(State.LOST, T_SEARCH, every=T_REPEAT, voice="lost"),
    Timer(State.APPROACH, 22.0, every=10.0, voice="step_aside"),    # taking too long: something is in the way
    Timer(State.SIGNAL, T_SIGNAL, target=State.TURN_AROUND),
    Timer(State.WAIT_PERSON, 6.0, every=6.0, voice="get_behind"),
    Timer(State.DYNAMIC_BLOCKED, T_EXCUSE, voice="excuse_me"),        # every=None: once
    Timer(State.DYNAMIC_BLOCKED, T_BLOCK_MAX, target=BACK),
)

VOICE_ON_ENTRY = {State.APPROACH: "step_aside", State.SIGNAL: "corner",
                  State.WAIT_PERSON: "get_behind", State.GUIDE: "follow_me",
                  State.DONE: "arrived", State.DYNAMIC_BLOCKED: "excuse_me"}
VOICE_NO_LINK = "no_link"


class FSM:
    def __init__(self, initial: State = State.FOLLOW, rules: Iterable[Rule] = RULES,
                 timers: Iterable[Timer] = TIMERS):
        self.state = initial
        self.previous: State | None = None
        self.t_in_state = 0.0
        self.frozen = False
        self.rules = tuple(rules)
        self.timers = tuple(timers)
        self.t_active = 0.0                 # total time without the frozen intervals
        self._fired: dict[int, int] = {}
        self._last_voice: dict[Rule, float] = {}
        self._used: set[Rule] = set()

    def info(self) -> FsmInfo:
        return FsmInfo(self.state, self.previous, self.t_in_state, self.frozen)

    def step(self, dt: float, events: Iterable[Event] = ()) -> list[str]:
        """Advance `dt` seconds with the events of the tick. Returns the phrases to say."""
        voices: list[str] = []
        rest = []
        for e in sorted(events, key=lambda e: e.priority):
            if e.type == EventType.LINK_DOWN:
                if not self.frozen:
                    self.frozen = True
                    voices.append(VOICE_NO_LINK)
            elif e.type == EventType.LINK_OK:
                self.frozen = False
            else:
                rest.append(e)
        if self.frozen:
            return voices
        self.t_in_state += dt
        self.t_active += dt
        for e in rest:
            if self._apply(e, voices):
                return voices
        self._run_timers(voices)
        return voices

    def _apply(self, e: Event, voices: list[str]) -> bool:
        """Apply the rules of the current state to an event. True if there was a transition."""
        for r in self.rules:
            if r.source != self.state or r.event != e.type or (r.when and not r.when(e)):
                continue
            if r.once:
                if r in self._used:
                    continue
                self._used.add(r)
            if r.voice and self.t_active - self._last_voice.get(r, -1e9) >= r.voice_pause:
                voices.append(r.voice)
                self._last_voice[r] = self.t_active
            if r.target is not None:
                self._go(r.target, voices)
                return True
        return False

    def _run_timers(self, voices: list[str]) -> None:
        for i, t in enumerate(self.timers):
            if t.state != self.state:
                continue
            n = self._fired.get(i, 0)
            if n and t.every is None:
                continue
            # The 1 µs margin avoids losing a tick to rounding when dt is accumulated.
            if self.t_in_state + 1e-6 < t.after + n * (t.every or 0.0):
                continue
            self._fired[i] = n + 1
            if t.voice:
                voices.append(t.voice)
            if t.target is not None:
                self._go(t.target, voices)
                return

    def _go(self, new: State | str, voices: list[str]) -> None:
        back = new is BACK
        if back:                              # no entry voice: the robot already spoke before the block
            new = self.previous or State.FOLLOW
        self.previous, self.state = self.state, new
        self.t_in_state = 0.0
        self._fired.clear()
        if not back and new in VOICE_ON_ENTRY:
            voices.append(VOICE_ON_ENTRY[new])
