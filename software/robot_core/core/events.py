"""FSM events (docs/architecture_v2.md §6). Processes emit events; they never set the state."""
from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum


class EventType(str, Enum):
    # Tracking (PC)
    PERSON_SEEN = "PERSON_SEEN"
    PERSON_LOST = "PERSON_LOST"
    PERSON_FAR = "PERSON_FAR"
    PERSON_NEAR = "PERSON_NEAR"
    CORNER_SEEN = "CORNER_SEEN"                # data: {"role", "x", "y"} in odom
    PERSON_BEHIND = "PERSON_BEHIND"            # the rear camera sees the person behind the robot
    PERSON_NOT_BEHIND = "PERSON_NOT_BEHIND"    # GUIDE: the rear camera has not seen them close for a while
    # Navigation (robot)
    DYNAMIC_OBSTACLE = "DYNAMIC_OBSTACLE"
    OBSTACLE_CLEAR = "OBSTACLE_CLEAR"
    CORNER_LIDAR = "CORNER_LIDAR"              # data: {"x", "y"} in odom
    CORNER_REACHED = "CORNER_REACHED"
    START_REACHED = "START_REACHED"
    TURN_COMPLETE = "TURN_COMPLETE"            # TURN_AROUND: turned 180° and moved forward
    # Robot
    LINK_DOWN = "LINK_DOWN"
    LINK_OK = "LINK_OK"


FROM_TRACKING = frozenset({EventType.PERSON_SEEN, EventType.PERSON_LOST, EventType.PERSON_FAR,
                           EventType.PERSON_NEAR, EventType.CORNER_SEEN, EventType.PERSON_BEHIND,
                           EventType.PERSON_NOT_BEHIND})
FROM_NAVIGATION = frozenset({EventType.DYNAMIC_OBSTACLE, EventType.OBSTACLE_CLEAR, EventType.CORNER_LIDAR,
                             EventType.CORNER_REACHED, EventType.START_REACHED, EventType.TURN_COMPLETE})
FROM_ROBOT = frozenset({EventType.LINK_DOWN, EventType.LINK_OK})


@dataclass(frozen=True)
class Event:
    type: EventType
    data: dict = field(default_factory=dict)

    @property
    def priority(self) -> int:
        """Order inside a tick: robot (link), navigation, tracking."""
        return 0 if self.type in FROM_ROBOT else 1 if self.type in FROM_NAVIGATION else 2
