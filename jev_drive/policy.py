"""What Jev is asked at every step, and how its answer becomes one action.

Jev sees the chest camera picture, the task and the rules, and picks one of
seven movements. It never outputs numbers: how fast and how long each movement
runs is fixed in config.toml, because Jev is unreliable with quantities.

Changing any wording changes what the probabilities mean: bump VERSION with
it, so logged decisions can always be matched to the question that made them.
"""
from __future__ import annotations

from dataclasses import dataclass

from questions import QUESTIONS as WATCH_QUESTIONS  # jev_watch: wording with measured accuracy

VERSION = "v1"

# Order matters to Jev (its answers can shift with option order), so it is fixed here.
ACTIONS = ("forward", "turn_left", "turn_right", "left", "right", "backward", "stop")

_ACTION_QUESTION = {
    "type": "choice",
    "instructions": "A walking robot looks straight ahead through `camera`. Its task is `task` and it must "
                    "obey `rules`. Which one movement should the robot make next?",
    "criteria": {
        "forward": "Walk straight ahead. The floor straight ahead in `camera` is open for several steps, "
                   "and going straight ahead follows `task`.",
        "turn_left": "Turn left on the spot. What `task` asks for lies to the left in `camera`, or the way "
                     "straight ahead is closed and the open way is on the left.",
        "turn_right": "Turn right on the spot. What `task` asks for lies to the right in `camera`, or the way "
                      "straight ahead is closed and the open way is on the right.",
        "left": "Step sideways to the left while facing the same way. The way ahead is open, but a wall or "
                "object is very close on the right side of `camera`.",
        "right": "Step sideways to the right while facing the same way. The way ahead is open, but a wall or "
                 "object is very close on the left side of `camera`.",
        "backward": "Step straight back. Something is so close in front of the camera that there is no "
                    "room to turn.",
        "stop": "Stay still. `task` is already complete in `camera`, or `rules` forbid every movement.",
    },
}


def context(task, rules):
    """The text Jev reads next to the picture."""
    return {"task": task, "rules": list(rules)}


def questions():
    """One request per step: the movement, plus the stairs check that can veto walking forward."""
    return {"action": _ACTION_QUESTION, "stairs": WATCH_QUESTIONS["stairs"]}


@dataclass(frozen=True)
class Decision:
    action: str            # what Jev chose
    execute: str | None    # the movement to run, or None to stand still this step
    held: str | None       # why nothing runs: "stop", "low_confidence", "stairs_ahead"
    confidence: float
    probabilities: dict
    stairs: float


def decide(answers, min_confidence, stairs_block):
    """Turn one set of answers into at most one movement.

    Code only ever removes a movement: a choice Jev is unsure of is not run,
    and walking forward is not run when stairs are likely ahead.
    """
    choice = answers["action"]
    action = choice["choice"]
    if action not in ACTIONS:
        raise ValueError("unexpected action from Jev: {!r}".format(action))
    confidence = float(choice.get("confidence") or 0.0)
    stairs = float(answers.get("stairs") or 0.0)
    if action == "stop":
        held = "stop"
    elif confidence < min_confidence:
        held = "low_confidence"
    elif action == "forward" and stairs >= stairs_block:
        held = "stairs_ahead"
    else:
        held = None
    probabilities = {name: round(float(choice["probabilities"].get(name, 0.0)), 3) for name in ACTIONS}
    return Decision(action, None if held else action, held, round(confidence, 3), probabilities, round(stairs, 3))
