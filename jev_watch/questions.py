"""The fixed questions the watcher asks about every forward camera frame.

Jev reads instructions literally and is unreliable with numbers, so each
question names one visible condition in plain words and none asks for a
distance. Every answer is the probability that the condition holds.

Changing any wording changes what the probabilities mean: bump VERSION with it,
so logged answers can always be matched to the questions that produced them.
"""

VERSION = "v1"

QUESTIONS = {
    "blocked": {
        "type": "noul",
        "instructions": "In `camera`, is the way straight ahead of the camera blocked close to the camera?",
        "criteria": {
            "true": "A person, door, wall, vehicle, or object stands in the middle of the image close "
                    "to the camera, so walking straight forward would hit it within a few steps.",
            "false": "The floor straight ahead is open for several steps. Things at the left or right "
                     "edge, or far away, do not count.",
        },
    },
    "person": {
        "type": "noul",
        "instructions": "Is at least one person visible in `camera`?",
    },
    "stairs": {
        "type": "noul",
        "instructions": "Does `camera` show a staircase or steps that the camera would have to climb "
                        "or descend to keep going forward?",
        "criteria": {
            "true": "Stair treads, going up or down, are visible ahead of the camera.",
            "false": "The ground ahead is flat. Floor tile lines, shadows, and handrails without "
                     "visible treads do not count.",
        },
    },
    "closed_door": {
        "type": "noul",
        "instructions": "Is there a closed door directly ahead of the camera in `camera`?",
        "criteria": {
            "true": "A door leaf that is shut fills the way straight ahead.",
            "false": "There is no door straight ahead, or the door ahead is open and can be walked through.",
        },
    },
    "long_clear": {
        "type": "noul",
        "instructions": "Does `camera` show a path that continues straight ahead, open and clear, far "
                        "into the distance?",
        "criteria": {
            "true": "A corridor, walkway, or road runs straight ahead from the camera and stays "
                    "open far into the distance.",
            "false": "The path ahead ends, turns, or is blocked nearby, or the image shows a room, "
                     "a wall, stairs, or only the floor.",
        },
    },
    "covered": {
        "type": "noul",
        "instructions": "Is the view in `camera` covered, so that no scene can be seen?",
        "criteria": {
            "true": "Almost the whole image is one flat surface touching or right in front of the "
                    "lens, or the image is black.",
            "false": "A scene with a floor, walls, or objects at some distance is visible, even if "
                     "the image is blurred or dim.",
        },
    },
}
