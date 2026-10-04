"""
POSES AND ROUTINES - what the scoring end does. This is the file to edit.

Each resting state has a POSE: where the elevator sits (encoder counts from
home, 0 = bottom) and the arm's angle. Moving between two resting states
that need nothing in between - CORAL_IN_GRIPPER to L4, L2 to L3 - is just
a move to the new pose, at POSE_ELEVATOR_SPEED / POSE_ARM_SPEED.

Transitions that need choreography are ROUTINES: a list of Step(...), one
line per moment of synchronized motion. Everything a step names starts
together; the next step starts when all of it has arrived. Fields not
named keep doing what they were doing. Full field list and the reasons
for this format: pico/commands/routine.py.

    Step(elevator=10, elevator_speed=1.0, arm=0, arm_speed=1.0, gripper=0.0)

To add a routine: write it below, then hook it to a transition in
pico/state_machine.py. Every pose and step is checked at boot (and by the
host tests) against the elevator's travel and the arm's limits.

Signs: gripper + pulls a coral in, - pushes it out.
"""

from commands.routine import Pose, Routine, Step

# ----------------------------------------------------------------- poses
# Values from the human's spec where given; PLACEHOLDER = tune on the robot.
POSES = {
    "EMPTY":            Pose(elevator=0,  arm=30),
    "CORAL_IN_GRIPPER": Pose(elevator=0,  arm=50),
    "L1":               Pose(elevator=10, arm=80),     # PLACEHOLDER
    "L2":               Pose(elevator=20, arm=90),     # PLACEHOLDER
    "L3":               Pose(elevator=34, arm=100),
    "L4":               Pose(elevator=48, arm=110),    # PLACEHOLDER
}

# Speed of a plain pose-to-pose move (0..1).
POSE_ELEVATOR_SPEED = 1.0
POSE_ARM_SPEED = 1.0

# ---------------------------------------------------------------- handoff
# EMPTY -> CORAL_IN_GRIPPER: take the coral out of the cradle. Starts
# HANDOFF_DELAY_MS after the cradle flags it; ends in the CORAL_IN_GRIPPER
# pose. From the human's spec.
HANDOFF = Routine("handoff", [
    Step(elevator=10, elevator_speed=1.0, arm=0, arm_speed=1.0, gripper=0.0),
    Step(elevator=0,  elevator_speed=0.5, arm=0, arm_speed=1.0, gripper=1.0),
    Step(elevator=5,  elevator_speed=1.0, arm=0, arm_speed=1.0, gripper=0.3),
])

# ---------------------------------------------------------------- scoring
# L1-L4 -> EMPTY, on the score button (R2). After it the robot is EMPTY and
# the elevator re-homes. PLACEHOLDERS: each one only spits the coral out
# where the robot is standing - tune the real choreography on the robot.
SCORE = {
    "L1": Routine("score L1", [Step(gripper=-1.0, time_ms=600)]),
    "L2": Routine("score L2", [Step(gripper=-1.0, time_ms=600)]),
    "L3": Routine("score L3", [Step(gripper=-1.0, time_ms=600)]),
    "L4": Routine("score L4", [Step(gripper=-1.0, time_ms=600)]),
}
