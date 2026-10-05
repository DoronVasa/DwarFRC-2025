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

elevator=HOME runs the homing sequence as that step's elevator move: down
at HOMING_SPEED to the current spike, the encoder re-zeroed, and the step
arrives once that is done (and whatever else it names has arrived).
Useful wherever a routine goes to the bottom anyway - a free re-zero.

    Step(elevator=HOME, arm=180, arm_speed=1.0, gripper=1.0)

To add a routine: write it below, then hook it to a transition in
pico/state_machine.py. Every pose and step is checked at boot (and by the
host tests) against the elevator's travel and the arm's limits.

Signs: gripper + pulls a coral in, - pushes it out.
"""

from commands.routine import HOME, Pose, Routine, Step

# ----------------------------------------------------------------- poses
# Values from the human's spec where given; PLACEHOLDER = tune on the robot.
POSES = {
    "EMPTY":            Pose(elevator=7,  arm=180),
    "CORAL_IN_GRIPPER": Pose(elevator=6,  arm=85),
    "L1":               Pose(elevator=10, arm=80),     
    "L2":               Pose(elevator=2, arm=30),     
    "L3":               Pose(elevator=18, arm=30),
    "L4":               Pose(elevator=46, arm=30),  
}

# Speed of a plain pose-to-pose move (0..1).
POSE_ELEVATOR_SPEED = 1.0
POSE_ARM_SPEED = 1.0

# ---------------------------------------------------------------- handoff
# EMPTY -> CORAL_IN_GRIPPER: take the coral out of the cradle. Starts
# HANDOFF_DELAY_MS after the cradle flags it; ends in the CORAL_IN_GRIPPER
# pose. From the human's spec.
HANDOFF = Routine("handoff", [
    Step(elevator=7, elevator_speed=1.0, arm=180, arm_speed=1.0, gripper=1.0),
    Step(elevator=HOME, arm=180, arm_speed=1.0, gripper=1.0),   # bottom + re-zero
    Step(gripper=1.0, time_ms=200),
    Step(elevator=2, elevator_speed=1.0, arm=180, arm_speed=1.0, gripper=0.5),
    Step(elevator=6,  elevator_speed=0.8, arm=90, arm_speed=0.6, gripper=0.3),
])

# ---------------------------------------------------------------- scoring
# L1-L4 -> EMPTY, on the score button (R2). After it the robot is EMPTY and
# the elevator re-homes. L2-L4 tuned on the robot (2026-10); L1 is still a
# placeholder that only spits the coral out where the robot is standing.
SCORE = {
    "L1": Routine("score L1", [Step(gripper=-1.0, time_ms=1000)]),
    "L2": Routine("score L2", [
    Step(elevator=1, elevator_speed=0.5, arm=35, arm_speed=0.6),
    Step(gripper=-1.0, time_ms=400),
    Step(arm=90, arm_speed=1.0, time_ms=200),
    Step(gripper=0.0),
    ]),
    "L3": Routine("score L3", [
    Step(elevator=16, elevator_speed=0.5, arm=35, arm_speed=0.6),
    Step(gripper=-1.0, time_ms=400),
    Step(arm=90, arm_speed=1.0, time_ms=200),
    Step(gripper=0.0),
    ]),
    "L4": Routine("score L4", [
    Step(elevator=44, elevator_speed=0.5, arm=45, arm_speed=0.6),
    Step(gripper=-1.0, time_ms=400),
    Step(arm=90, arm_speed=1.0, time_ms=200),
    Step(gripper=0.0),
    ]),
    
}

