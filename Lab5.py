from klampt import WorldModel, vis
from klampt.model import ik
from klampt.math import se3, so3
import time

#setup of the environment
world = WorldModel()
if not world.readFile("myworld.xml"):
    raise RuntimeError("Couldn't read myworld.xml")

robot = world.robot("Tx90l")
ee = robot.link(robot.numLinks() - 1)

# Targets (Center of Left Table)
place_positions = [
    (-0.45, 0.0, 0.62),
    (-0.60, 0.0, 0.62),
    (-0.75, 0.0, 0.62),
]

mug_names = ["mug1", "mug2", "mug3"]
held_mug = None
local_offset = None


#Safety Configs
SAFE_Y = -0.5
SAFE_Z = 0.85

# INITIAL_CONFIG - This is the starting position of the robotic arm
INITIAL_CONFIG = [0.0, 1.57, 0.0, 3.14, 0.0, 0.0, 0, 0, 0]

# Ensure config size matches robot
if len(INITIAL_CONFIG) < robot.numLinks():
    INITIAL_CONFIG += [0] * (robot.numLinks() - len(INITIAL_CONFIG))
INITIAL_CONFIG = INITIAL_CONFIG[:robot.numLinks()]

# Save the exact initial end effector transform
initial_ee_transform = None

# Orientation matrices
UPWARD_ORIENTATION = [
    1, 0, 0,
    0, 1, 0,
    0, 0, 1
]

PICK_ORIENTATION = [
    1, 0, 0,
    0, 0.707, -0.707,
    0, 0.707, 0.707
]

PLACE_ORIENTATION = [
    1, 0, 0,
    0, 0, -1,
    0, 1, 0
]


# ------------------------------
# 3. Movement Functions
# ------------------------------

def update_held_object():
    if held_mug is not None:
        R_ee, t_ee = ee.getTransform()
        new_R, new_t = se3.mul((R_ee, t_ee), local_offset)
        held_mug.setTransform(new_R, new_t)


def move_joints(target_config, steps=50, delay=0.02):
    """
    Interpolates joint angles directly.
    """
    start_config = robot.getConfig()
    diff = [t - s for t, s in zip(target_config, start_config)]

    for i in range(steps + 1):
        u = i / float(steps)
        q = [s + d * u for s, d in zip(start_config, diff)]
        robot.setConfig(q)
        update_held_object()
        vis.update()
        time.sleep(delay)


def move_smoothly(target_pos, steps=60, step_delay=0.02, target_orient=None):
    """
    Moves EE in a straight line with optional orientation.
    """
    R_start, t_start = ee.getTransform()

    if target_orient is None:
        target_orient = R_start

    for i in range(steps + 1):
        u = i / float(steps)
        current_pos = [
            t_start[0] + (target_pos[0] - t_start[0]) * u,
            t_start[1] + (target_pos[1] - t_start[1]) * u,
            t_start[2] + (target_pos[2] - t_start[2]) * u,
        ]

        obj = ik.objective(ee, R=target_orient, t=current_pos)
        if ik.solve(obj):
            update_held_object()
            vis.update()
            time.sleep(step_delay)
        else:
            obj = ik.objective(ee, local=[0, 0, 0], world=current_pos)
            if ik.solve(obj):
                update_held_object()
                vis.update()
                time.sleep(step_delay)


def grasp_mug(mug):
    global held_mug, local_offset
    R_ee, t_ee = ee.getTransform()
    R_mug, t_mug = mug.getTransform()
    local_offset = se3.mul(se3.inv((R_ee, t_ee)), (R_mug, t_mug))
    held_mug = mug
    time.sleep(0.5)


def release_mug(mug, pos):
    global held_mug, local_offset
    held_mug = None
    local_offset = None
    mug.setTransform(so3.identity(), pos)
    vis.update()
    time.sleep(0.5)


def return_to_initial_position():
    """
    Returns robot to exact initial position and orientation.
    """
    print("  -> Returning to initial position...")

    # First, lift to safe height if needed
    R_ee, t_ee = ee.getTransform()
    if t_ee[2] < SAFE_Z:
        safe_pos = [t_ee[0], t_ee[1], SAFE_Z]
        move_smoothly(safe_pos, steps=30, target_orient=UPWARD_ORIENTATION)

    # Return to initial joint configuration (exact same as start)
    move_joints(INITIAL_CONFIG, steps=60, delay=0.01)

    # Verify we're at the exact initial position
    current_config = robot.getConfig()
    tolerance = 0.001
    for i in range(min(len(current_config), len(INITIAL_CONFIG))):
        if abs(current_config[i] - INITIAL_CONFIG[i]) > tolerance:
            print(f"Warning: Joint {i} not at initial position. Correcting...")
            robot.setConfig(INITIAL_CONFIG)
            break

    update_held_object()
    vis.update()
    time.sleep(0.5)
# main execution loop
vis.init()
vis.add("world", world)
vis.show()
print("Setting initial configuration...")
move_joints(INITIAL_CONFIG, steps=10)

# Save the initial end effector transform for reference
initial_ee_transform = ee.getTransform()
print(f"Initial EE position: {initial_ee_transform[1]}")
print(f"Initial EE orientation: {initial_ee_transform[0]}")
time.sleep(1.0)
print("\nStarting Mug Transfer...\n")
for idx, mug_name in enumerate(mug_names):
    mug = world.rigidObject(mug_name)
    if mug is None:
        print(f"Warning: {mug_name} not found!")
        continue
    print(f"=== Moving {mug_name} ===")

    # Get positions
    _, t_mug = mug.getTransform()
    target_pos = place_positions[idx]

    # Define waypoints
    hover_above_mug = [t_mug[0], t_mug[1], SAFE_Z]
    approach_mug = [t_mug[0], t_mug[1], t_mug[2] + 0.15]
    grasp_pos = [t_mug[0], t_mug[1], t_mug[2] + 0.05]
    hover_above_target = [target_pos[0], target_pos[1], SAFE_Z]
    approach_target = [target_pos[0], target_pos[1], target_pos[2] + 0.15]

    # pick the mugs from the right table
    print("  -> Moving above mug...")
    move_smoothly(hover_above_mug, steps=40, target_orient=UPWARD_ORIENTATION)

    print("  -> Approaching mug...")
    move_smoothly(approach_mug, steps=30, target_orient=PICK_ORIENTATION)

    print("  -> Grasping...")
    move_smoothly(grasp_pos, steps=20, target_orient=PICK_ORIENTATION)
    grasp_mug(mug)

    print("  -> Lifting mug...")
    move_smoothly(approach_mug, steps=20, target_orient=PICK_ORIENTATION)
    move_smoothly(hover_above_mug, steps=30, target_orient=PICK_ORIENTATION)

    #move each mug to left table
    print("  -> Moving to left table...")
    back_pos = [t_mug[0], SAFE_Y, SAFE_Z]
    move_smoothly(back_pos, steps=40, target_orient=PICK_ORIENTATION)
    slide_pos = [target_pos[0], SAFE_Y, SAFE_Z]
    move_smoothly(slide_pos, steps=50, target_orient=PICK_ORIENTATION)
    move_smoothly(hover_above_target, steps=40, target_orient=PICK_ORIENTATION)
    #place the mugs
    print("  -> Placing mug...")
    move_smoothly(approach_target, steps=30, target_orient=PLACE_ORIENTATION)
    move_smoothly(target_pos, steps=20, target_orient=PLACE_ORIENTATION)

    print("  -> Releasing...")
    release_mug(mug, target_pos)

    print("  -> Retracting...")
    move_smoothly(approach_target, steps=20, target_orient=PLACE_ORIENTATION)
    move_smoothly(hover_above_target, steps=30, target_orient=UPWARD_ORIENTATION)

    #return to initial position
    return_to_initial_position()

    print(f"=== Finished moving {mug_name} ===\n")

print("\nAll mugs transferred successfully!")
print("Robot is back in initial position.")

# Final verification
print("\nVerifying final position...")
current_config = robot.getConfig()
print(f"Current config: {current_config[:6]}")
print(f"Initial config: {INITIAL_CONFIG[:6]}")

# Check if we're really at initial position
final_ee_transform = ee.getTransform()
print(f"Final EE position: {final_ee_transform[1]}")
print(f"Initial EE position: {initial_ee_transform[1]}")

vis.loop()