import math
from unified_planning.shortcuts import *

# =========================================================
# MOTION LAYER
# =========================================================

occ_map = OccupancyMap("./maps/office-map-1.yaml", (0, 0))

t_robot = MovableType("robot")
t_config = ConfigurationType("robot_config", occ_map, 3)

robot_at = Fluent("robot_at", BoolType(), robot=t_robot, config=t_config)

# =========================================================
# TASK LAYER
# =========================================================

Room = UserType("room")

clean = Fluent("clean", BoolType(), r=Room)
tidy = Fluent("tidy", BoolType(), r=Room)

robot_in = Fluent("robot_in", BoolType(), robot=t_robot, r=Room)

room_config = Fluent("room_config", BoolType(), r=Room, c=t_config)

# =========================================================
# CONFIGURATIONS
# =========================================================

parking = ConfigurationObject(
    "parking", t_config, (46.0, 26.0, 3 * math.pi / 2)
)

offices = [
    ConfigurationObject("office1", t_config, (4.0, 4.0, 3*math.pi/2)),
    ConfigurationObject("office2", t_config, (14.0, 4.0, math.pi/2)),
    ConfigurationObject("office3", t_config, (24.0, 4.0, 3*math.pi/2)),
    ConfigurationObject("office4", t_config, (32.0, 4.0, 3*math.pi/2)),
    ConfigurationObject("office5", t_config, (4.0, 24.0, 3*math.pi/2)),
    ConfigurationObject("office6", t_config, (14.0, 24.0, math.pi/2)),
    ConfigurationObject("office7", t_config, (24.0, 24.0, math.pi/2)),
    ConfigurationObject("office8", t_config, (32.0, 24.0, math.pi/2)),
]

# =========================================================
# ROOM OBJECTS
# =========================================================

parking_room = Object("parking_room", Room)
rooms = [Object(f"rm{i+1}", Room) for i in range(8)]
all_rooms = [parking_room] + rooms

room_to_config = {parking_room: parking}
for i in range(8):
    room_to_config[rooms[i]] = offices[i]

config_to_room = {v: k for k, v in room_to_config.items()}

# =========================================================
# ROBOT
# =========================================================

robot1 = MovableObject(
    "robot1",
    t_robot,
    footprint=[(-1,0.5),(1,0.5),(1,-0.5),(-1,-0.5)],
    motion_model=MotionModels.REEDSSHEPP,
    parameters={"turning_radius": 2.0}
)

# =========================================================
# MOVE ACTION (MOTION + INVARIANT SAFE)
# =========================================================

move = InstantaneousMotionAction(
    "move",
    robot=t_robot,
    r_from=Room,
    r_to=Room,
    c_from=t_config,
    c_to=t_config
)

r = move.parameter("robot")
r_from = move.parameter("r_from")
r_to = move.parameter("r_to")
c_from = move.parameter("c_from")
c_to = move.parameter("c_to")

# motion correctness
move.add_precondition(robot_at(r, c_from))
move.add_precondition(robot_in(r, r_from))
move.add_precondition(room_config(r_from, c_from))
move.add_precondition(room_config(r_to, c_to))

# motion effects
move.add_effect(robot_at(r, c_from), False)
move.add_effect(robot_at(r, c_to), True)

# task sync
move.add_effect(robot_in(r, r_from), False)
move.add_effect(robot_in(r, r_to), True)

move.add_motion_constraint(Waypoints(r, c_from, [c_to]))

# =========================================================
# TIDY ACTION
# =========================================================

tidy_room = InstantaneousAction("tidy_room", r=Room)
r_t = tidy_room.parameter("r")

tidy_room.add_precondition(robot_in(robot1, r_t))

tidy_room.add_effect(tidy(r_t), True)
tidy_room.add_effect(clean(r_t), False)

# =========================================================
# CLEAN ACTION
# =========================================================

clean_room = InstantaneousAction("clean_room", r=Room)
r_c = clean_room.parameter("r")

clean_room.add_precondition(robot_in(robot1, r_c))
clean_room.add_precondition(tidy(r_c))

clean_room.add_effect(clean(r_c), True)

# =========================================================
# PROBLEM
# =========================================================

problem = Problem("TAMP_HW4")

# fluents
problem.add_fluent(robot_at, default_initial_value=False)
problem.add_fluent(clean, default_initial_value=False)
problem.add_fluent(tidy, default_initial_value=False)
problem.add_fluent(robot_in, default_initial_value=False)
problem.add_fluent(room_config, default_initial_value=False)

# actions
problem.add_action(move)
problem.add_action(tidy_room)
problem.add_action(clean_room)

# objects
problem.add_object(robot1)
problem.add_object(parking)

for o in offices:
    problem.add_object(o)

for r in all_rooms:
    problem.add_object(r)

# =========================================================
# STATIC CONSISTENCY MAPPING
# =========================================================

problem.set_initial_value(room_config(parking_room, parking), True)
for i in range(8):
    problem.set_initial_value(room_config(rooms[i], offices[i]), True)

# =========================================================
# INITIAL STATE
# =========================================================

for r in all_rooms:
    problem.set_initial_value(clean(r), False)
    problem.set_initial_value(tidy(r), False)

problem.set_initial_value(robot_at(robot1, parking), True)
problem.set_initial_value(robot_in(robot1, parking_room), True)

# =========================================================
# GOAL
# =========================================================

all_clean = Fluent("all_clean", BoolType())

problem.add_fluent(all_clean, default_initial_value=False)

problem.set_initial_value(all_clean, False)

for r in rooms:
    problem.add_precondition(clean(r)) if hasattr(problem, "add_precondition") else None

# final goal
problem.add_goal(clean(rooms[0]))
problem.add_goal(clean(rooms[1]))
problem.add_goal(clean(rooms[2]))
problem.add_goal(clean(rooms[3]))
problem.add_goal(clean(rooms[4]))
problem.add_goal(clean(rooms[5]))
problem.add_goal(clean(rooms[6]))
problem.add_goal(clean(rooms[7]))