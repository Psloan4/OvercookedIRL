"""The game itself: stations, items, recipes, orders and timing.

Used by the live game and the simulator. An edit here marks older game logs as
recorded under different rules. Settings that don't change the rules are in:

  config_cameras.py   camera addresses, and where to look in each picture
  config_looks.py     colours, pictures and sounds
"""

GAME_SECONDS = 150 # in seconds

# A station is known by its id everywhere in the code: "1", "2a", "2b", "3", and
# "4" for Delivery (FINAL_STATION_DEF). accepts lists the item states it works on,
# burn_type the ones among them that it ruins.
STATION_DEFS = [
    #Station 1: Cooking
    dict(id="1", name="Cooking",
         x=7, y=110, w=155, h=322, scan_time=12, burn_time=12,
         accepts=tuple(["raw_patty", "cooked_patty", "cheese_patty", "sliced_fries", "cooked_fries", "raw_pizza", "cooked_pizza"]),
         burn_type=tuple(["cooked_patty", "cheese_patty", "cooked_fries", "cooked_pizza"]),
         combinable=[]),
    #Station 2a: Slicing
    dict(id="2a", name="Slicing",
         x=7 + 155, y=110, w=253, h=155, scan_time=4,
         accepts=tuple(["raw_potato", "cheese_block", "cooked_pizza"]),
         burn_type=tuple([]),
         combinable=[],
         player_zone="2a",
         cook_one = True),
    #Station 2b: Combine 
    dict(id="2b", name="Assembling",
         x=7 + 155, y=110 + 155, w=253, h=167, scan_time=2,
         accepts=tuple(["cheese_patty", "cooked_patty", "sliced_cheese", "cooked_fries", "dough", "sauced_dough"]),
         burn_type=tuple([]),
         combinable=["sliced_cheese","cooked_patty", "cooked_fries", "sauced_dough"],
         player_zone="2b",
         cook_one=True,
         combine_both=False),
    #Station 3: Plating
    dict(id="3", name="Plating",
         x=7 + 155 + 253, y=110, w=196, h=322, scan_time=4, burn_time = 14,
         accepts=tuple(["assembled_burger", "cooked_fries", "cone", "vanilla", "chocolate", "strawberry", "cheese_fries"]),
         burn_type=tuple(["vanilla", "chocolate", "strawberry"]),
         combinable=[],
         player_zone="3",
         cook_one=True),
]

FINAL_STATION_DEF = dict(
    id="4",
    name="Delivery",
    required_frames=2,  # detections in a row before an item counts as delivered
)

# Station id -> the name players see.
STATION_NAMES = {d["id"]: d["name"] for d in [*STATION_DEFS, FINAL_STATION_DEF]}

#Grace seconds determines the amount of time a station can miss a tag before considering it gone
GRACE_SECONDS = 1.0

# Two physical blocks per food type, matching the five sections of the
# real delivery board. A block added here needs one printed there.
IDS = {
    0: "BURGER",
    1: "BURGER",
    2: "CHEESE",
    3: "CHEESE",
    # Pizza is out of rotation for now (complete_pizza weight is 0), so its
    # blocks are kept off the table. Uncomment both to bring it back.
    # 5: "PIZZA",
    # 8: "PIZZA",
    6: "CONE",
    7: "CONE",
    9: "FRIES",
    10: "FRIES",

    11: "PLAYER",  # head tag, player 1
    12: "PLAYER",  # head tag, player 2

    17: "THE GHOST", #sometimes the camera hallucinates tag 17
}

#Recipies for each food type -- progresses to a random item in the next step until complete.
#The burnt state is placed on the end so it never occurs in regular progression
#Cone uses it's own system of the burnt state to ensure that the color is the same when it melts, seen in item.py
RECIPIES = {
    "BURGER":   [["raw_patty"], ["cooked_patty"], ["assembled_burger"], ["complete_burger"], ["burnt_patty"]],
    "FRIES":    [["raw_potato"], ["sliced_fries"], ["cooked_fries"], ["complete_fries"], ["burnt_fries"]],
    "CHEESE":   [["cheese_block"], ["sliced_cheese"]],
    "BUNS":     [["fresh_bun"], ["sliced_bun"]],
    "CONE":     [["cone"], ["vanilla", "chocolate", "strawberry"]],
    "PIZZA":    [["dough"], ["sauced_dough"]]
}

#List of starting states so final_station knows not to change these
BASE_STATES = [
    "raw_patty",
    "raw_potato",
    "cheese_block",
    "cone",
    "dough",
]

# What the Assembling station makes.
COMBINATIONS = [
    dict(base="cooked_patty", add_on="sliced_cheese", states=[["cheese_patty"],["assembled_burger"],["complete_burger"],["burnt_patty"]]),
    dict(base="cooked_fries", add_on="sliced_cheese", states=[["cheese_fries"],["complete_cheese_fries"]]),
    dict(base="sauced_dough", add_on="sliced_cheese", states=[["raw_pizza"], ["cooked_pizza"], ["complete_pizza"], ["burnt_pizza"]]),
]

#List of states that are complete and eligible as an order, and the chances of it being chosen
COMPLETE_STATES = {
    "complete_burger": 20, #does not actually have to add up to 100, but doing so makes it easy to read as percentages
    "complete_fries": 20,
    "ice_cream": 20,
    "complete_cheese_fries": 0,
    "complete_pizza": 0, # pizza is out of rotation for now -- tags 5 and 8 are commented out in IDS too
}

#List of ice cream flavors -- used so that all ice cream can be counted as complete and the random flavor is just for fun
ICE_CREAM_FLAVORS = [
    "vanilla", "chocolate", "strawberry"
]

# Item stage -> the station it should be taken to next.
STAGE_DESTINATION = {
    "raw_patty":       "1",   # cook
    "sliced_fries":    "1",   # cook
    "raw_pizza":        "1",   # cook
    "raw_potato":      "2a",  # slice
    "cheese_block":    "2a",  # slice
    "cooked_pizza":    "2a",   # slice
    "cheese_patty":    "2b",  # combine
    "sliced_cheese":   "2b",  # combine
    "dough":           "2b",   # combine
    "sauced_dough":     "2b",  # combine
    "cone":            "3",   # plate
    "assembled_burger":"3",   # plate
    "cooked_fries":    "3",   # plate
    "cheese_fries":    "3",   # plate
    "cooked_patty":    "2b",  # combine (same path as cheese_patty)
    "complete":        "4",   # deliver
}

#Sets the destination of all complete states to the delivery station
for state in COMPLETE_STATES.keys():
    STAGE_DESTINATION[state] = "4"
#A finished ice cream's state is its flavor, not "ice_cream"
for state in ICE_CREAM_FLAVORS:
    STAGE_DESTINATION[state] = "4"

# --- Spatial table view -----------------------------------------------------
# Real-world table size (cm). The on-screen table is locked to this aspect ratio.
TABLE_CM = (117, 62)

# Bounding box of the table within the camera frame, in pixels: (x, y, w, h).
TABLE_REGION = (7, 110, 604, 322)

# --- Delivery board ---------------------------------------------------------
# The board is 2.5ft x 1ft stood on its long edge, split into five equal
# sections stacked top to bottom, two blocks resting side by side in each.
# config_cameras.DELIVERY_REGION is a crop in the delivery camera's picture, so
# it says nothing about where the board is or how big; these do.
FINAL_STATION_CM = (30.5, 76.2)
FINAL_STATION_SECTIONS = ("BURGER", "PIZZA", "CHEESE", "CONE", "FRIES")

_PX_PER_CM = (TABLE_REGION[2] / TABLE_CM[0], TABLE_REGION[3] / TABLE_CM[1])

# Clearance between table edge and board: a lane to stand and walk in, as wide
# as the Plating station.
_PLATING_W = next(d["w"] for d in STATION_DEFS if d["name"] == "Plating")
FINAL_STATION_GAP_CM = _PLATING_W / _PX_PER_CM[0]

# The board in TABLE space, derived from its real size: off the table's left
# edge, alongside the Cooking station, as it sits in the real game. Simulators
# place and test against this; the live game reads the delivery camera and uses
# config_cameras.DELIVERY_REGION instead.
_BOARD_W = FINAL_STATION_CM[0] * _PX_PER_CM[0]
_BOARD_H = FINAL_STATION_CM[1] * _PX_PER_CM[1]
FINAL_STATION_TABLE_RECT = (
    TABLE_REGION[0] - FINAL_STATION_GAP_CM * _PX_PER_CM[0] - _BOARD_W,
    TABLE_REGION[1] + TABLE_REGION[3] / 2 - _BOARD_H / 2,
    _BOARD_W,
    _BOARD_H,
)


# hi my name is bryson and i like to eat food and barbecue and i like overcooked even though i dont really play it. but i love overcookedirl even moreeeeeeeee.
