"""How the game looks and sounds: colours, pictures, sounds, extra windows.

The simulator shows the same colours and pictures. Nothing here changes the
rules.
"""

from config import STAGE_DESTINATION

# --- Destination colours (UI guidance) --------------------------------------
# Each station has a signature colour so players can match item -> zone by colour.
STATION_COLORS = {
    "1":  "#ef4444",   # Cooking   (red)
    "2a": "#3b82f5",   # Slicing   (blue)
    "2b": "#22c55e",   # Combining (green)
    "3":  "#facc15",   # Plating   (yellow)
    "4":  "#a855f7",   # Delivery  (purple)
}

# Item stage -> colour of its destination station (used to tint item rings).
STAGE_COLORS = {
    stage: STATION_COLORS[dest] for stage, dest in STAGE_DESTINATION.items()
}

STAGE_COLORS["cooked_fries"] = "green_yellow"

# --- Delivery view ----------------------------------------------------------
DELIVERY_WINDOW = True    # pop the delivery station out into its own window
DELIVERY_PANEL = False    # instead/also show it as a panel inside the main window

# --- Pictures ---------------------------------------------------------------
# Which ASSET_MAP item type owns each complete state's icon (for order tickets).
COMPLETE_STATE_ITEM_TYPE = {
    "complete_burger": "BURGER",
    "complete_fries":  "FRIES",
    "complete_cheese_fries": "FRIES",
    "complete_pizza":  "PIZZA",
    "vanilla":         "CONE",
    "chocolate":       "CONE",
    "strawberry":      "CONE",
}

# Item image per (type, stage): the picture changes as an item progresses.
ASSET_MAP = {
    "BURGER": {
        "raw_patty":        "raw_patty.png",
        "cooked_patty":     "cooked_patty.png",
        "cheese_patty":     "cheese_patty.png",
        "assembled_burger": "assembled_burger.png",
        "complete_burger":  "finished_burger.png",
        "burnt_patty":      "burnt_patty.png"
    },
    "FRIES": {
        "raw_potato":       "potato.png",
        "sliced_fries":     "raw_fries.png",
        "cooked_fries":     "cooked_fries.png",
        "complete_fries":   "finished_fries.png",
        "burnt_fries":      "burnt_fries.png",
        "cheese_fries":     "cheese_fries.png",
        "complete_cheese_fries":    "Finished_cheese_fries.png",
    },
    "CHEESE": {
        "cheese_block":     "cheese_block.png",
        "sliced_cheese":    "sliced_cheese.png",
        "cheese_patty":     "cheese_patty.png",
        "assembled_burger": "assembled_burger.png",
        "complete_burger":  "finished_burger.png",
        "burnt_patty":      "burnt_patty.png",
        "cheese_fries":     "cheese_fries.png",
        "complete_cheese_fries":    "Finished_cheese_fries.png",
        "raw_pizza":        "raw_cheese_pizza.png",
        "cooked_pizza":     "cooked_pizza.png",
        "complete_pizza":   "sliced_pizza.png",
        "burnt_pizza":      "lord_crandy_bw.png" #PLACEHOLDER
    },
    "CONE": {
        "cone":             "cone.png",
        "vanilla":          "vanilla.png",
        "chocolate":        "chocolate.png",
        "strawberry":       "strawberry.png",
        "vanilla_melted":   "vanilla_melted.png",
        "chocolate_melted": "chocolate_melted.png",
        "strawberry_melted":"strawberry_melted.png",
    },
    "PIZZA": {
        "dough":            "dough.png",
        "sauced_dough":     "sauced_pizza.png",
        "raw_pizza":        "raw_cheese_pizza.png",
        "cooked_pizza":     "cooked_pizza.png",
        "complete_pizza":   "sliced_pizza.png",
        "burnt_pizza":      "lord_crandy_bw.png" #PLACEHOLDER
    },
    "THE GHOST": {
        "inert":            "lord_crandy_bw.png"
    },
    "PLAYER": {
    }
}

# --- Sounds -----------------------------------------------------------------
SOUND_EFFECTS = {
    # title of sound effect : ["filename of default sound effect", "filename of optional alternate joke sound effect"]
    "increment_points"  : ["inc_points.mp3", "miku-miku-beam-made-with-Voicemod.mp3"],
    "order_created"     : ["inc_points.mp3"],
    "item_progressed"   : ["inc_points.mp3"],
    "item_burnt"        : ["inc_points.mp3"],
}
