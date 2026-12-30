"""The live game's cameras: their addresses, and where to look in each picture.

The simulator doesn't use any of this.
"""

# --- Camera sources ---------------------------------------------------------
# On the camera PC (PC-B) the cameras are local indices, but on the dev PC
# (PC-A) there are no cameras attached, so we read them over the network from
# the MJPEG stream that multiplecamreader.py --stream serves.
#
# These depend on the computer you're on, so don't edit them here: copy
# local_settings.example.py to local_settings.py (git ignores it) and set
# them there. These are the lab's defaults.
try:
    import local_settings as _local
except ModuleNotFoundError:
    _local = None

CAMERA_HOST = getattr(_local, "CAMERA_HOST", "10.55.11.161")
CAMERA_PORT = 8080

STATION_CAMERA_DEV = getattr(_local, "STATION_CAMERA_DEV",
                             f"http://{CAMERA_HOST}:{CAMERA_PORT}/cam/0")
FINAL_CAMERA_DEV = getattr(_local, "FINAL_CAMERA_DEV",
                           f"http://{CAMERA_HOST}:{CAMERA_PORT}/cam/1")

# --- Player presence --------------------------------------------------------
PLAYER_TAG_IDS = {11, 12}   # head tags, one per player (kept clear of food ids 0-10)

PLAYER_CAMS = {
    "2a": f"http://{CAMERA_HOST}:{CAMERA_PORT}/cam/4",
    "2b": f"http://{CAMERA_HOST}:{CAMERA_PORT}/cam/2",
    "3":  f"http://{CAMERA_HOST}:{CAMERA_PORT}/cam/3",
}
PLAYER_ZONES = {
    "2a": dict(x=2, y=0,  w=632, h=421),   # camera 4
    "2b": dict(x=1, y=31, w=636, h=395),   # camera 2
    "3":  dict(x=25, y=165, w=603, h=311), # camera 3
}

# --- Delivery ---------------------------------------------------------------
# The part of the delivery camera's picture that is the board.
DELIVERY_REGION = dict(x=186, y=9, w=223, h=84)
