import time
import itertools
from rules.item import Item, ItemHandler
from rules.actions import NAME_TO_STYPE
from config import COMBINATIONS, GRACE_SECONDS, STATION_DEFS


class Station:
    READY = "ready"
    SCANNING = "scanning"

    def __init__(
        self,
        name,
        x, y, w, h,
        scan_time,
        burn_time,
        type,
        burn_type,
        combinable,
        item_handler,
        player_zone=None,
        cook_one=False,
        combine_both = False,
        debug=False,
        clock=time.time,
    ):
        self.name = str(name)
        self.x = x
        self.y = y
        self.w = w
        self.h = h
        self.type = type
        self.burn_type = burn_type
        self.combinable = combinable
        self.combine_both = combine_both #bool that determines how combined tags are handled
        self.item_handler: ItemHandler = item_handler
        self.scan_time = float(scan_time)
        self.burn_time = float(burn_time)

        # All time comes through this one hook. Defaults to the wall clock for
        # the live game; the headless sim injects a fake clock so it can run a
        # 150s game in milliseconds, deterministically. Keep new code calling
        # self._now() rather than time.time() so the sim stays in sync.
        self._now = clock

        self.DEBUG = debug

        # Key into PLAYER_ZONES/PLAYER_CAMS, or None if this station never
        # requires a player to be standing beside it.
        self.player_zone = player_zone
        self.player_last_seen = 0

        self.cook_one = cook_one
        self.target = None
        self.target_last_seen = 0

        # State machine
        self.state = self.READY

        #   tag -> {"accum": float, "last_seen": float, "last_tick": float}
        self.scans: dict[int, dict] = {}

        # tags ready for combining (uses a dictionary to track last_seen frames on combinable tags)
        self.combine_ready: dict[int, int] = {}

    def contains(self, px: float, py: float) -> bool:
        """Is the point (full-frame pixel coords) inside this station's region?"""
        return self.x <= px < self.x + self.w and self.y <= py < self.y + self.h

    def reset(self):
        """Forget everything from the last round (used when a new one starts).

        The simulator's clock goes back to 0 each round, so a time left over
        from the last one would look like it is still to come.
        """
        self.state = self.READY
        self.scans.clear()
        self.combine_ready.clear()
        self.target = None
        self.target_last_seen = 0
        self.player_last_seen = 0

    def shift_time(self, delta: float):
        """Push every wall-clock anchor forward by `delta` seconds.

        Called on resume so time spent paused is discounted: scan accumulators,
        grace-period timers and combine timeouts continue from exactly where
        they were instead of treating the pause as elapsed game time.
        """
        self.player_last_seen += delta
        self.target_last_seen += delta
        for sc in self.scans.values():
            sc["last_seen"] += delta
            sc["last_tick"] += delta
        for tag in self.combine_ready:
            self.combine_ready[tag] += delta

    def _ensure_item(self, tag: int) -> Item | None:
        # This is the "nonexistent tag" guard.
        if not self.item_handler.has_item(tag):
            self.item_handler.create_item(tag)
        if not self.item_handler.has_item(tag):
            return None
        return self.item_handler.get_item(tag)

    def _matches(self, tag: int) -> bool:
        """Does this tag's item currently need THIS station (state == type)?"""
        item = self._ensure_item(tag)
        return item is not None and item.state in self.type

    def _is_burning(self, tag: int) -> bool:
        item = self.item_handler.get_item(tag) if self.item_handler.has_item(tag) else None
        return item is not None and item.state in self.burn_type

    def _progress(self, tag: int, accum: float) -> float:
        # Burns run on burn_time; everything else on scan_time.
        duration = self.burn_time if self._is_burning(tag) else self.scan_time
        return 1.0 if duration <= 0 else min(accum / duration, 1.0)
    
    def _combine(self, ids, states_list):
        """sets ids to the given state list and removes them from the ready to combine list"""
        self.item_handler.change_states(ids[0], states_list.copy())
        del self.combine_ready[ids[0]]
        if self.combine_both:
            self.item_handler.change_states(ids[1], states_list.copy())
        else:
            # Must be a list of stages: change_states pops stage 0 and picks
            # from it, so ["trash"] would select a single character.
            self.item_handler.change_states(ids[1], [["trash"]])
        del self.combine_ready[ids[1]]

    def _filter_burn_scans(self):
        """removes all tags from scans except those that are burning, returns number of deleted tags"""
        to_delete = []
        for tag in self.scans:
            if not self._is_burning(tag):
                to_delete.append(tag)
        for tag in to_delete:
            del self.scans[tag]
        return len(to_delete)
    
    def get_tags(self):
        """returns a set of all ids in the station"""
        #Code may lead to duplicate ids if an item is moved to another station before this station forgets it
        ids = {id for id in self.scans.keys()}
        ids.update(self.combine_ready.keys())
        return ids
    
        



    def _tick(self, ids: list[int], player_present: bool = True):
        """
        ids: the tag ids whose centers fall inside this station's region this
        frame, detected once on the full frame by the caller.

        player_present: whether a player is standing beside this station this
        frame. Stations that don't require a player leave it True.

        Returns per-tag progress + the tags that finished a scan
        this tick.
        """
        now = self._now()

    
        reset = False

        # No player beside the station -> wipe all progress. Scans restart from
        # zero when the player returns and the item is still present.
        if not player_present:
            if now - self.player_last_seen > GRACE_SECONDS:
                # self.scans.clear()
                wiped = self._filter_burn_scans()
                if self.DEBUG and (wiped > 0):
                    print(f"[SCAN RESET] Station={self.name} player left zone "
                        f"(dropped {wiped} scan(s))")
                self.state = self.READY
                self.target = None
                reset = bool(wiped)
                self.combine_ready.clear()
        else:
            self.player_last_seen = now
        present_ids = set(ids)

        #When in cook_one mode, filter out all scans that aren't the target, ready to combine, or burnable
        if self.cook_one and player_present:
            #Case we have no target and need to pick a new one
            if self.target is None:
                for tag in ids:
                    if self._matches(tag) and not (tag in self.combine_ready) and not (self.item_handler.item_state(tag) in self.burn_type):
                        self.target = tag
                        break
            if not self.target is None:
            #Case we have a target but we don't see it
                if not self.target in ids:
                    if now - self.target_last_seen > GRACE_SECONDS:
                        self.target = None
                        self.scans.clear()
            #Case we have a target and we see it
                if self.target in ids:
                    self.target_last_seen = now
                # Keep the target plus anything combine-ready or burning. Rebuilt
                # in place: removing while iterating skipped tags.
                ids[:] = [
                    tag for tag in ids
                    if tag == self.target
                    or tag in self.combine_ready
                    or self._is_burning(tag)
                ]


        # Start a scan for any present, matching item we aren't already tracking.

        for tag in ids:
            if tag in self.scans:
                continue
            if self.cook_one:
                if (tag == self.target) and (player_present):
                    self.scans[tag] = {"accum": 0.0, "last_seen": now, "last_tick": now}
                    if self.DEBUG:
                        print(f"[SCAN START] Station={self.name} Tag={tag} scan_time={self.scan_time}")
            else:
                if self._matches(tag) and (player_present):
                    self.scans[tag] = {"accum": 0.0, "last_seen": now, "last_tick": now}
                    if self.DEBUG:
                        print(f"[SCAN START] Station={self.name} Tag={tag} scan_time={self.scan_time}")
            if (self._is_burning(tag)) and (self._matches(tag)):
                self.scans[tag] = {"accum": 0.0, "last_seen": now, "last_tick": now}
                if self.DEBUG:
                    print(f"[BURN SCAN START] Station={self.name} Tag={tag} scan_time={self.scan_time}")

        seen_combine_ready = []
        for tag in ids:
            if (tag in self.combine_ready):
                self.combine_ready[tag] = now #resets grace period if we see the tag
                seen_combine_ready.append(tag)

        #true on frames a tag is added to combinable, so we don't keep running inefficent combining code
        new_combine_ready = False
        completed: list[int] = []
        burnt: list[int] = []

        for tag in list(self.scans.keys()):
            sc = self.scans[tag]

            present = tag in present_ids

            if present:
                sc["accum"] += now - sc["last_tick"]
                sc["last_seen"] = now
                sc["last_tick"] = now
            else:
                # Paused: freeze last_tick so the gap isn't counted on resume.
                sc["last_tick"] = now
                if (now - sc["last_seen"]) > GRACE_SECONDS:
                    if self.DEBUG:
                        print(
                            f"[SCAN DROP] Station={self.name} Tag={tag} gone>{GRACE_SECONDS}s "
                            f"(lost {sc['accum']:.1f}/{self.scan_time}s)"
                        )
                    del self.scans[tag]
                continue

            #process completed tags
            if self._progress(tag, sc["accum"]) >= 1.0:
                self.target = None
                if self.DEBUG:
                    print(f"[SCAN FINISH] Station={self.name} Tag={tag} seen_time={sc['accum']:.3f}")
                if self.item_handler.get_item(tag).state in self.burn_type:
                    self.item_handler.burn_item(tag)
                    burnt.append(tag)
                elif self.item_handler.get_item(tag).state in self.combinable:
                    self.combine_ready[tag] = now
                    seen_combine_ready.append(tag)
                    new_combine_ready = True
                else:
                    self.target = None
                    self.item_handler.advance_item(tag)
                    completed.append(tag)
                del self.scans[tag]

        #process combinations
        if new_combine_ready and len(self.combine_ready) > 1:
            for i, j in itertools.permutations(self.combine_ready, 2):
                i_state = self.item_handler.get_item(i).state
                j_state = self.item_handler.get_item(j).state
                if (i_state == j_state): continue
                for combination in COMBINATIONS:
                    if (i_state == combination["base"]) and (j_state == combination["add_on"]):
                        if self.DEBUG:
                            print(f"\033[92m[COMBINING]\033[0m Station={self.name} Tags={i},{j} Combination={combination}")
                        self._combine([i,j], combination["states"])
                        completed.append(i)
                        completed.append(j)

        deleted_tags = []
        for tag in self.combine_ready:
            if not tag in seen_combine_ready:
                if now - self.combine_ready[tag] > GRACE_SECONDS:
                    deleted_tags.append(tag)

        for tag in deleted_tags:
            if self.DEBUG:
                print(f"[FORGETTING] Station={self.name} Tag={tag}")
            del self.combine_ready[tag]

        scans_progress = {tag: self._progress(tag, sc["accum"]) for tag, sc in self.scans.items()}
        # A scan is a "burn" when the item's current stage is in this station's
        # burn_type -- the UI drains the bar red instead of filling it blue.
        burning = {tag: self._is_burning(tag) for tag in self.scans}
        combining = {tag: self.item_handler.item_state(tag) in self.combinable for tag in self.scans}
        self.state = self.SCANNING if self.scans else self.READY

        return {
            "state": self.state,
            "scans": scans_progress,   # tag -> 0..1 for every active scan
            "burning": burning,        # tag -> True if this scan is a burn
            "combining": combining,
            "completed": completed,
            "burnt" : burnt,
            "ids": ids,
            "gated": self.player_zone is not None,
            "player_present": player_present,
            "reset_by_player": reset,
            "combine_ready": self.combine_ready
         }


def build_stations(item_handler, clock=time.time, debug=False) -> dict[str, Station]:
    """Every station in config.STATION_DEFS, by its "1" / "2a" / "2b" / "3" key.

    The live game, the bridge and the headless sim all build theirs here, so a
    new Station option only needs passing on once.
    """
    return {
        NAME_TO_STYPE[d["name"]]: Station(
            name=d["name"],
            x=d["x"], y=d["y"], w=d["w"], h=d["h"],
            scan_time=d["scan_time"],
            burn_time=d.get("burn_time", d["scan_time"]),
            type=d["type"],
            burn_type=d["burn_type"],
            combinable=d["combinable"],
            item_handler=item_handler,
            player_zone=d.get("player_zone"),
            cook_one=d.get("cook_one"),
            combine_both=d.get("combine_both"),
            debug=debug,
            clock=clock,
        )
        for d in STATION_DEFS
    }
