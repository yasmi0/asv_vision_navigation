#!/usr/bin/env python3
"""State machine misi: gerbang (gate_nav) -> foto & parkir (cube_mission)."""
import config as C
from cube_mission import CubeMission
from gate_nav import GateNavigator


class Mission:
    def __init__(self):
        self.nav = GateNavigator()
        self.cube = None
        self.state = 'search_gate'
        self.gates_passed = C.NUM_GATES if C.START_PHASE == 'foto' else 0

    def update(self, pose, blobs, shapes):
        """Return (v, w, event). event: None | 'photo_blue' | 'photo_green' | 'done'."""
        # === FASE GERBANG ===
        if self.gates_passed < C.NUM_GATES:
            self.nav.observe(blobs, pose)
            v, w, passed = self.nav.step(pose)
            if passed:
                self.gates_passed += 1
            self.state = 'approach_gate' if self.nav.lock else 'search_gate'
            return v, w, None

        # === FASE FOTO & FINISH ===
        if self.cube is None:
            self.cube = CubeMission()
        v, w, event = self.cube.step(pose, shapes, blobs)
        self.state = self.cube.state
        return v, w, event