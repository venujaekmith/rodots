"""CHECK_ENTRY: verify a freshly chosen branch (obstacle? line?) before committing to it."""

from ..config import CFG
from ..geometry import DIR_NAMES
from . import names
from .base import State


class CheckEntryState(State):
    name = names.CHECK_ENTRY

    def enter(self, ctx):
        self.phase = 0      # 0: stationary look, 1: sweep +offset, 2: sweep -offset
        self.frames_left = CFG.mission.entry_check_frames

    def step(self, ctx, frame):
        explorer = ctx.explorer
        node, chosen_d = explorer.pending

        if self.phase == 0:
            self._look(ctx, frame, node, chosen_d)
            return

        if any(frame.bits[1:6]):
            ctx.hw.stop()
            explorer.pending = None
            ctx.odo.dir_idx = chosen_d
            ctx.follower.reset()
            ctx.fsm.go(names.FOLLOW)
            return

        offset = CFG.motion.entry_sweep_offset * (1 if self.phase == 1 else -1)
        if not ctx.rotator.sweep_toward(explorer.target_heading, offset):
            return
        if self.phase == 1:
            self.phase = 2
        else:
            self._give_up(ctx, node, chosen_d)

    def _look(self, ctx, frame, node, chosen_d):
        explorer = ctx.explorer
        ctx.hw.stop()
        self.frames_left -= 1
        if self.frames_left > 0:
            return

        if ctx.obstacle.blocks_entry:
            explorer.pending = None
            print(f"Pre-entry obstacle ({ctx.obstacle.value:.0f}) at Node {node.node_id} "
                  f"{DIR_NAMES[chosen_d]}; marking BLOCKED.")
            ctx.graph.record_failed_branch(node.node_id, chosen_d)
            explorer.step_dfs(node)
        elif any(frame.bits[1:6]):
            explorer.pending = None
            ctx.fsm.go(names.FOLLOW)
        else:
            self.phase = 1

    @staticmethod
    def _give_up(ctx, node, chosen_d):
        ctx.hw.stop()
        ctx.explorer.pending = None
        if chosen_d not in node.links:
            node.branches.pop(chosen_d, None)
            print(f"Pruned phantom branch {DIR_NAMES[chosen_d]} at Node {node.node_id}.")
        else:
            print(f"No line at Node {node.node_id} {DIR_NAMES[chosen_d]} after sweep; marking BLOCKED.")
            ctx.graph.record_failed_branch(node.node_id, chosen_d)
        ctx.explorer.step_dfs(node)

