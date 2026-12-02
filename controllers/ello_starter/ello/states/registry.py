"""The one place that lists which states exist. Add a new state here and nowhere else."""

from . import names
from .align_line import AlignLineState
from .approach import ApproachState
from .base import StateMachine
from .check_entry import CheckEntryState
from .finish import FinishState, StoppedState
from .follow import FollowState
from .turn import AbortTurnState, TurnState

ALL_STATES = (
    FollowState, ApproachState, TurnState, CheckEntryState,
    AlignLineState, AbortTurnState, FinishState, StoppedState,
)


def build_state_machine(ctx):
    fsm = StateMachine(ctx, [cls() for cls in ALL_STATES])
    fsm.go(names.FOLLOW)
    return fsm
