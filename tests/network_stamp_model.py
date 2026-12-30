"""SEDSnet 6 network-stamp helpers for host fixtures."""
from pathlib import Path

from corelib_src import corelib_include

ROOT = Path(__file__).resolve().parents[1]


def header():
    """Core/Inc/network_stamp.h for fixtures that strip project includes:
    CoreLib's seds/core/stamp.h (where the code lives) followed by the
    board's names for it."""
    board = (ROOT / 'Core/Inc/network_stamp.h').read_text()
    board = board.replace('#include "seds/core/stamp.h"\n', '')
    return (corelib_include() / 'seds/core/stamp.h').read_text() + board
