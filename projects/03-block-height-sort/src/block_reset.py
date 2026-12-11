"""Move blocks from the place grid back to the pick grid, ready for the next sort run.

Reads experiments/block_state.json written by block_sort.py, so it also works
after a sort run that stopped partway. Uses the same motions and settings as
block_sort.py (no height measurement).

  python3 src/block_reset.py                         # shuffle into the freed pick cells
  BLOCK_RESET_SHUFFLE=0 python3 src/block_reset.py   # back to each block's original cell
  BLOCK_RESET_SEED=1234 python3 src/block_reset.py   # repeat a logged shuffle
"""
from block_sort import main

if __name__ == "__main__":
    main(mode="reset")
