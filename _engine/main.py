#!/usr/bin/env python3
"""
Four-detector (division-of-amplitude) polarimeter.

    Source --> NPBS --+--> [PBS] --T--> Top    (A_H)
                      |           --R--> Left   (A_V)      arm A, no QWP
                      |
                      +--> [QWP] [PBS] --T--> Right  (B_H)
                                       --R--> Bottom (B_V) arm B

Edit config.py for all bench constants.

    python main.py          interactive measurement
    python validate.py      bench sign-check
"""

import cli

if __name__ == "__main__":
    cli.run()
