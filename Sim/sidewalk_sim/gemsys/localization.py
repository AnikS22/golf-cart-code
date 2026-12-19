"""Moved to Software/gem_drive (the cart runtime); this name is an alias so the sim
runs the exact module the cart runs."""
import sys

import gem_drive.localization as _m

sys.modules[__name__] = _m
