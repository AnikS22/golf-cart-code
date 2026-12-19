"""PRIVILEGED, SIM-ONLY code: it reads the simulator's ground truth (exact sidewalk
map, every pedestrian's position and velocity, the true pose).

Allowed uses:
  1. making TRAINING LABELS for the camera model (teacher.py)
  2. SCORING a run (metrics in run_system.py)

Never allowed: feeding the driving stack. gemsys/autonomy.py must not import this
package, and test_boundary.py checks that.
"""
