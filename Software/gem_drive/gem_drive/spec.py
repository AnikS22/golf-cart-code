"""GEM E4 physical spec, dependency-free (also used by the deployable driving stack).

Every number here mirrors Hardware/cart_parameters.md (canonical source:
Sim/Cartagena_GEM_E4_workspace/ros2_ws/src/gem_sim/urdf/cart_parameters.xacro).
If you change the cart, change the xacro first, then this file.
"""
import math
from dataclasses import dataclass


@dataclass(frozen=True)
class CartSpec:
    length: float = 3.05          # m, stock GEM e4
    width: float = 1.40           # m
    height: float = 2.00          # m, with hardtop
    wheelbase: float = 1.83       # m
    track: float = 1.27           # m
    tire_radius: float = 0.305    # m
    mass: float = 709.0           # kg curb
    max_steer_deg: float = 28.0   # road-wheel angle, stock GEM
    # base_link = vehicle centre (xacro convention); cameras relative to it
    cam_x: float = 0.45           # WINDSHIELD_X_M
    cam_z: float = 1.50           # WINDSHIELD_Z_M
    narrow_fov_deg: float = 60.0  # Leopard IMX390 front mono
    wide_fov_deg: float = 110.0   # ZED 2i front stereo (left)
    max_accel: float = 1.6        # m/s², GEM e4 0→25 mph ≈ 7 s
    max_decel: float = 3.0        # m/s², ~0.3 g full braking (Kar-Tech actuator on hydraulic)
    # Bullet raycast-vehicle tuning that reproduces the two numbers above (measured,
    # see README "Calibration"): brake is linear ≈0.28 m/s² per unit below ~15, then
    # wheels lock/skid and it goes non-physical — keep it in the linear range.
    sim_engine_force: float = 285.0
    sim_brake_force: float = 10.7
    vmax_phase1: float = 5 * 0.44704   # 5 mph Phase-1 governor
    vmax_lsv: float = 15 * 0.44704     # 15 mph project ceiling

    @property
    def min_turn_radius(self) -> float:
        """Rear-axle turning radius at full lock (bicycle model)."""
        return self.wheelbase / math.tan(math.radians(self.max_steer_deg))

    def footprint_circles(self, n=5):
        """Cover the rectangle with n circles along the long axis.
        Returns (offsets_along_axis_from_centre, radius)."""
        seg = self.length / n
        r = math.hypot(self.width / 2, seg / 2)
        offs = [-self.length / 2 + seg * (i + 0.5) for i in range(n)]
        return offs, r


GEM = CartSpec()
