"""GEM E4 as the MetaUrban ego agent (sim-only). The spec lives in cart_spec.py."""
import math

from .cart_spec import GEM, CartSpec  # noqa: F401  (re-exported)


def register_gem_ego(spec: CartSpec = GEM):
    """Swap MetaUrban's delivery-robot ego for a GEM-E4-sized Ackermann vehicle.

    MetaUrban's DeliveryRobotAgentManager always spawns DeliveryRobot_type['ego'];
    we replace that entry with a subclass carrying the GEM geometry. The class is a
    Bullet raycast vehicle with front-wheel steering, so it has real Ackermann
    kinematics and a real turning radius.
    """
    import metaurban.component.delivery_robot.deliveryrobot_type as drt
    from metaurban.component.delivery_robot.base_deliveryrobot import EgoDeliveryRobot

    class GemE4Ego(EgoDeliveryRobot):
        TIRE_RADIUS = spec.tire_radius
        TIRE_WIDTH = 0.22
        CHASSIS_TO_WHEEL_AXIS = 0.2
        MASS = spec.mass
        LATERAL_TIRE_TO_CENTER = spec.track / 2
        FRONT_WHEELBASE = spec.wheelbase / 2
        REAR_WHEELBASE = spec.wheelbase / 2
        LIGHT_POSITION = (-0.5, 1.4, 0.3)
        # coco model scaled to the cart's footprint: only visible in chase/top-down views
        path = ['coco-gradient.glb', (spec.width / 1.0, spec.length / 1.5, spec.height / 0.9),
                (0, 0, 0), (0, 0, 0)]

        @property
        def LENGTH(self):
            return spec.length

        @property
        def WIDTH(self):
            return spec.width

        @property
        def HEIGHT(self):
            return spec.height

        @property
        def RADIUS(self):
            return math.hypot(spec.length, spec.width) / 2

    drt.DeliveryRobot_type['ego'] = GemE4Ego
    drt.DeliveryRobot_class_to_type[GemE4Ego] = 'ego'   # reverse map used in reset()
    return GemE4Ego
