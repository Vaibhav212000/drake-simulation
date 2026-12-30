"""The robot's "hand": a soft spring and damper between a moving target and the peg."""
import numpy as np
from pydrake.all import AbstractValue, ExternallyAppliedSpatialForce, LeafSystem, RotationMatrix, SpatialForce

K = np.array([1000., 1000., 2000.])      # spring, N/m: soft sideways (x, y), firmer downwards (z)
D = np.array([31., 31., 44.])            # damper, N s/m: about critical for a 246 g peg, so no bouncing
KR, DR = np.array([50., 50., 1.]), np.array([.2, .2, .007])   # the same against tilting: N m/rad, N m s/rad

class Hand(LeafSystem):
    """force = K * (target - peg position) - D * peg speed.   target(t) returns [x, y, z] in metres."""
    def __init__(self, plant, body, target, tilt=0.0, stiffer=1.0):
        super().__init__(); self.i, self.target = body.index(), target
        self.R, self.s = RotationMatrix.MakeYRotation(tilt), stiffer      # tilt the hand holds, rad; stiffer: multiplies KR
        self.X = self.DeclareAbstractInputPort("poses", plant.get_body_poses_output_port().Allocate())
        self.V = self.DeclareAbstractInputPort("speeds", plant.get_body_spatial_velocities_output_port().Allocate())
        self.DeclareAbstractOutputPort("force", lambda: AbstractValue.Make([ExternallyAppliedSpatialForce()]), self.calc)

    def calc(self, context, out):
        X, V = self.X.Eval(context)[self.i], self.V.Eval(context)[self.i]
        force = K * (self.target(context.get_time()) - X.translation()) - D * V.translational()
        turn = (X.rotation() @ self.R.inverse()).ToAngleAxis()
        e = ExternallyAppliedSpatialForce(); e.body_index = self.i; e.p_BoBq_B = np.zeros(3)
        e.F_Bq_W = SpatialForce(-self.s * KR * turn.angle() * turn.axis() - self.s**0.5 * DR * V.rotational(), force)
        out.set_value([e])

def add_hand(builder, plant, body, target, tilt=0.0, stiffer=1.0):
    hand = builder.AddSystem(Hand(plant, body, target, tilt, stiffer)); hand.set_name("hand")
    builder.Connect(plant.get_body_poses_output_port(), hand.GetInputPort("poses"))
    builder.Connect(plant.get_body_spatial_velocities_output_port(), hand.GetInputPort("speeds"))
    builder.Connect(hand.get_output_port(), plant.get_applied_spatial_force_input_port())
    return hand
