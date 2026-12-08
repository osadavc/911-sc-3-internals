"""Layout of the COMPLETE engine: everything the part modules must agree on.

Engine frame, millimetres, right-handed:
    +X  the car's right
    +Y  up
    +Z  towards the pulley end (the rear of the car)
Origin: crankshaft axis, midway along the six cylinders.

spec.py stays the source for one cylinder (its own frame: +X outward, +Y up,
+Z along the crank). This file says where the six of them go and where
everything else sits. See cad/ENGINE.md for the full contract.

Positions marked REAL come from published sources; the rest are modelling
choices that approximate the real engine.
"""

import json
import math
from pathlib import Path

import spec

# --- cylinders ------------------------------------------------------------
PITCH = 118.0        # REAL bore spacing within a bank
STAGGER = 54.8       # the right bank sits this much nearer the pulley end

# REAL numbering and firing order 1-6-2-4-3-5. "fire" is the global crank angle
# of that cylinder's power-stroke TDC.
CYLINDERS = {
    1: {"bank": "L", "z": 90.6, "fire": 0},
    2: {"bank": "L", "z": -27.4, "fire": 240},
    3: {"bank": "L", "z": -145.4, "fire": 480},
    4: {"bank": "R", "z": 145.4, "fire": 360},
    5: {"bank": "R", "z": 27.4, "fire": 600},
    6: {"bank": "R", "z": -90.6, "fire": 120},
}
# Bank-local frame: R = engine frame, L = engine frame turned 180 deg about +Y.
# In bank-local coordinates BOTH banks have their cylinders at these z, so a
# part that spans a bank can often be one shape used twice.
BANK_CYL_Z = (145.4, 27.4, -90.6)

# --- crankshaft ------------------------------------------------------------
MAIN_Z = (-177.0, -118.0, -59.0, 0.0, 59.0, 118.0, 177.0)   # mains 1 (flywheel, thrust) .. 7
PIN_HALF_Z = 12.2                      # crankpin half width (rod big end is 12.0)
# Direction of each crankpin at global angle 0, degrees CCW from +X.
THROW_DEG = {1: 180.0, 2: 60.0, 3: 300.0, 4: 0.0, 5: 240.0, 6: 120.0}
CRANK_RATIO = -1.0                     # REAL clockwise seen from the pulley end

# --- pulley end of the crank ----------------------------------------------
CRANK_GEAR_Z = 198.0                   # timing gear (28T) centre, 18 wide
DIST_GEAR_Z = 217.0                    # distributor drive gear centre, 14 wide
NOSE_BEARING_Z = (232.0, 250.0)        # "main 8"
PULLEY_SEAL_Z = (250.0, 260.0)         # REAL 30 x 50 x 10 seal
PULLEY_Z = (264.0, 292.0)
PULLEY_R = 65.0
BELT_Z = 276.0                         # centre plane of the V-belt

# --- flywheel end ----------------------------------------------------------
CASE_REAR_Z = -205.0                   # case face the gearbox meets
FLYWHEEL_SEAL_Z = (-205.0, -193.0)     # REAL 90 x 110 x 12 seal
CRANK_FLANGE_Z = -212.0                # flywheel bolts onto this face
FLYWHEEL_Z = (-238.0, -212.0)
RING_GEAR_R = 134.0
CLUTCH_DISC_Z = (-248.0, -239.0)
CLUTCH_R = 112.5                       # REAL 225 mm clutch
PRESSURE_PLATE_Z = (-290.0, -248.0)

# --- intermediate shaft and cam drive ---------------------------------------
IS_AXIS = (0.0, -100.0)                # parallel to the crank, below it
CRANK_GEAR_TEETH, IS_GEAR_TEETH = 28, 48                     # REAL
IS_RATIO = CRANK_GEAR_TEETH / IS_GEAR_TEETH                  # turns opposite to the crank
GEAR_MODULE = 200.0 / (CRANK_GEAR_TEETH + IS_GEAR_TEETH)     # so the gears meet at 100 mm
CHAIN_PITCH = 9.525                    # double-row chain
IS_SPROCKET_TEETH, CAM_SPROCKET_TEETH = 24, 28
CHAIN_Z = {"L": 170.6, "R": 225.4}     # centre plane of each chain
CAM_AXIS = {"L": (-292.0, 0.0), "R": (292.0, 0.0)}
CAM_RATIO = 0.5                        # both cams, engine frame
CAM_HOUSING_Z = (-149.6, 204.4)        # bank-local ends of each cam housing
OIL_PUMP_Z = -150.0                    # on the intermediate-shaft axis

# --- oil return tubes (engine frame) -----------------------------------------
RETURN_TUBE_Z = {"L": (31.6, -86.4), "R": (86.4, -31.6)}
RETURN_TUBE_Y = -95.0
RETURN_TUBE_X = (105.0, 250.0)         # |x| from the case to the cam housing boss
RETURN_TUBE_R = 8.5

# --- fan, belt, ignition -------------------------------------------------------
FAN_AXIS = (0.0, 195.0)
FAN_R = 122.5                          # REAL 245 mm, 11 blades
FAN_BLADES = 11
FAN_HOUSING_R = 140.0
FAN_HOUSING_Z = (188.0, 262.0)
FAN_PULLEY_R = 39.0
FAN_RATIO = -PULLEY_R / FAN_PULLEY_R   # REAL about 1.67 : 1, same way as the crank
_u = (-0.9404, 0.3401, 0.0)
DIST_DIR = _u                          # distributor shaft, pointing out to the cap
DIST_ORIGIN = (0.3401 * 40.0, 0.9404 * 40.0, DIST_GEAR_Z)    # point on its axis beside the crank gear
DIST_BODY_S = (95.0, 225.0)            # distance along the axis: clamp face .. top of cap
DIST_RATIO = 0.5                       # about DIST_DIR (rotor: counter-clockwise from above)


def cyl_location(n):
    """Cylinder-local frame (spec.py) -> engine frame."""
    import build123d as bd
    c = CYLINDERS[n]
    return bd.Location((0, 0, c["z"]), (0, 180 if c["bank"] == "L" else 0, 0))


def bank_location(bank):
    """Bank-local frame -> engine frame."""
    import build123d as bd
    return bd.Location((0, 0, 0), (0, 180 if bank == "L" else 0, 0))


def to_engine(n, p):
    """A point given in cylinder n's local frame, in the engine frame."""
    c = CYLINDERS[n]
    x, y, z = p
    return (-x, y, c["z"] - z) if c["bank"] == "L" else (x, y, c["z"] + z)


def dir_to_engine(n, d):
    x, y, z = d
    return (-x, y, -z) if CYLINDERS[n]["bank"] == "L" else (x, y, z)


def local_phi(n, phi=0.0):
    """Cylinder n's own cycle angle (spec.py convention) at global angle phi."""
    return (phi - CYLINDERS[n]["fire"] + 360.0) % 720.0


def crank_dir(n):
    """Sense of the crankpin in the cylinder-local frame: angle = dir * local_phi."""
    return 1.0 if CYLINDERS[n]["bank"] == "L" else -1.0


def port(n, side):
    """Flange face of a port ('in' or 'ex') on cylinder n, engine frame.

    The face is horizontal (normal +Y for intake, -Y for exhaust). The two M8
    studs stand 18 mm proud of it.
    """
    v = spec.SIDES[side]
    ex, ey, _ = v["port_exit"]
    return {
        "centre": to_engine(n, v["port_exit"]),
        "normal": (0.0, 1.0 if side == "in" else -1.0, 0.0),
        "radius": v["port_r"],
        "studs": [to_engine(n, (ex, ey, z)) for z in v["port_stud_z"]],
    }


def export_json():
    out = {k: v for k, v in globals().items() if k.isupper() and not k.startswith("_")}
    path = Path(__file__).resolve().parent.parent / "src" / "generated" / "layout.json"
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(out, indent=1))
    return path


if __name__ == "__main__":
    print(export_json())
