"""weldcell: in-house toolbox for the Borunte BRTIRUS0707A arm (arm-only copy).

Layers (DESIGN.md is in staitinger/welding-robot):
    protocol    JSON-over-TCP client for the Huacheng controller, plus a fake controller
    kinematics  arm model, inverse kinematics, singularity measures, path pre-flight
    frames      transforms, tool / plane / pipe calibration, camera-to-robot calibration
    paths       generic tool path (moves, signals, waits) only
    post        turns a tool path into controller instructions
    safety      the PC-side torque watch (a convenience, not a safety function)

Units everywhere: millimetres, degrees, seconds, mm/s. Radians only inside maths helpers.
"""
__version__ = "0.1.0"
