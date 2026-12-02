"""Translate the on-screen drive buttons to velocity."""

X_SCALE, Y_SCALE, TURN_SCALE = 0.20, 0.16, 0.55


def joy_velocity(axes):
    lateral, forward, turn = axes
    return forward * X_SCALE, lateral * Y_SCALE, turn * TURN_SCALE
