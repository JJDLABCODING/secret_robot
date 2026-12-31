"""The assembled leg at a pose, for looking at. Not for printing."""
from cad import model
from cad.build123d import posed

from leg import leg_left


@model
def leg_left_crouch():
    return posed(leg_left(), "crouch")


if __name__ == "__main__":
    leg_left_crouch()
