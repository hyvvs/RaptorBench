"""Analytic SIH reference path, independent of flight commands after first sighting."""
from math import sin, cos
import numpy as np


def displacement(velocity, elapsed, since_first):
    # Turn away from the northern fence after the first diversion. The same
    # incoming tangent is used by both the baseline and the new controller.
    t=max(0.,elapsed-8.)
    rate=.035
    angle=rate*t
    right=np.array([velocity[1],-velocity[0]])
    return velocity*(since_first-t+sin(angle)/rate) - right*((1.-cos(angle))/rate)


def ambiguous(elapsed):
    return any(t<=elapsed<t+.35 for t in (2.2,45.,86.))


def vertical_echoes(obstacles, pose, elapsed, now, direction, right):
    """Inject two independent point reflectors, fixed in world coordinates
    once they appear. Return forward, right, down in the level frame.
    """
    position=np.array([pose.east,pose.north])
    velocity=np.array([pose.east_mps,pose.north_mps])
    for index,(start,offset) in enumerate(((20.,-4.5),(65.,4.5))):
        if elapsed>=start and len(obstacles)==index:
            course=velocity/np.linalg.norm(velocity)
            point=position+41.5*course+6.7*np.array([course[1],-course[0]])
            obstacles.append(dict(east_m=float(point[0]),north_m=float(point[1]),
                                  altitude_amsl_m=pose.alt+offset,offset_m=offset,
                                  elapsed_s=elapsed,monotonic_s=now))
    for contact in obstacles:
        # Match the 98 ms sweep midpoint correction on the original echo.
        away=np.array([contact['east_m'],contact['north_m']])-position+.049*velocity
        down=pose.alt-contact['altitude_amsl_m']
        if away@away+down*down<=95.**2:
            yield [away@direction,away@right,down]
