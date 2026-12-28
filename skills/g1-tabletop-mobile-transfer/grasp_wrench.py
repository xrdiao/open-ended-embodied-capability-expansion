"""Quasistatic lifting capacity from estimated cylindrical contact geometry."""
import numpy as np
from scipy.optimize import linprog


def lifting_capacity(contacts, radius, friction):
    """Return normalized vertical load and normal shares for three side contacts.

    Each finger has an independent unit normal-force limit. The contact points
    are geometric hypotheses in an object-centered, vertical cylinder frame.
    """
    circle = np.arange(8) * (2 * np.pi / 8)
    wrench = []
    for point in np.asarray(contacts):
        inward = np.r_[-point[:2], 0.]
        inward /= np.linalg.norm(inward)
        lateral = np.cross([0., 0., 1.], inward)
        edges = (inward + friction * (np.cos(circle)[:, None] * lateral
                 + np.sin(circle)[:, None] * np.array([0., 0., 1.])))
        wrench.append(np.c_[edges, np.cross(point / radius, edges)].T)
    wrench = np.concatenate(wrench, axis=1)
    budgets = np.repeat(np.eye(len(contacts)), len(circle), axis=1)
    equality = wrench[[0, 1, 3, 4, 5]]
    fit = linprog(-wrench[2], A_ub=budgets, b_ub=np.ones(len(contacts)),
                  A_eq=equality, b_eq=np.zeros(len(equality)), method='highs')
    if not fit.success:
        return 0., np.zeros(len(contacts))
    return float(-fit.fun), budgets @ fit.x
