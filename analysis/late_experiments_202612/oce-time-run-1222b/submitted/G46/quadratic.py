"""Small wrapper around the public OSQP 1.0.4 CPU solver."""

import ext_builtin as osqp
import numpy as np
from scipy import sparse


class QuadraticProgram:
    def __init__(self, hessian, gradient, constraints, lower, upper, *, tolerance,
                 iterations, polish=False):
        hessian = sparse.csc_matrix(hessian)
        constraints = sparse.csc_matrix(constraints)
        self.settings = osqp.OSQPSettings()
        osqp.osqp_set_default_settings(self.settings)
        self.settings.verbose = False
        self.settings.eps_abs = tolerance
        self.settings.eps_rel = tolerance
        self.settings.max_iter = iterations
        self.settings.check_termination = 10
        self.settings.polishing = polish
        self.solver = osqp.OSQPSolver(
            osqp.CSC(hessian), gradient, osqp.CSC(constraints),
            self.bounds(lower), self.bounds(upper), *constraints.shape, self.settings,
        )

    @staticmethod
    def bounds(values):
        return np.clip(values, -osqp.OSQP_INFTY, osqp.OSQP_INFTY)

    def update(self, hessian, gradient, constraints, lower, upper):
        self.solver.update_data_vec(gradient, self.bounds(lower), self.bounds(upper))
        self.solver.update_data_mat(hessian, None, constraints, None)

    def solve(self):
        self.solver.solve()
        return self.solver.info.status_val, self.solver.solution.x
