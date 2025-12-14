function [q, success] = ik_solver(T_target, q_init, max_iter, tol)
% Inputs:
%   T_target - 4x4 homogeneous transformation matrix of desired end-effector pose
%   q_init   - 6x1 vector of initial joint angles (radians)
%   max_iter - Maximum number of iterations
%   tol      - Convergence tolerance for position/orientation error (meters/radians)
%
% Outputs:
%   q       - 6x1 vector of solved joint angles (radians)
%   success - Boolean flag: true if converged within tolerance, false otherwise

    q = q_init;

    for i = 1:max_iter
        T_current = forward_kinematics(q);

        pos_error = T_target(1:3, 4) - T_current(1:3, 4);

        R_target = T_target(1:3, 1:3);
        R_current = T_current(1:3, 1:3);
        R_error = R_target * R_current';
        S = R_error - eye(3);
        orient_error = [S(3,2); S(1,3); S(2,1)];

        error = [pos_error; orient_error];
        
        if norm(error) < tol
            success = true;
            return;
        end

        J = compute_jacobian(q);
        q = q + pinv(J) * error;
        q = wrapToPi(q);
    end

    success = false;
end