function J = compute_jacobian(q)
% Input:
%   q - 6x1 vector of joint angles (radians)
% Compute Numerical Jacobian using finite differences

    delta = 1e-6;
    
    T_current = forward_kinematics(q);
    pos_current = T_current(1:3, 4);
    R_current = T_current(1:3, 1:3);
    
    J = zeros(6, 6);
    
    for i = 1:6
        q_perturbed = q;
        q_perturbed(i) = q_perturbed(i) + delta;
        
        T_perturbed = forward_kinematics(q_perturbed);
        pos_perturbed = T_perturbed(1:3, 4);
        R_perturbed = T_perturbed(1:3, 1:3);
        
        J(1:3, i) = (pos_perturbed - pos_current) / delta;
        
        R_diff = R_perturbed * R_current';
        S = R_diff - eye(3);
        J(4:6, i) = [S(3,2); S(1,3); S(2,1)] / delta;
    end
end