function T = forward_kinematics(q)
% Inputs:
%   q - 6x1 joint angles (radians)
% Outputs:
%   T - 4x4 transformation matrix (base to tool plate)

    % UR5e parameters (meters)
    l_b  = 0.163;
    a2   = 0.425;
    a3   = 0.392;
    d4   = 0.133;
    d5   = 0.100;
    l_t = 0.100;

    % DH parameters: [alpha, a, d, theta]
    DH = [    0,   0,   0,  q(1);
           pi/2,   0,   0,  q(2) + pi/2;
              0,  a2,   0,  q(3);
              0,  a3,  d4,  q(4) - pi/2;
          -pi/2,   0,  d5,  q(5);
           pi/2,   0,   0,  q(6)];

    % Compute T_0^6
    T_0_6 = eye(4);
    for i = 1:6
        T_0_6 = T_0_6 * dh_transform(DH(i,1), DH(i,2), DH(i,3), DH(i,4));
    end

    % Add base and tool plate
    T_B_0  = [eye(3), [0; 0; l_b];  0 0 0 1];
    T_6_TP = [eye(3), [0; 0; l_t]; 0 0 0 1];
    
    T = T_B_0 * T_0_6 * T_6_TP;
end