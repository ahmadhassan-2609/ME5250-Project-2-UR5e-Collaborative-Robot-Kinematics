function plot_robot_frame(q)
% Input:
%   q - 6x1 vector of joint angles (radians)
% Draws UR5e stick figure for animation

    % UR5e link lengths (meters)
    l_b  = 0.163;
    a2   = 0.425;
    a3   = 0.392;
    d4   = 0.133;
    d5   = 0.100;
    l_t = 0.100;

    % DH Parameters: [alpha, a, d, theta]
    DH = [    0,   0,   0,  q(1);
           pi/2,   0,   0,  q(2) + pi/2;
              0,  a2,   0,  q(3);
              0,  a3,  d4,  q(4) - pi/2;
          -pi/2,   0,  d5,  q(5);
           pi/2,   0,   0,  q(6)];

    % Compute transforms
    T = cell(7,1);
    T{1} = eye(4);
    for i = 1:6
        T_i = dh_transform(DH(i,1), DH(i,2), DH(i,3), DH(i,4));
        T{i+1} = T{i} * T_i;
    end

    % Extract rotation matrices
    R1 = T{2}(1:3, 1:3);
    R2 = T{3}(1:3, 1:3);
    R3 = T{4}(1:3, 1:3);
    R5 = T{6}(1:3, 1:3);
    R6 = T{7}(1:3, 1:3);

    % Compute positions incrementally
    P0 = [0; 0; 0];                      % Base
    P1 = P0 + l_b * [0; 0; 1];           % Waist
    P2 = P1 - d4 * R1(:,2);              % Shoulder
    P3 = P2 + a2 * R2(:,1);              % Elbow
    P4 = P3 - d4 * R2(:,3);              
    P5 = P4 + a3 * R3(:,1);              % Wrist 1
    P6 = P5 + d4 * R3(:,3);              % Waist 2
    P7 = P6 + d5 * R5(:,3);              % Wrist 3
    P8 = P7 + l_t * R6(:,3);             % Tip

    points = [P0, P1, P2, P3, P4, P5, P6, P7, P8];

    hold on;

    % Robot links
    plot3(points(1,:), points(2,:), points(3,:), 'b-o', ...
          'LineWidth', 3, 'MarkerSize', 6, 'MarkerFaceColor', 'b');

    % Coordinate frame size
    len = 0.04;

    % Base frame
    quiver3(P0(1), P0(2), P0(3), len, 0, 0, 'r', 'LineWidth', 2, 'MaxHeadSize', 0.5);
    quiver3(P0(1), P0(2), P0(3), 0, len, 0, 'g', 'LineWidth', 2, 'MaxHeadSize', 0.5);
    quiver3(P0(1), P0(2), P0(3), 0, 0, len, 'b', 'LineWidth', 2, 'MaxHeadSize', 0.5);

    % End-effector frame
    quiver3(P8(1), P8(2), P8(3), R6(1,1)*len, R6(2,1)*len, R6(3,1)*len, 'r', 'LineWidth', 2, 'MaxHeadSize', 0.5);
    quiver3(P8(1), P8(2), P8(3), R6(1,2)*len, R6(2,2)*len, R6(3,2)*len, 'g', 'LineWidth', 2, 'MaxHeadSize', 0.5);
    quiver3(P8(1), P8(2), P8(3), R6(1,3)*len, R6(2,3)*len, R6(3,3)*len, 'b', 'LineWidth', 2, 'MaxHeadSize', 0.5);

    hold off;
end