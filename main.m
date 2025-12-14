%% APPENDIX: MATLAB Code | Ahmad Hassan

clear; clc; close all;

% Initial Configuration
q_init = deg2rad([0; -45; -90; -45; 90; 0]);

% Find where end-effector is at initial config
T_init = forward_kinematics(q_init);
p_init = T_init(1:3, 4);
R_init = T_init(1:3, 1:3);

fprintf('Initial end-effector position: [%.3f, %.3f, %.3f]\n', p_init);

% Generate Square Trajectory
% Center the square at current position, in XZ plane
side_length = 0.1;  % 10 cm
positions = generate_square_trajectory(p_init, side_length);
num_points = size(positions, 2);

% Use the current orientation
R_fixed = R_init;

% IK Parameters
max_iter = 100;
tol = 1e-6;

% Solve IK for All Waypoints
fprintf('Solving IK for %d waypoints...\n', num_points);

q_trajectory = zeros(6, num_points);
q_current = q_init;

for i = 1:num_points
    T_target = [R_fixed, positions(:,i); 0 0 0 1];
    [q_sol, success] = ik_solver(T_target, q_current, max_iter, tol);
    
    if ~success
        warning('IK failed at waypoint %d', i);
    end
    
    q_trajectory(:, i) = q_sol;
    q_current = q_sol;
end
fprintf('IK complete.\n');

% Animate
figure('Position', [100, 100, 1000, 800]);

skip = 4;
ee_path = [];

for i = 1:skip:num_points
    cla;
    
    q = q_trajectory(:, i);
    T_current = forward_kinematics(q);
    ee_path = [ee_path, T_current(1:3, 4)];
    
    plot_robot_frame(q);
    hold on;
    
    % Target trajectory
    plot3(positions(1,:), positions(2,:), positions(3,:), 'k--', 'LineWidth', 1.5);
    
    % Traced path
    if size(ee_path, 2) > 1
        plot3(ee_path(1,:), ee_path(2,:), ee_path(3,:), 'r-', 'LineWidth', 2);
    end
    
    % Current target
    plot3(positions(1,i), positions(2,i), positions(3,i), 'go', 'MarkerSize', 10, 'MarkerFaceColor', 'g');
    
    hold off;
    
    grid on;
    axis equal;
    xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
    title('UR5e Square Trajectory Tracking');
    view(135, 25);   
    
    drawnow;
end

function T = dh_transform(alpha, a, d, theta)
% Inputs:
%   alpha - twist angle α_{i-1} (radians)
%   a     - link length a_{i-1} (meters)
%   d     - link offset d_i (meters)
%   theta - joint angle θ_i (radians)
% Output:
%   T - 4x4 homogeneous transformation matrix

    c_theta = cos(theta);
    s_theta = sin(theta);
    c_alpha = cos(alpha);
    s_alpha = sin(alpha);

    T = [c_theta           -s_theta            0           a;
         s_theta*c_alpha    c_theta*c_alpha   -s_alpha    -d*s_alpha;
         s_theta*s_alpha    c_theta*s_alpha    c_alpha     d*c_alpha;
         0                  0                  0           1];
end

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

function plot_robot(q)
% Input:
%   q - 6x1 vector of joint angles (radians)
% Draws a 3D stick figure of the UR5e robot

    % UR5e link lengths (meters)
    l_b = 0.163;
    a2 = 0.425;
    a3 = 0.392;
    d4 = 0.133;
    d5 = 0.100;
    l_t = 0.100;

    % DH Parameters: [alpha, a, d, theta]
    DH = [0        0    0    q(1);
          pi/2     0    0    q(2) + pi/2;
          0        a2   0    q(3);
          0        a3   d4   q(4) - pi/2;
         -pi/2     0    d5   q(5);
          pi/2     0    0    q(6)];

    % Compute transforms to each frame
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
    P6 = P5 + d4 * R3(:,3);              % Wrist 2
    P7 = P6 + d5 * R5(:,3);              % Wrist 3
    P8 = P7 + l_t * R6(:,3);             % Tip

    % Combine points
    points = [P0, P1, P2, P3, P4, P5, P6, P7, P8];

    % Plot robot links
    figure;
    plot3(points(1,:), points(2,:), points(3,:), 'b-o', ...
          'LineWidth', 3, 'MarkerSize', 8, 'MarkerFaceColor', 'b');
    hold on;

    % Axis length for frames
    len = 0.1;
    
    % Base frame (RGB at origin)
    R0 = eye(3);
    quiver3(P0(1), P0(2), P0(3), R0(1,1)*len, R0(2,1)*len, R0(3,1)*len, 'r', 'LineWidth', 2, 'MaxHeadSize', 0.5);
    quiver3(P0(1), P0(2), P0(3), R0(1,2)*len, R0(2,2)*len, R0(3,2)*len, 'g', 'LineWidth', 2, 'MaxHeadSize', 0.5);
    quiver3(P0(1), P0(2), P0(3), R0(1,3)*len, R0(2,3)*len, R0(3,3)*len, 'b', 'LineWidth', 2, 'MaxHeadSize', 0.5);
    
    % End-effector frame (RGB at tool tip)
    quiver3(P8(1), P8(2), P8(3), R6(1,1)*len, R6(2,1)*len, R6(3,1)*len, 'r', 'LineWidth', 2, 'MaxHeadSize', 0.5);
    quiver3(P8(1), P8(2), P8(3), R6(1,2)*len, R6(2,2)*len, R6(3,2)*len, 'g', 'LineWidth', 2, 'MaxHeadSize', 0.5);
    quiver3(P8(1), P8(2), P8(3), R6(1,3)*len, R6(2,3)*len, R6(3,3)*len, 'b', 'LineWidth', 2, 'MaxHeadSize', 0.5);

    hold off;
    grid on;
    axis equal;
    xlim([-0.3, 0.3]);
    ylim([-0.4, 0.2]);
    zlim([0, 1.2]);
    xlabel('X (m)');
    ylabel('Y (m)');
    zlabel('Z (m)');
    title('UR5e Home Configuration');
end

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

function positions = generate_square_trajectory(center, side_length)
% Inputs:
%   center      - [x; y; z] center of square (meters)
%   side_length - length of each side (meters)
%
% Outputs:
%   positions - 3 x N matrix of positions

    half = side_length / 2;
    cx = center(1);
    cy = center(2);
    cz = center(3);

    % Number of points per side (1mm spacing)
    spacing = 0.001;
    num_points_per_side = round(side_length / spacing) + 1;

    % Four corners in XZ plane (Y is constant)
    c1 = [cx - half; cy; cz - half];
    c2 = [cx + half; cy; cz - half];
    c3 = [cx + half; cy; cz + half];
    c4 = [cx - half; cy; cz + half];

    % Generate points along each side
    side1 = linspace_3d(c1, c2, num_points_per_side);
    side2 = linspace_3d(c2, c3, num_points_per_side);
    side3 = linspace_3d(c3, c4, num_points_per_side);
    side4 = linspace_3d(c4, c1, num_points_per_side);

    % Combine
    positions = [side1, side2(:,2:end), side3(:,2:end), side4(:,2:end-1)];

    fprintf('Generated %d trajectory points\n', size(positions, 2));
end


function pts = linspace_3d(p1, p2, n)
% Linearly interpolate between two 3D points
    t = linspace(0, 1, n);
    pts = p1 + (p2 - p1) * t;
end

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
    P6 = P5 + d4 * R3(:,3);              % Wrist 2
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