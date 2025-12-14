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