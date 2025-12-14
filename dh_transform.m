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

