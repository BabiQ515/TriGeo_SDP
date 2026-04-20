function J = CalJacobian_dh_fast(theta_values, D_theta0, D_d0, D_a0, D_alpha0)
%CALJACOBIAN_DH_FAST Fast numeric Jacobian using DH derivatives (no symbolic).
% Uses the same DH model as zhengyundongxue.m with beta = 0.

% Ensure row vectors
theta_values = theta_values(:).';
D_theta0 = D_theta0(:).';
D_d0 = D_d0(:).';
D_a0 = D_a0(:).';
D_alpha0 = D_alpha0(:).';

% Nominal DH parameters (same as zhengyundongxue)
a0 = [0, -424.5, -392.25, 0.0, 0.0, -0.0];
d0 = [89.159, 0.00, 0.00, 109.15, 94.65, 82.23];
alpha0 = deg2rad([90, 0, 0, 90, -90, 0]);

% Apply calibration deltas
theta = theta_values - D_theta0;
a = a0 - D_a0;
d = d0 - D_d0;
alpha = alpha0 - D_alpha0;

% Precompute transforms and their derivatives
T = zeros(4,4,6);
dTt = zeros(4,4,6);
dTd = zeros(4,4,6);
dTa = zeros(4,4,6);
dTal = zeros(4,4,6);

for i = 1:6
    [T(:,:,i), dTt(:,:,i), dTd(:,:,i), dTa(:,:,i), dTal(:,:,i)] = ...
        dh_T_and_dT(theta(i), d(i), a(i), alpha(i));
end

% Forward products A_i = T01*...*Ti
A = zeros(4,4,6);
A_prev = eye(4);
for i = 1:6
    A_prev = A_prev * T(:,:,i);
    A(:,:,i) = A_prev;
end

% Backward products B_i = T_{i+1}*...*T6
B = zeros(4,4,6);
B_next = eye(4);
for i = 6:-1:1
    B(:,:,i) = B_next;
    B_next = T(:,:,i) * B_next;
end

T0e = zhengyundongxue(theta, 6);
T0e_inv = T0e \ eye(4);

J = zeros(6, 24);
for i = 1:6
    if i == 1
        A_prev = eye(4);
    else
        A_prev = A(:,:,i-1);
    end

    Mt  = A_prev * dTt(:,:,i)  * B(:,:,i);
    Md  = A_prev * dTd(:,:,i)  * B(:,:,i);
    Ma  = A_prev * dTa(:,:,i)  * B(:,:,i);
    Mal = A_prev * dTal(:,:,i) * B(:,:,i);

    J1 = T0e_inv * Mt;
    J2 = T0e_inv * Md;
    J3 = T0e_inv * Ma;
    J4 = T0e_inv * Mal;

    J(:, 4*i-3:4*i) = [matrixToTwist(J1), matrixToTwist(J2), ...
        matrixToTwist(J3), matrixToTwist(J4)];
end

end

function [T, dTt, dTd, dTa, dTal] = dh_T_and_dT(theta, d, a, alpha)
% DH transform (beta=0) and partial derivatives
ct = cos(theta); st = sin(theta);
ca = cos(alpha); sa = sin(alpha);

T = [ct, -st*ca,  st*sa,  a*ct;
     st,  ct*ca, -ct*sa,  a*st;
     0,      sa,     ca,     d;
     0,       0,      0,     1];

% dT/dtheta
dTt = [-st, -ct*ca,  ct*sa, -a*st;
        ct, -st*ca,  st*sa,  a*ct;
         0,      0,      0,     0;
         0,      0,      0,     0];

% dT/dd
dTd = [0 0 0 0;
       0 0 0 0;
       0 0 0 1;
       0 0 0 0];

% dT/da
dTa = [0 0 0 ct;
       0 0 0 st;
       0 0 0  0;
       0 0 0  0];

% dT/dalpha
dTal = [0,  st*sa,  st*ca, 0;
        0, -ct*sa, -ct*ca, 0;
        0,     ca,     -sa, 0;
        0,      0,      0, 0];
end
