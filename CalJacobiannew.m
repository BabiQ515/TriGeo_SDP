function J = CalJacobiannew(theta_values, D_theta0, D_d0, D_a0, D_alpha0)
%CALJACOBIANNEW Optimized Jacobian computation with cached symbolic data
%
% Fast path:
%   If diffTnew_fast.m exists, it is used directly (pure numeric, fastest).
% Fallback path:
%   Use cached matlabFunction handles or subs on symbolic arrays.

persistent initialized useFastFile fastFcn ...
    M_theta M_d M_a M_alpha symVars fM_theta fM_d fM_a fM_alpha useFcn ...
    a0 d0 alpha0 lastVals lastJ

if isempty(initialized)
    useFastFile = false;
    if exist('diffTnew_fast', 'file') == 2
        try
            fastFcn = str2func('diffTnew_fast');
            useFastFile = true;
        catch
            useFastFile = false;
        end
    end

    if ~useFastFile
        S = load('diffTnew.mat', 'M_theta', 'M_d', 'M_a', 'M_alpha');
        M_theta = S.M_theta;
        M_d = S.M_d;
        M_a = S.M_a;
        M_alpha = S.M_alpha;

        % Create symbolic variable list once for fast substitution / function handles.
        syms theta1 theta2 theta3 theta4 theta5 theta6
        syms d1 d2 d3 d4 d5 d6
        syms a1 a2 a3 a4 a5 a6
        syms alpha1 alpha2 alpha3 alpha4 alpha5 alpha6
        symVars = [theta1 theta2 theta3 theta4 theta5 theta6, ...
            a1 a2 a3 a4 a5 a6, ...
            d1 d2 d3 d4 d5 d6, ...
            alpha1 alpha2 alpha3 alpha4 alpha5 alpha6];

        % Try to build numeric function handles once to avoid repeated subs.
        useFcn = true;
        try
            fM_theta = matlabFunction(M_theta, 'Vars', {symVars});
            fM_d = matlabFunction(M_d, 'Vars', {symVars});
            fM_a = matlabFunction(M_a, 'Vars', {symVars});
            fM_alpha = matlabFunction(M_alpha, 'Vars', {symVars});
        catch
            useFcn = false;
        end
    end

    a0 = [0, -424.5, -392.25, 0.0, 0.0, -0.0];
    d0 = [89.159, 0.00, 0.00, 109.15, 94.65, 82.23];
    alpha0 = deg2rad([90, 0, 0, 90, -90, 0]);

    initialized = true;
end

% Ensure row vectors
theta_values = theta_values(:).';
D_theta0 = D_theta0(:).';
D_d0 = D_d0(:).';
D_a0 = D_a0(:).';
D_alpha0 = D_alpha0(:).';

a_values = a0 - D_a0;
d_values = d0 - D_d0;
alpha_values = alpha0 - D_alpha0;
theta_values = theta_values - D_theta0;

vals = [theta_values, a_values, d_values, alpha_values];

% Simple last-call cache (useful when repeated calls share the same input)
if ~isempty(lastVals) && isequal(vals, lastVals)
    J = lastJ;
    return;
end

if useFastFile
    [Mt_all, Md_all, Ma_all, Mal_all] = fastFcn(vals);
elseif useFcn
    Mt_all = fM_theta(vals);
    Md_all = fM_d(vals);
    Ma_all = fM_a(vals);
    Mal_all = fM_alpha(vals);
else
    Mt_all = double(subs(M_theta, symVars, vals));
    Md_all = double(subs(M_d, symVars, vals));
    Ma_all = double(subs(M_a, symVars, vals));
    Mal_all = double(subs(M_alpha, symVars, vals));
end

T0e = zhengyundongxue(theta_values, 6);
T0e_inv = T0e \ eye(4);

J = zeros(6, 24);
for i = 1:6
    J1 = T0e_inv * Mt_all(:, :, i);
    J2 = T0e_inv * Md_all(:, :, i);
    J3 = T0e_inv * Ma_all(:, :, i);
    J4 = T0e_inv * Mal_all(:, :, i);
    J(:, 4*i-3:4*i) = [matrixToTwist(J1), matrixToTwist(J2), ...
        matrixToTwist(J3), matrixToTwist(J4)];
end

lastVals = vals;
lastJ = J;

end
