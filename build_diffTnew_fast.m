function build_diffTnew_fast()
%BUILD_DIFFTNEW_FAST Generate a fast numeric evaluator from diffTnew.mat
%
% This creates diffTnew_fast.m in the current folder. Run once, then
% CalJacobiannew will automatically use it for faster evaluation.

S = load('diffTnew.mat', 'M_theta', 'M_d', 'M_a', 'M_alpha');

syms theta1 theta2 theta3 theta4 theta5 theta6
syms d1 d2 d3 d4 d5 d6
syms a1 a2 a3 a4 a5 a6
syms alpha1 alpha2 alpha3 alpha4 alpha5 alpha6
vars = [theta1 theta2 theta3 theta4 theta5 theta6, ...
    a1 a2 a3 a4 a5 a6, ...
    d1 d2 d3 d4 d5 d6, ...
    alpha1 alpha2 alpha3 alpha4 alpha5 alpha6];

matlabFunction(S.M_theta, S.M_d, S.M_a, S.M_alpha, ...
    'Vars', {vars}, ...
    'File', 'diffTnew_fast', ...
    'Optimize', true);

end
