function X = solve_regularized_lsq(M, D, lambda)
%SOLVE_REGULARIZED_LSQ  带L2正则化的最小二乘求解
%
%  X = solve_regularized_lsq(M, D)
%  X = solve_regularized_lsq(M, D, lambda)
%
% 输入:
%   M       - 测量矩阵 (m x n)
%   D       - 观测向量 (m x 1)
%   lambda  - L2正则化权重 (标量 >= 0, 可选, 默认0)
%
% 输出:
%   X       - 求解向量 (n x 1)
%

    if nargin < 3
        lambda = 0;
    end
    [~, n] = size(M);

    % 正则化矩阵
    L = lambda * eye(n);

    % 解析解 (M'*M + lambda*I) X = M'*D
    X = (M'*M + L) \ (M'*D);
end
