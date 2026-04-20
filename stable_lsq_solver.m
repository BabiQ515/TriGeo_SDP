function X = stable_lsq_solver(Mi_set, Dset,T_part,T_se, varargin)
%STABLE_LSQ_SOLVER 稳定求解最小二乘问题，自动检测病态
%
% X = stable_lsq_solver(Mi_set, Dset)
% X = stable_lsq_solver(Mi_set, Dset, 'lambda', 1e-4, 'cond_thresh', 1e6)
%
% 输入参数：
%   Mi_set      系数矩阵 (m x n)
%   Dset        目标向量 (m x 1)
%
% 可选参数（参数对）：
%   'lambda'        正则化参数（默认 1e-4）
%   'cond_thresh'   条件数阈值（默认 1e6）

% 参数解析
p = inputParser;
addParameter(p, 'lambda', 1e-4);
addParameter(p, 'cond_thresh', 1e6);
parse(p, varargin{:});
lambda = p.Results.lambda;
cond_thresh = p.Results.cond_thresh;

% 获取尺寸信息
[m, n] = size(Mi_set);
assert(size(Dset, 1) == m, 'Mi_set 和 Dset 行数不一致');

% 判断是否病态
cond_num = cond(Mi_set);
fprintf('[Info] Matrix condition number: %.2e\n', cond_num);

if cond_num > cond_thresh && cond_num < 1e18
    fprintf('[Info] Matrix is ill-conditioned, using Ridge Regression (lambda=%.1e)...\n', lambda);
    % 岭回归
    X = (Mi_set' * Mi_set + lambda * eye(n)) \ (Mi_set' * Dset);
elseif  cond_num > 1e22
    cvx_begin quiet
    variable u0
    variable u2
    variable X(36)
    Rpart = T_part(1:3,1:3)*(eye(3)-[  0   -X(6)  X(5);X(6)  0    -X(4);-X(5) X(4)   0]);
    Rse = T_se(1:3,1:3)*(eye(3)-[  0   -X(33)  X(32);X(33)  0    -X(31);-X(32) X(31)   0]);
    f1 = Rpart(1)^2+Rpart(2)^2+Rpart(3)^2+Rpart(4)^2+Rpart(5)^2+Rpart(6)^2+Rpart(7)^2+Rpart(8)^2+Rpart(9)^2-3; %% 正交矩阵约束
    f2 = Rse(1)^2+Rse(2)^2+Rse(3)^2+Rse(4)^2+Rse(5)^2+Rse(6)^2+Rse(7)^2+Rse(8)^2+Rse(9)^2-3; %% 正交矩阵约束
    minimize( norm(Mi_set*X - Dset)^2 + lambda * norm(X,1)  )
    subject to
    f1<=u0;
    f2<=u2;     
    cvx_end

else
    fprintf('[Info] Matrix is well-conditioned, using direct least squares (\\)...\n');
    % 直接最小二乘
    X = Mi_set \ Dset;
end

end
