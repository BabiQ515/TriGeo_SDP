function [X_sparse, info] = solve_tv_lsq(M, D, lambda,lambda2, opts)
%SOLVE_SPARSE_LSQ_L1 Solve L1-regularized least squares using quadprog (QP)
%
%   Solves:  min_X  ||M*X - D||^2 + lambda * ||X||_1
%   via variable splitting and quadratic programming
%
% INPUT:
%   M       - Measurement matrix (m x n)
%   D       - Observation vector (m x 1)
%   lambda  - Regularization weight (scalar > 0)
%   opts    - (optional) struct with fields:
%               .Display - 'off' (default), 'iter', etc.
%               .Tol     - solver tolerance (default 1e-8)
%
% OUTPUT:
%   X_sparse - Estimated sparse vector (n x 1)
%   info     - Struct with solver info: .Z, .U, .exitflag, .output

    if nargin < 4
        opts = struct();
    end
    if ~isfield(opts, 'Display'), opts.Display = 'off'; end
    if ~isfield(opts, 'Tol'), opts.Tol = 1e-8; end

    % --- 自动检测并移除MOSEK路径，防止quadprog冲突 ---
    mosekFunc = which('mskoptimset');
    if ~isempty(mosekFunc)
        mosekPath = fileparts(mosekFunc);
        fprintf('检测到 MOSEK 路径: %s\n', mosekPath);
        rmpath(genpath(mosekPath));
        rehash toolboxcache;
        fprintf('已移除 MOSEK 路径，确保使用 MATLAB 自带优化器\n');
    end

    % 验证quadprog路径
    qpPath = which('quadprog');
    fprintf('当前使用 quadprog 路径: %s\n', qpPath);

    [m, n] = size(M);

    % QP问题构造：变量Z=[X;U]
    H = zeros(2*n);
    H(1:n, 1:n) = 2 * (M' * M);

    f = [-2 * M' * D; lambda * ones(n,1)];

    % 不等式约束
    A = [ eye(n), -eye(n);
         -eye(n), -eye(n)];

    b = 1.5*(zeros(2*n,1)+lambda2);

    lb = [-inf(n,1); zeros(n,1)];
    ub = [];

    % 兼容不同MATLAB版本的优化器设置
    try
        qp_opts = optimoptions('quadprog', 'Display', opts.Display, 'TolFun', opts.Tol);
    catch
        qp_opts = optimset('Display', opts.Display, 'TolFun', opts.Tol);
    end

    % 调用quadprog求解
    [Z, ~, exitflag, output] = quadprog(H, f, A, b, [], [], lb, ub, [], qp_opts);

    % 结果拆分
    X_sparse = Z(1:n);
    U = Z(n+1:end);

    % 反馈信息
    info.Z = Z;
    info.U = U;
    info.exitflag = exitflag;
    info.output = output;
end
