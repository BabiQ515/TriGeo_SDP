function report = validate_jacobian_fast(angleset, D_theta0, D_d0, D_a0, D_alpha0, tol)
%VALIDATE_JACOBIAN_FAST Compare CalJacobian_dh_fast vs CalJacobian.
%
% Usage:
%   report = validate_jacobian_fast();
%   report = validate_jacobian_fast(angleset, D_theta0, D_d0, D_a0, D_alpha0, tol);
%
% Default:
%   - angleset: 5 random poses in [-pi, pi]
%   - D_*: zeros(1,6)
%   - tol: 1e-6 (max absolute error)

if nargin < 1 || isempty(angleset)
    rng(0);
    N = 5;
    angleset = (rand(N,6)*2 - 1) * pi;
end
if nargin < 2 || isempty(D_theta0), D_theta0 = zeros(1,6); end
if nargin < 3 || isempty(D_d0),     D_d0     = zeros(1,6); end
if nargin < 4 || isempty(D_a0),     D_a0     = zeros(1,6); end
if nargin < 5 || isempty(D_alpha0), D_alpha0 = zeros(1,6); end
if nargin < 6 || isempty(tol),      tol      = 1e-6;       end

N = size(angleset,1);
perCase = zeros(N,4); % [maxAbs maxRel rms maxRef]

maxAbs = 0; maxRel = 0; maxRms = 0; maxRef = 0; maxCase = 1;

for k = 1:N
    theta = angleset(k,:);
    tic
    J_ref  = CalJacobian(theta, D_theta0, D_d0, D_a0, D_alpha0);toc
    tic
    J_fast = CalJacobian_dh_fast(theta, D_theta0, D_d0, D_a0, D_alpha0);toc

    diff = J_fast - J_ref;
    abs_err = max(abs(diff(:)));
    ref_max = max(abs(J_ref(:)));
    rel_err = abs_err / max(1, ref_max);
    rms_err = sqrt(mean(diff(:).^2));

    perCase(k,:) = [abs_err, rel_err, rms_err, ref_max];

    if abs_err > maxAbs
        maxAbs = abs_err; maxRel = rel_err; maxRms = rms_err; maxRef = ref_max; maxCase = k;
    end
end

report = struct();
report.maxAbs = maxAbs;
report.maxRel = maxRel;
report.maxRms = maxRms;
report.maxRef = maxRef;
report.maxCase = maxCase;
report.perCase = perCase;
report.tol = tol;

fprintf('Checked %d cases.\n', N);
fprintf('Max abs error: %.3e (case %d)\n', maxAbs, maxCase);
fprintf('Max rel error: %.3e\n', maxRel);
fprintf('Max RMS error: %.3e\n', maxRms);

if maxAbs <= tol
    fprintf('PASS (tol = %.1e)\n', tol);
else
    fprintf('FAIL (tol = %.1e)\n', tol);
end

end
