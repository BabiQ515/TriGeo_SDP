 
function distances = calculate_Dis_plane(A, B, opts)
% CALCULATE_DIS Compute point-to-plane distances from point cloud B to A
%
% INPUT:
%   A       - Reference point cloud (N x 3)
%   B       - Query point cloud (M x 3)
%   opts    - (optional) struct with fields:
%               .k        - Number of neighbors (default: 10)
%               .sigma    - Gaussian weight scale (default: mean NN distance)
%               .min_sv   - Minimum singular value ratio (default: 1e-3)
%               .display  - 'off' or 'on' for visualization (default: 'off')
%
% OUTPUT:
%   distances - M x 1 vector of point-to-plane distances

    % Default options
    if nargin < 3
        opts = struct();
    end
    if ~isfield(opts, 'k'), opts.k = 10; end
    if ~isfield(opts, 'sigma')
        % Estimate sigma as mean nearest neighbor distance in A
        try
            Mdl_temp = KDTreeSearcher(A);
            [~, D] = knnsearch(Mdl_temp, A, 'K', 2);
            if isempty(D) || size(D, 2) < 2
                error('Cannot compute sigma: point cloud A is empty or too small.');
            end
            opts.sigma = mean(D(:,2));
        catch
            % Fallback: use point cloud range
            opts.sigma = max(max(abs(A))) / 10;
            warning('Failed to compute sigma, using default: %.4f', opts.sigma);
        end
    end
    if ~isfield(opts, 'min_sv'), opts.min_sv = 1e-3; end
    if ~isfield(opts, 'display'), opts.display = 'off'; end

    % Input validation
    if size(A, 2) ~= 3 || size(B, 2) ~= 3
        error('Point clouds A and B must be N x 3 and M x 3 matrices.');
    end
    if size(A, 1) < opts.k
        error('Point cloud A has %d points, less than k=%d.', size(A, 1), opts.k);
    end
    if isempty(B)
        error('Point cloud B is empty.');
    end

    % Debug: print sizes and sigma
    fprintf('Size of A: %dx%d\n', size(A));
    fprintf('Size of B: %dx%d\n', size(B));
    fprintf('Sigma: %.4f\n', opts.sigma);

    % Build KDTree for A
    Mdl = KDTreeSearcher(A);

    % Batch KNN search for all points in B
    [idx, dists] = knnsearch(Mdl, B, 'K', opts.k);

    distances = zeros(size(B, 1), 1);
    for i = 1:size(B, 1)
        % Get neighbors
        neighbors = A(idx(i,:), :);
        distances_i = dists(i,:);

        % Gaussian weights
        weights = exp(-distances_i.^2 ./ (2 * opts.sigma^2)); % Use ./ for element-wise division
        weights = weights / sum(weights); % Normalize

        % Weighted PCA for plane fitting
        mu = sum(neighbors .* weights', 1) / sum(weights); % Weighted mean
        C = (neighbors - mu) .* sqrt(weights'); % Weighted centered points
        [~, S, V] = svd(C, 'econ');

        % Check for degeneracy
        if S(3,3) / S(1,1) < opts.min_sv
            % Try larger neighborhood
            [idx_i, dists_i] = knnsearch(Mdl, B(i,:), 'K', opts.k * 2);
            neighbors = A(idx_i, :);
            weights = exp(-dists_i.^2 ./ (2 * opts.sigma^2));
            weights = weights / sum(weights);
            mu = sum(neighbors .* weights', 1) / sum(weights);
            C = (neighbors - mu) .* sqrt(weights');
            [~, S, V] = svd(C, 'econ');
            if S(3,3) / S(1,1) < opts.min_sv
                warning('Degenerate neighborhood at point %d, distance set to NaN', i);
                distances(i) = NaN;
                continue;
            end
        end

        % Normal vector (smallest singular vector)
        normal = V(:, end);

        % Point-to-plane distance
        distances(i) = abs(dot(B(i,:) - mu, normal));
    end

    % Handle NaN distances
    if any(isnan(distances))
        valid_distances = distances(~isnan(distances));
        if isempty(valid_distances)
            error('All distances are NaN, check point cloud A or increase k.');
        end
        distances(isnan(distances)) = median(valid_distances);
        warning('Replaced %d NaN distances with median: %.4f', ...
            sum(isnan(distances)), median(valid_distances));
    end

    % Statistics
    mean_dist = mean(distances);
    std_dist = std(distances);
    fprintf('Mean point-to-plane distance: %.4f mm\n', mean_dist);
    fprintf('Std of point-to-plane distance: %.4f mm\n', std_dist);

    % Optional visualization
    if strcmp(opts.display, 'on')
        figure;
        scatter3(A(:,1), A(:,2), A(:,3), 5, 'r', 'filled'); hold on;
        scatter3(B(:,1), B(:,2), B(:,3), 5, distances, 'filled');
        colormap(parula); colorbar;
        title('Point-to-Plane Distances');
        xlabel('X (mm)'); ylabel('Y (mm)'); zlabel('Z (mm)');
        axis equal; grid on;
    end
end
 