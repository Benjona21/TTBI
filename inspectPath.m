function inspectPath(vec, name)
%INSPECTPATH Quick inspection of a path vector
%   Usage: inspectPath(Calc.Veh(1).x_path, 'x_path');

if nargin < 2
    name = 'vector';
end

% Basic info
fprintf('\nInspecting %s\n', name);
fprintf('  Size: [%s]\n', num2str(size(vec)));
fprintf('  Length: %d\n', numel(vec));
fprintf('  Class: %s\n', class(vec));

% First/last values
disp(['  First 5: ', num2str(vec(1:min(5,end)))]);
disp(['  Last  5: ', num2str(vec(max(1,end-4):end))]);

% Range
fprintf('  Min: %.6g, Max: %.6g\n', min(vec), max(vec));

% Step analysis
if numel(vec) > 1
    diffs = diff(vec(:));
    fprintf('  Mean step: %.6g, Std step: %.6g\n', mean(diffs), std(diffs));
    fprintf('  Monotonic increasing: %d\n', all(diffs >= 0));
    fprintf('  Monotonic decreasing: %d\n', all(diffs <= 0));
end

end
