function planetary_landing_steps(name, rtol)
% 050 진단: 기록 시각 201개에 맞춘 ode45 실행의 걸음 수와 scd를 구한다.
% AdditionalOutputTimes + Refine 1이면 tout = 받아들인 걸음 시각 ∪ 기록 시각이다.
warning('off', 'all');
data_folder = fullfile(fileparts(which('simscape_planetary_timing')), '..', 'data');
reference = readmatrix(fullfile(data_folder, ['planetary_reference_' name '.csv']));
model = simscape_planetary([], name);
times = linspace(0, 4, 201);
set_param(model, 'StopTime', '4', 'OutputOption', 'AdditionalOutputTimes', 'Refine', '1', ...
    'OutputTimes', 'linspace(0, 4, 201)', 'ExplicitSolverDiagnosticOptions', 'none', 'SaveFormat', 'Array', ...
    'Solver', 'ode45', 'RelTol', num2str(rtol), 'AbsTol', num2str(1e-3 * rtol));
out = sim(model);
[found, rows] = ismember(round(times * 1e12), round(out.tout' * 1e12));
values = out.yout(rows, :);
worst = 0;
for column = 1:size(values, 2)
    scale = max(abs(reference(:, column + 1)));
    if scale == 0
        scale = 1;
    end
    worst = max(worst, max(abs(values(:, column) - reference(:, column + 1))) / scale);
end
fprintf('%s ode45 rtol %.0e: tout points %d (records found %d), scd %.2f\n', name, rtol, numel(out.tout), sum(found), -log10(worst));
writematrix(out.tout(:), fullfile(getenv('NURI_SCRATCH'), [name '_landing_tout.csv']));
close_system(model, 0);
end
