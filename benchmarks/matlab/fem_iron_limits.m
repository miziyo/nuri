function results = fem_iron_limits(output_folder)
% FEM_IRON_LIMITS  I_d가 √2 I_sc보다 클 때 주 자속과 치 사이 철손을 따로 읽는다.
% 쓰임  fem_iron_limits('결과를 쓸 새 폴더')
% 합성 전류로 경험식 철손이 기준 피크 전류를 넘는 구간과 그 아래를 함께 확인한다.
% lib_electrical_313c_probe의 삼상 전류원과 작은 표를 사용한다. 제품 예제 데이터는 읽지 않는다.
if nargin == 0
    output_folder = tempname;
end
if ~isfolder(output_folder)
    mkdir(output_folder);
end
fprintf('경험식 철손 시험 폴더 %s\n', output_folder);
load_system('ee_lib');
T = simscape_record_tools();
specs = current_tests(T);
results = struct();
for k = 1:numel(specs)
    if isfile(fullfile(output_folder, [specs{k}.name '.csv']))
        error('이미 측정한 파일입니다. 새 폴더를 지정하세요.');
    end
end
for k = 1:numel(specs)
    spec = specs{k};
    results.(spec.name) = record(T, spec, output_folder);
end
end

function spec = make_spec(name, blocks, stop_s, steps, columns, tolerance)
spec = struct('name', name, 'blocks', {blocks}, 'stop_s', stop_s, 'steps', steps, 'columns', {columns}, 'tolerance', tolerance);
end

function text = table_text(values)
text = sprintf('reshape(%s,%s)', mat2str(values(:)', 10), mat2str(size(values)));
end

function block = ramp(name, node, first, last, duration_s)
block = {name, 'fl_lib/Physical Signals/Sources/PS Ramp', {'slope', num2str((last - first)/duration_s, 17), 'initial_output', num2str(first, 17)}, {'R1', node}};
end

function blocks = turn(T, speed)
blocks = {{'Frame', 'fl_lib/Mechanical/Rotational Elements/Mechanical Rotational Reference', {}, {'L1', 'rground'}}
          {'Drive', 'fl_lib/Mechanical/Mechanical Sources/Ideal Angular Velocity Source', {}, {'L1', 'shaft', 'R1', 'speed', 'R2', 'rground'}}; T.constant_signal('Speed', 'speed', speed)};
end

function blocks = phase_currents(T, first, last)
blocks = {};
for k = 1:3
  p = char('a' + k - 1);
  blocks = [blocks; {T.current_source(['Source' p], ['i' p], p); ramp(['Ramp' p], ['i' p], first(k), last(k), 1)}]; %#ok<AGROW>
end
end

function cases = current_tests(T)

source = 'ee_lib/Electromechanical/Permanent Magnet/FEM-Parameterized~PMSM';
file = 'ee.electromech.pmsm.fem_motor.';
root = 'ee.enum.fem_motor.';
ports = {'L1', 'a', 'L2', 'b', 'L3', 'c', 'L4', 'ground', 'R1', 'shaft', 'R2', 'rground'};
common = {'Rs', '.5', 'Inertia', '1e-6', 'angular_position', '0', 'angular_position_specify', 'on', 'angular_position_priority', 'High'};
% 공급 전류의 전체 범위를 포함하는 2차원 표. 바깥으로 외삽한 미분값을 쓰지 않는다.
flat = [common {'N', '4', 'iVec', '[-12 0 4 12]', 'xVec', '[0 20 50 90]', 'dfluxdiMatrix', '[.02 .03 .025 .02;.03 .04 .035 .03;.025 .03 .03 .025;.015 .02 .018 .015]', ...
    'dfluxdxMatrix', '[.1 -.3 .2 .1;.12 -.35 .25 .12;.11 -.33 .22 .11;.08 -.25 .18 .08]', 'Ms', '.002', 'L0', '.004'}];
empirical = {'loss_param', [root 'ironLossesExtended.empirical'], 'losses_oc', '[1 2 3]', 'losses_sc', '[4 5 6]', 'Isc_losses', '3'};
code3 = @(base, scale, factor) table_text(wrap(base + scale*reshape(mod((1:48)*factor, 17), 3, 4, 4)));
three = [common {'SourceFile', [file 'fem_motor_3D'], 'N', '4', 'idVec', '[-3 0 4]', 'iqVec', '[-2 0 1 5]', 'xVec', '[0 20 50 90]', 'dfluxAdiaMatrix3D', code3(.03, .001, 5), ...
    'dfluxAdibMatrix3D', code3(-.004, -.0002, 7), 'dfluxAdicMatrix3D', code3(-.003, -.0002, 3), 'dfluxAdxMatrix3D', code3(-.1, .02, 11), 'TorqueMatrix3D', code3(-1, .2, 13)}];

empirical = [empirical {'f_losses', '20'}];
columns = {'i_d', 'id_A', 'A'; 'i_q', 'iq_A', 'A'; 'angular_velocity', 'w_rad_s', 'rad/s'; ...
    'Vm_losses', 'main_W', 'W'; 'Vd_losses', 'cross_W', 'W'};
currents = phase_currents(T, [-9 5 4], [9 -5 -4]);
% 외부가 정하는 속도와 모터 초기 목표를 같게 둔다. 기본 정지 목표를 강제로 완화하지 않는다.
initial = @(speed) {'angular_velocity', num2str(speed, 17), 'angular_velocity_unit', 'rad/s', ...
    'angular_velocity_specify', 'on', 'angular_velocity_priority', 'High'};
one = @(name, parameters, speed, losses) make_spec(name, ...
    [{{'Device', source, [parameters losses initial(speed)], ports}}; turn(T, speed); currents], 1, 1000, columns, 1e-7);
other = empirical;
other{find(strcmp(other, 'Isc_losses'), 1) + 1} = '1.25';
cases = {one('iron_3d', three, 20, empirical), one('iron_3d_rev', three, -40, empirical), ...
    one('iron_2d', flat, 20, empirical), one('iron_3d_low', three, 10, other)};
end

function values = wrap(values)
% 마지막 각도의 값을 처음 각도의 값과 같게 한다
n = size(values);
flat = reshape(values, [], n(end));
flat(:, end) = flat(:, 1);
values = reshape(flat, n);
end

function data = record(T, spec, output_folder)
model = T.model('iron_', spec.name, @(name) spec, 1);
cleanup = onCleanup(@() close_system(model, 0));
set_param(model, 'RelTol', num2str(spec.tolerance, 17), 'AbsTol', num2str(spec.tolerance / 100, 17), ...
    'SimscapeLogType', 'all', 'SimscapeLogName', 'simlog', 'SimscapeLogToSDI', 'off', 'SimscapeLogLimitData', 'off');
result = sim(model, 'TimeOut', 90);
if numel(result.tout) ~= spec.steps + 1
    error('제한 시간 안에 끝나지 않았습니다 (%d점).', numel(result.tout));
end
data = result.tout(:);
for k = 1:size(spec.columns, 1)
    node = result.simlog.Device.(spec.columns{k, 1});
    values = node.series.values(spec.columns{k, 3});
    times = node.series.time;
    if numel(values) ~= size(data, 1) || ~isequal(times(:), data(:, 1)) || any(~isfinite(values))
        error('출력 시각이나 값이 올바르지 않습니다. %s', spec.name);
    end
    data(:, end + 1) = values(:);
end
names = [{'t_s'}; spec.columns(:, 2)];
file = fopen(fullfile(output_folder, [spec.name '.csv']), 'w');
if file < 0
    error('파일을 열지 못했습니다. %s', spec.name);
end
close_file = onCleanup(@() fclose(file));
fprintf(file, '%s\n', strjoin(names, ','));
fprintf(file, '%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n', data');
fprintf('%s %d점\n', spec.name, size(data, 1));
end
