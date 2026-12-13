function make_motor_thermal(output_file)
% 054 시운전: MotorThermalCircuit 예제의 Nuri 케이스를 만든다.
% 손실 표 motor_losses.mat는 MathWorks 예제 파일이라서 저장소에 넣지 않는다.
% 이 함수는 사용자의 예제 폴더에서 표를 읽어 케이스를 만든다. 결과 파일도 커밋하지 않는다.
%
% From File 블록 (선형 보간, 끝 뒤 선형 외삽)을 Nuri repeating_sequence로 옮긴다.
%   1. 기울기가 같은 이웃 구간을 합쳐 꺾이는 점만 남긴다.
%   2. 마지막 구간의 기울기로 100 s 외삽 구간을 붙인다 (t = 1500 s에서 주기가 다시 시작되지 않게).
%   3. 구간이 100개를 넘으면 (블록 한도) 앞부분과 뒷부분 두 블록으로 나누고 sum으로 더한다.
%      앞 블록은 나눈 시각 뒤에 0, 뒤 블록은 나눈 시각 전에 0이다.
examples = fullfile(getenv('USERPROFILE'), 'Documents', 'MATLAB', 'Examples', 'R2026a', 'simscape');
data = load(fullfile(examples, 'MotorThermalCircuitExample', 'motor_losses.mat'));
table = data.ans;
time_s = table(1, :);
names = {'q_stator', 'q_wind', 'q_rotor'};
fid = fopen(output_file, 'w');
cleanup = onCleanup(@() fclose(fid));
fprintf(fid, '# 054 시운전: Simscape 예제 MotorThermalCircuit를 옮긴 케이스.\n');
fprintf(fid, '# make_motor_thermal.m이 motor_losses.mat에서 만든다. 저장소에 넣지 않는다.\n');
fprintf(fid, '# 원본의 cm, cm^2 값은 m, m^2로 바꾼다.\n');
fprintf(fid, '# 출력: 권선, 고정자 철심, 회전자, 케이스, 플랜지, 앞 베어링판, 뒤 베어링판의 온도 [K] 순서.\n');
fprintf(fid, '[case]\nname = "motor_thermal"\nsolver = "system"\n\n');
fprintf(fid, '[simulation]\nt_end = 1500.0\nn_steps = 750\nmethod = "bdf"\n');
fprintf(fid, 'relative_tolerance = 1e-3\nabsolute_tolerance = 1e-3\nmaximum_step = 10.0\n\n');
source_blocks = cell(1, 3);
for row = 1:3
    values = table(row + 1, :);
    [break_times, break_values] = breakpoints(time_s, values);
    slope = (break_values(end) - break_values(end - 1)) / (break_times(end) - break_times(end - 1));
    break_times(end + 1) = break_times(end) + 100;
    break_values(end + 1) = break_values(end) + 100 * slope;
    segment_count = numel(break_times) - 1;
    if segment_count <= 99
        write_sequence(fid, names{row}, 0, break_times, break_values, false);
        source_blocks{row} = names{row};
    else
        split = floor(segment_count / 2) + 1;
        write_sequence(fid, [names{row} '_a'], 0, break_times(1:split), break_values(1:split), true);
        write_sequence(fid, [names{row} '_b'], break_times(split), break_times(split:end), break_values(split:end), true);
        fprintf(fid, '[[block]]\nname = "%s"\ntype = "sum"\nsigns = [1, 1]\n\n', names{row});
        fprintf(fid, '[[connection]]\nfrom = "%s_a:1"\nto = "%s:1"\n\n', names{row}, names{row});
        fprintf(fid, '[[connection]]\nfrom = "%s_b:1"\nto = "%s:2"\n\n', names{row}, names{row});
        source_blocks{row} = names{row};
    end
end
fprintf(fid, '%s', fileread(fullfile(fileparts(mfilename('fullpath')), 'cases', 'motor_thermal_network.toml')));
for row = 1:3
    fprintf(fid, '\n[[connection]]\nfrom = "%s:1"\nto = "motor:%d"\n', source_blocks{row}, row);
end
fprintf('written %s\n', output_file);
end

function [break_times, break_values] = breakpoints(time_s, values)
% 기울기가 바뀌는 점만 남긴다. 처음과 끝 점은 항상 남긴다.
slopes = diff(values) ./ diff(time_s);
scale = max(1, max(abs(slopes)));
keep = [true, abs(diff(slopes)) > 1e-9 * scale, true];
break_times = time_s(keep);
break_values = values(keep);
end

function write_sequence(fid, name, offset_s, break_times, break_values, pad_zero)
% 꺾은선 하나를 repeating_sequence 블록으로 쓴다. 시각은 offset_s부터 잰다.
% pad_zero이면 끝에 값 0인 긴 구간을 붙인다 (두 블록을 더할 때 겹치지 않게).
durations = diff(break_times);
start_values = break_values(1:end - 1);
end_values = break_values(2:end);
if pad_zero
    durations(end + 1) = 1e4;
    start_values(end + 1) = 0;
    end_values(end + 1) = 0;
end
fprintf(fid, '[[block]]\nname = "%s"\ntype = "repeating_sequence"\n', name);
fprintf(fid, 'y_init = 0.0\noffset = %.17g\n', offset_s);
fprintf(fid, 'durations = %s\n', toml_array(durations));
fprintf(fid, 'y_start = %s\n', toml_array(start_values));
fprintf(fid, 'y_end = %s\n\n', toml_array(end_values));
end

function text = toml_array(values)
parts = arrayfun(@(value) sprintf('%.17g', value), values, 'UniformOutput', false);
parts = regexprep(parts, '^(-?\d+)$', '$1.0');
text = ['[' strjoin(parts, ', ') ']'];
end
