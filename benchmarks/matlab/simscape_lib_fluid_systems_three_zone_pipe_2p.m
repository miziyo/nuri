function simscape_lib_fluid_systems_three_zone_pipe_2p(output_folder)
% 작업 501n (lib_fluid_systems): 3-Zone Pipe (2P) 동적 시험 모델 Z1, Z2의 Simscape 기록을 만든다.
% 사용: simscape_lib_fluid_systems_three_zone_pipe_2p()
%         -> benchmarks/data/simscape_lib_fluid_systems_three_zone_pipe_2p_Z1.csv, _Z2.csv
% 회로와 포트는 simscape_lib_fluid_systems_three_zone_pipe_2p_probe.m의 run_case와 같다.
% Z1 (증발): 길이 5 m, 안지름 0.02 m, 벽 1 mm. 293.15 K 물이 차 있고 0.02 kg/s로 300 kJ/kg 물이 들어온다.
%   환경 700 K. 액체 -> 액체+혼합 -> 액체+혼합+증기로 바뀐다.
% Z2 (응축과 영역 전환): 길이 10 m, 벽 0.5 mm, 높이 차 1 m. 450 K 증기가 차 있고 0.01 kg/s로 2750 kJ/kg 증기가 들어온다.
%   환경 300 K에서 모두 응축한다 (증기+혼합+액체). 20-30 s에 환경이 500 K로 올라 증기만 남는다.
if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
area = num2str(pi / 4 * 4e-4, 17);
t = linspace(0, 60, 601)';
cases.Z1 = struct('t', t, 'm', 0.02, 'uA', 3e5, 'uB', 2.7e6, 'TH', 700, 'p_B', 101325, ...
    'params', {{'length', '5', 'area', area, 'Dh', '0.02', 'hc_ext', '2000', 'wall_thickness', '0.001'}});
cases.Z2 = struct('t', t, 'm', 0.01, 'uA', 2.75e6, 'uB', 3e5, 'TH', 300 + 20 * min(max(t - 20, 0), 10), 'p_B', 101325, ...
    'params', {{'length', '10', 'area', area, 'Dh', '0.02', 'hc_ext', '2000', 'wall_thickness', '0.0005', ...
    'elevation_gain', '1', 'T_init', '450'}});
names = fieldnames(cases);
for n = 1:numel(names)
    [record, header] = simscape_lib_fluid_systems_three_zone_pipe_2p_probe('case', cases.(names{n}));
    file_id = fopen(fullfile(output_folder, ['simscape_lib_fluid_systems_three_zone_pipe_2p_' names{n} '.csv']), 'w');
    fprintf(file_id, '%s\n', strjoin(header, ','));
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(record, 2)), ',') '\n'], record');
    fclose(file_id);
    fprintf('%s: %d줄, 끝 시각 %g s\n', names{n}, size(record, 1), record(end, 1));
end
end