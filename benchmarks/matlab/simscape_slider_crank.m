function model = simscape_slider_crank(output_folder, build_name)
% 작업 029: Simscape Foundation Slider-Crank와 Free End 시험 모델 SC1, SC2를 풀어 CSV로 쓴다.
% 사용: simscape_slider_crank()              -> benchmarks/data/simscape_slider_crank_<이름>.csv
%       simscape_slider_crank(output_folder) -> 그 폴더에 같은 이름으로
%       model = simscape_slider_crank([], 'SC1') -> 풀지 않고 모델 이름만 돌려준다 (속도 비교용)
% SC1의 토크는 t = 0에서 0이다. 처음 토크가 0이 아니면 (0.05 N m) Simscape 초기화가 SC1의 보호 변수
% x, x_int (우선순위 없음)를 +-2.358490566e-5 m로 옮겨 처음 슬라이더 힘이 0.4717 N이 되었다
% (관측. 그 초기값에서 푼 손 미분식과 1.4e-9 안에서 같다). 처음 토크가 0이면 x = x_int = 0이다 (문제 기록 029 1.2).
% 모델 (prototypes/029-slider-crank/slider_crank_prototype.jl의 build_sc1, build_sc2와 같은 블록, 같은 매개변수):
%   SC1 (2 s): 토크 원천 tau = 0.05 + 0.1 sin(2 pi t - pi/6) [N m] (t = 0에서 0) -> 크랭크 절점 c. 회전 감쇠기 0.01 N m s/rad (c-기준).
%      Slider-Crank (crank 0.1 m, rod 0.25 m, inertia 0.01 kg m^2, k 1e4 N/m, b 100 N s/m, theta0 pi/2, w0 0) (c, s).
%      질량 0.5 kg (s), 직선 감쇠기 2 N s/m (s-기준).
%   SC2 (2 s): 토크 tau = 0.05 + 0.1 sin(2 pi t). SC1에 크랭크 관성 0.02 kg m^2 (c, 종속 상태), 직선 스프링 200 N/m (s-기준, 질량 0.3 kg),
%      Rotational Free End (c), Translational Free End (s)를 더하고 직선 감쇠기를 뺀다.
%   출력 4개: 크랭크 각속도 w, 크랭크 회전각 (센서, 처음 0), 슬라이더 속도 v, 위치 x (센서, 처음 0).
% 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-12. 기록 시각 101개.

model = '';
if nargin >= 2
    model = build_case(build_name);
    return
end
if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
for name = {'SC1', 'SC2'}
    model = build_case(name{1});
    set_param(model, 'StopTime', '2', 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-12', ...
        'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', 'linspace(0, 2, 101)');
    out = sim(model);
    data = [out.tout(:), out.yout];
    file_id = fopen(fullfile(output_folder, ['simscape_slider_crank_' name{1} '.csv']), 'w');
    fprintf(file_id, '%s\n', 't_s,w,angle,v,x');
    fprintf(file_id, '%.17e,%.17e,%.17e,%.17e,%.17e\n', data');
    fclose(file_id);
    close_system(model, 0);
end
end

function h = ports(model, name)
h = get_param([model '/' name], 'PortHandles');
end

function link(model, a, b)
add_line(model, a, b, 'autorouting', 'on');
end

% 두 단자 소자: LConn(1) = R, RConn(1) = C. 한 단자 소자 (질량, 관성, Free End): LConn(1).
function add_element(model, path, name, parameters, r_port, c_port)
add_block(path, [model '/' name], parameters{:});
h = ports(model, name);
link(model, h.LConn(1), r_port);
if ~isempty(c_port)
    link(model, h.RConn(1), c_port);
end
end

function add_output(model, port, k)
converter = ['out' num2str(k) '_ps'];
add_block('nesl_utility/PS-Simulink Converter', [model '/' converter]);
add_block('simulink/Sinks/Out1', [model '/out' num2str(k)], 'Port', num2str(k));
link(model, port, ports(model, converter).LConn(1));
link(model, ports(model, converter).Outport(1), ports(model, ['out' num2str(k)]).Inport(1));
end

function model = build_case(name)
model = ['slider_crank_' name];
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('fl_lib');
load_system('nesl_utility');
T = 'fl_lib/Mechanical/Translational Elements/';
R = 'fl_lib/Mechanical/Rotational Elements/';
add_block('nesl_utility/Solver Configuration', [model '/Solver']);
add_block([R 'Mechanical Rotational Reference'], [model '/RefR']);
add_block([T 'Mechanical Translational Reference'], [model '/RefT']);
refR = ports(model, 'RefR').LConn(1);
refT = ports(model, 'RefT').LConn(1);
link(model, ports(model, 'Solver').RConn(1), refR);
% 크랭크 (포트 C = LConn(1))와 슬라이더 (포트 S = RConn(1)).
add_block('fl_lib/Mechanical/Mechanisms/Slider-Crank', [model '/SC'], 'crank', '0.1', 'rod', '0.25', ...
    'inertia', '0.01', 'k', '1e4', 'b', '100', 'theta_specify', 'on', 'theta_priority', 'High', 'theta', 'pi/2', ...
    'w_specify', 'on', 'w_priority', 'High', 'w', '0');
c = ports(model, 'SC').LConn(1);
s = ports(model, 'SC').RConn(1);
% 토크 원천: LConn(1) = R, RConn(1) = 신호, RConn(2) = C. 토크는 R 쪽 절점을 민다.
add_block('fl_lib/Mechanical/Mechanical Sources/Ideal Torque Source', [model '/Tau']);
add_block('fl_lib/Physical Signals/Sources/PS Sine Wave', [model '/tau'], 'amplitude', '0.1', 'amplitude_unit', 'N*m', ...
    'bias', '0.05', 'bias_unit', 'N*m', 'frequency_SI', '1');
link(model, ports(model, 'tau').RConn(1), ports(model, 'Tau').RConn(1));
link(model, ports(model, 'Tau').LConn(1), c);
link(model, ports(model, 'Tau').RConn(2), refR);
add_element(model, [R 'Rotational Damper'], 'Dr', {'D', '0.01'}, c, refR);
if strcmp(name, 'SC1')
    set_param([model '/tau'], 'phase', '-pi/6');
    add_element(model, [T 'Mass'], 'M', {'mass', '0.5'}, s, []);
    add_element(model, [T 'Translational Damper'], 'Dt', {'D', '2'}, s, refT);
else
    add_element(model, [R 'Inertia'], 'J', {'inertia', '0.02'}, c, []);
    add_element(model, [T 'Mass'], 'M', {'mass', '0.3'}, s, []);
    add_element(model, [T 'Translational Spring'], 'K', {'spr_rate', '200'}, s, refT);
    add_element(model, [R 'Rotational Free End'], 'FreeR', {}, c, []);
    add_element(model, sprintf('%sTranslational\nElements/Translational Free\nEnd', 'fl_lib/Mechanical/'), 'FreeT', {}, s, []);
end
add_block(sprintf('fl_lib/Mechanical/Mechanical Sensors/Ideal Rotational\nMotion Sensor'), [model '/SensR']);
add_block(sprintf('fl_lib/Mechanical/Mechanical Sensors/Ideal Translational\nMotion Sensor'), [model '/SensT']);
link(model, ports(model, 'SensR').LConn(1), c);
link(model, ports(model, 'SensR').RConn(1), refR);
link(model, ports(model, 'SensT').LConn(1), s);
link(model, ports(model, 'SensT').RConn(1), refT);
add_output(model, ports(model, 'SensR').RConn(2), 1);
add_output(model, ports(model, 'SensR').RConn(3), 2);
add_output(model, ports(model, 'SensT').RConn(2), 3);
add_output(model, ports(model, 'SensT').RConn(3), 4);
set_param(model, 'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', ...
    'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none');
end
