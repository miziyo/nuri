function model = pb_translational_models(name)
% 작업 057b: 위치 기반 (PB) 병진 블록 시험 모델 P1~P3의 매개변수와 Simscape 블록 목록.
% 절점 0 = Translational World (PB). 'm1' 같은 이름은 기존 병진 영역 절점이다 ('mref' = 기존 영역 기준).
% 블록 항목: lib (fl_lib 아래 경로), params (이름, 값 쌍), left (B 절점), right (F 또는 R 절점),
%   input (입력 신호 번호 또는 0), outputs (센서 출력 번호 목록, 아래쪽 포트를 왼쪽부터).
% 입력 신호 k: inputs(k, :) = [A b f φ] -> S(t) = A sin(2π f t + φ) + b.
% 시작값은 모두 High 목표로 고정한다. 기록 시각 0..5 s, 201개.

E = 'Translational/Elements/';
S = 'Translational/Sources/';
N = 'Translational/Sensors/';
U = 'Translational/Utilities/';
O = 'Mechanical/Translational Elements/';
high = @(variable, value) {[variable '_specify'], 'on', [variable '_priority'], 'High', variable, num2str(value, 17)};
model.name = name;
model.t_end = 5;
model.n_out = 201;
switch name
    case 'P1'
        model.p = struct('k1', 200, 'r1', 0.05, 'l1', 0.12, 'm1', 0.5, 'L', 0.2, 'b1', 2, ...
            'k2', 100, 'r2', 0.1, 'l2', 0.08, 'm3', 0.3, 'v3', 0.5, 'b2', 1.5, 'g', 9.81, 'beta_deg', 30);
        p = model.p;
        model.inputs = [2 0 0.5 0; 1 0.5 0.3 0.5];
        model.blocks = {
            struct('lib', [E 'Translational Spring (PB)'], 'params', {[{'stiffness', num2str(p.k1)}, high('length', p.l1), high('rest_length', p.r1)]}, 'left', 0, 'right', 1, 'input', 0, 'outputs', [])
            struct('lib', [E 'Mass With Length (PB)'], 'params', {[{'mass', num2str(p.m1), 'length', num2str(p.L)}, high('v', 0)]}, 'left', 1, 'right', 2, 'input', 0, 'outputs', [])
            struct('lib', [N 'Force Sensor (PB)'], 'params', {{}}, 'left', 2, 'right', 3, 'input', 0, 'outputs', 3)
            struct('lib', [E 'Translational Damper (PB)'], 'params', {[{'damping', num2str(p.b1)}, high('length', -(p.l1 + p.L))]}, 'left', 3, 'right', 0, 'input', 0, 'outputs', [])
            struct('lib', [S 'External Force Source (PB)'], 'params', {{}}, 'left', [], 'right', 2, 'input', 1, 'outputs', [])
            struct('lib', [E 'Translational Spring (PB)'], 'params', {[{'stiffness', num2str(p.k2)}, high('length', p.l2), high('rest_length', p.r2)]}, 'left', 3, 'right', 4, 'input', 0, 'outputs', [])
            struct('lib', [E 'Mass (PB)'], 'params', {[{'mass', num2str(p.m3)}, high('v', p.v3)]}, 'left', 4, 'right', [], 'input', 0, 'outputs', [])
            struct('lib', [E 'Translational Damper (PB)'], 'params', {{'damping', num2str(p.b2)}}, 'left', 4, 'right', 0, 'input', 0, 'outputs', [])
            struct('lib', [S 'Force Actuator (PB)'], 'params', {{}}, 'left', 1, 'right', 4, 'input', 2, 'outputs', [])
            struct('lib', [U 'Mechanical Translational Properties (PB)'], 'params', {{'gravity', num2str(p.g), 'beta', num2str(p.beta_deg), 'beta_unit', 'deg'}}, 'left', [], 'right', 4, 'input', 0, 'outputs', [])
            struct('lib', [N 'Translational Motion Sensor (PB)'], 'params', {{'reference', 'foundation.enum.MeasurementReference.absolute'}}, 'left', [], 'right', 4, 'input', 0, 'outputs', [1 2])
            struct('lib', [N 'Translational Motion Sensor (PB)'], 'params', {{'velocity_port', 'false'}}, 'left', 1, 'right', 4, 'input', 0, 'outputs', 4)
            };
        model.output_names = {'v4', 'x4', 'force23', 'x14'};
    case 'P2'
        model.p = struct('b3', 0.1, 'k3', 300, 'l3', 0.15, 'm2', 0.2, 'M', 0.1, 'b_old', 2, ...
            'k4', 150, 'r4', 0.05, 'l4', 0.1, 'b4', 0.5);
        p = model.p;
        model.inputs = [0.4 0 0.25 0; 0.1 0 0.4 pi / 2];
        model.blocks = {
            struct('lib', [S 'Translational Velocity Actuator (PB)'], 'params', {{}}, 'left', 0, 'right', 1, 'input', 1, 'outputs', [])
            struct('lib', [E 'Translational Damper (PB)'], 'params', {[{'damping', num2str(p.b3)}, high('length', 0)]}, 'left', 0, 'right', 1, 'input', 0, 'outputs', [])
            struct('lib', [E 'Translational Spring (PB)'], 'params', {[{'stiffness', num2str(p.k3)}, high('rest_length', 0)]}, 'left', 1, 'right', 2, 'input', 0, 'outputs', [])
            struct('lib', [E 'Initial Length (PB)'], 'params', {high('length', p.l3)}, 'left', 1, 'right', 2, 'input', 0, 'outputs', [])
            struct('lib', [E 'Mass (PB)'], 'params', {[{'mass', num2str(p.m2)}, high('v', 0)]}, 'left', 2, 'right', [], 'input', 0, 'outputs', [])
            struct('lib', [U 'Interface (PB-Translational)'], 'params', {{}}, 'left', 2, 'right', 'm1', 'input', 0, 'outputs', [])
            struct('lib', [O 'Mass'], 'params', {{'mass', num2str(p.M), 'v_specify', 'on', 'v_priority', 'High', 'v', '0'}}, 'left', 'm1', 'right', [], 'input', 0, 'outputs', [])
            struct('lib', [O 'Translational Damper'], 'params', {{'D', num2str(p.b_old)}}, 'left', 'm1', 'right', 'mref', 'input', 0, 'outputs', [])
            struct('lib', [E 'Translational Spring (PB)'], 'params', {[{'stiffness', num2str(p.k4)}, high('length', p.l4), high('rest_length', p.r4)]}, 'left', 2, 'right', 3, 'input', 0, 'outputs', [])
            struct('lib', [N 'Force Sensor (PB)'], 'params', {{}}, 'left', 3, 'right', 4, 'input', 0, 'outputs', 3)
            struct('lib', [E 'Translational Damper (PB)'], 'params', {[{'damping', num2str(p.b4)}, high('length', p.l3 + p.l4)]}, 'left', 0, 'right', 4, 'input', 0, 'outputs', [])
            struct('lib', [S 'External Translational Velocity Source (PB)'], 'params', {{}}, 'left', [], 'right', 4, 'input', 2, 'outputs', [])
            struct('lib', [N 'Translational Motion Sensor (PB)'], 'params', {{}}, 'left', 1, 'right', 4, 'input', 0, 'outputs', [1 2])
            struct('lib', [N 'Translational Motion Sensor (PB)'], 'params', {{'reference', 'foundation.enum.MeasurementReference.absolute', 'velocity_port', 'false'}}, 'left', [], 'right', 2, 'input', 0, 'outputs', 4)
            };
        model.output_names = {'v41', 'x41', 'force34', 'x2'};
    case 'P3'
        model.p = struct('ka', 100, 'la', 0.1, 'ma', 1, 'kc', 50, 'lc', 0.2, 'mc', 0.5, ...
            'mb', 0.4, 'k_old', 80, 'b_old', 0.5, 'g', 3.7, 'beta_deg', 20);
        p = model.p;
        model.inputs = [0.5 0 0.5 0];
        model.blocks = {
            struct('lib', [E 'Translational Spring (PB)'], 'params', {[{'stiffness', num2str(p.ka)}, high('length', p.la), high('rest_length', 0)]}, 'left', 0, 'right', 1, 'input', 0, 'outputs', [])
            struct('lib', [E 'Mass (PB)'], 'params', {[{'mass', num2str(p.ma)}, high('v', 0)]}, 'left', 1, 'right', [], 'input', 0, 'outputs', [])
            struct('lib', [U 'Mechanical Translational Properties (PB)'], 'params', {{'gravity', num2str(p.g), 'beta', num2str(p.beta_deg), 'beta_unit', 'deg'}}, 'left', [], 'right', 1, 'input', 0, 'outputs', [])
            struct('lib', [E 'Translational Spring (PB)'], 'params', {[{'stiffness', num2str(p.kc)}, high('length', p.lc), high('rest_length', 0)]}, 'left', 0, 'right', 3, 'input', 0, 'outputs', [])
            struct('lib', [E 'Mass (PB)'], 'params', {[{'mass', num2str(p.mc)}, high('v', 0)]}, 'left', 3, 'right', [], 'input', 0, 'outputs', [])
            struct('lib', [E 'Mass (PB)'], 'params', {[{'mass', num2str(p.mb)}, high('v', 0)]}, 'left', 2, 'right', [], 'input', 0, 'outputs', [])
            struct('lib', [U 'Interface (PB-Translational)'], 'params', {{}}, 'left', 1, 'right', 'm1', 'input', 0, 'outputs', [])
            struct('lib', [O 'Translational Spring'], 'params', {{'spr_rate', num2str(p.k_old)}}, 'left', 'm1', 'right', 'm2', 'input', 0, 'outputs', [])
            struct('lib', [O 'Translational Damper'], 'params', {{'D', num2str(p.b_old)}}, 'left', 'm1', 'right', 'm2', 'input', 0, 'outputs', [])
            struct('lib', [U 'Interface (PB-Translational)'], 'params', {{}}, 'left', 2, 'right', 'm2', 'input', 0, 'outputs', [])
            struct('lib', [S 'External Force Source (PB)'], 'params', {{}}, 'left', [], 'right', 2, 'input', 1, 'outputs', [])
            struct('lib', [N 'Translational Motion Sensor (PB)'], 'params', {{'reference', 'foundation.enum.MeasurementReference.absolute', 'velocity_port', 'false'}}, 'left', [], 'right', 1, 'input', 0, 'outputs', 1)
            struct('lib', [N 'Translational Motion Sensor (PB)'], 'params', {{'reference', 'foundation.enum.MeasurementReference.absolute', 'velocity_port', 'false'}}, 'left', [], 'right', 3, 'input', 0, 'outputs', 2)
            struct('lib', [N 'Translational Motion Sensor (PB)'], 'params', {{'reference', 'foundation.enum.MeasurementReference.absolute', 'position_port', 'false'}}, 'left', [], 'right', 2, 'input', 0, 'outputs', 3)
            };
        model.output_names = {'x1', 'x3', 'v2'};
    otherwise
        error('unknown model %s', name);
end
end
