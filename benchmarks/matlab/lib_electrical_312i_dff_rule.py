"""작업 312i: D Flip-Flop 전환 규칙을 Simscape 기록 40개와 비교한다.

실행 (저장소 루트에서, 표준 라이브러리만 쓴다):
    python benchmarks/matlab/lib_electrical_312i_dff_rule.py                     모든 기록 비교
    python benchmarks/matlab/lib_electrical_312i_dff_rule.py --events dff_rising_sine_new2 300 510
                                                                    한 기록의 사건 목록 (시각 범위 [us])
    python benchmarks/matlab/lib_electrical_312i_dff_rule.py --variants          순서와 경계를 바꾸어 비교

규칙은 기록에서 찾은 것이다. 블록 원본은 열지 않았다.
기호: C = 클록 전압, D = 데이터 전압, V_th = (V_IL + V_IH)/2, f(v) = clamp((v - V_IL)/(V_IH - V_IL), 0, 1).

상태
    C0, D0   붙잡은 기준 전압
    H        활성 에지의 클록 전압. 되돌아오기를 기다리는 동안만 있다 (그때 H = C0). 아니면 없음 (None).

사건 (falling 기준. rising은 클록의 방향을 모두 뒤집는다)
    up       C가 C0 + V_th에 닿음 (올라감)
    down     C가 C0 - V_th에 닿음 (내려감)
    return   H가 있을 때 C가 H로 되돌아옴 (falling이면 올라가며, rising이면 내려가며)
    data     |D - D0|가 V_th에 닿음

처리
    활성 에지 = down이고 C <= V_th <= C0 (rising: up이고 C0 <= V_th <= C).
        C0 := C, H := C. D0은 그대로다. 유지 시간 t_hold 뒤에 저장 값 := f(그 순간의 D).
    return: D0 := D, H := 없음. C0은 그대로다 (이미 H와 같다).
    나머지 up, down, data (보통 사건): C0 := C, D0 := D, H := 없음.

(a) 되돌아오기를 기다리는 동안 (H가 있을 때)
    - 에지와 같은 방향의 클록 사건은 없다: falling이면 down, rising이면 up을 보지 않는다.
      클록이 H에서 V_th만큼 더 가도 C0, D0, H는 바뀌지 않는다.
      (입력 진폭이 2 V_th보다 작으면 나타나지 않는다. V_IL을 낮춘 기록에서만 보인다.)
    - 반대 방향의 클록 사건은 일어날 수 없다. 그 전에 클록이 H를 지나 return이 먼저 생긴다.
    - data 사건은 옛 D0으로 계속 본다. 생기면 보통 사건이다 (C0 := C, D0 := D, H := 없음).
(b) 한 구간 안의 사건은 이른 것부터 하나씩 처리하고, 처리할 때마다 바뀐 상태로 나머지 구간을 다시 본다.
    같은 시각이면 up, down, return, data 순서로 하나를 처리한다. 이 순서는 이 스크립트의 선택이다.
    기록에서 읽은 것이 아니다 (--variants가 순서를 바꾸면 결과가 달라지는지 보인다).
(c) 경계는 사건에 넣는다 (>=, 여유 1e-9 V). 활성 에지의 V_th 비교도 같은 값을 넣는다 (여유 1e-6 V).
    return은 H를 1e-6 V 지나야 한다. 에지와 같은 순간에 되돌아온 것으로 보지 않기 위해서다.
(d) t = 0: C0 = D0 = 0, H 없음에서 시작한다. C >= V_th 또는 D >= V_th이면 C0 := C, D0 := D로 바꾼다.
    이것은 보통 사건이다. rising에서 클록이 처음부터 높아도 활성 에지가 아니다.

기록은 풀이기가 멈춘 모든 시각의 값이고, 두 점 사이는 직선으로 잇는다.
"""
import csv
import glob
import math
import os
import sys

DATA = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'data')
PREFIX = 'simscape_lib_electrical_312i_probe_'
EVENT_TOLERANCE_V = 1e-9
LEVEL_TOLERANCE_V = 1e-6
DEFAULT_ORDER = ('up', 'down', 'return', 'data')


def parameters(name):
    """기록 이름에서 (V_IL, V_IH, V_OH, t_hold)를 정한다. 스크립트 .m의 사례 표와 같다."""
    low_V, high_V, output_high_V, hold_s = 2.0, 3.0, 5.0, 5e-9
    if name.endswith('VIL1'):
        low_V = 1.0
    if name.endswith('new2'):
        low_V = 1.4
    if name.endswith('VIH4'):
        high_V = 4.0
    if name.endswith('new5'):
        high_V = 3.4
    if name.endswith('VOH4'):
        output_high_V = 4.0
    if name.endswith('hold50'):
        hold_s = 50e-9
    return low_V, high_V, output_high_V, hold_s


def read_record(name):
    with open(os.path.join(DATA, PREFIX + name + '.csv')) as file:
        rows = list(csv.DictReader(file))
    return {key: [float(row[key]) for row in rows] for key in rows[0]}


def simulate(times, data, clock, falling, low_V, high_V, hold_s, order=DEFAULT_ORDER,
             tolerance_V=EVENT_TOLERANCE_V, same_direction_while_held=False):
    """(저장 [(시각, 값)], 사건 [(시각, 종류, C, D, 사건 뒤 C0, D0, H)])을 돌려준다."""
    threshold_V = (low_V + high_V) / 2

    def logic(voltage):
        return min(max((voltage - low_V) / (high_V - low_V), 0.0), 1.0)

    # (d) t = 0. 처음 풀이기 점이 여러 개일 수 있으므로 마지막 t = 0 점을 쓴다.
    first = max(i for i, t in enumerate(times) if t < 1e-12)
    clock_ref = data_ref = 0.0
    if max(clock[first], data[first]) >= threshold_V - 1e-7:
        clock_ref, data_ref = clock[first], data[first]
    held = None
    updates = []
    events = []
    for i in range(first + 1, len(times)):
        if times[i] <= times[i - 1]:
            continue
        now = times[i - 1]

        def at(values, t):
            part = (t - times[i - 1]) / (times[i] - times[i - 1])
            return values[i - 1] + (values[i] - values[i - 1]) * part

        while True:
            c_now, d_now = at(clock, now), at(data, now)

            # 신호가 now와 구간 끝 사이에서 level에 닿는 시각. 닿지 않으면 None.
            def reach(start, stop, level, rising):
                sign = 1 if rising else -1
                if sign * (stop - level) < -tolerance_V:
                    return None
                if sign * (start - level) >= -tolerance_V or stop == start:
                    return now
                t = now + (times[i] - now) * (level - start) / (stop - start)
                return min(max(t, now), times[i])

            found = {}
            waiting = held is not None and not same_direction_while_held
            if not (waiting and not falling):
                found['up'] = reach(c_now, clock[i], clock_ref + threshold_V, True)
            if not (waiting and falling):
                found['down'] = reach(c_now, clock[i], clock_ref - threshold_V, False)
            if held is not None:
                margin = LEVEL_TOLERANCE_V if falling else -LEVEL_TOLERANCE_V
                found['return'] = reach(c_now, clock[i], held + margin, falling)
            data_times = [reach(d_now, data[i], data_ref + threshold_V, True),
                          reach(d_now, data[i], data_ref - threshold_V, False)]
            data_times = [t for t in data_times if t is not None]
            found['data'] = min(data_times) if data_times else None
            candidates = [(t, order.index(kind), kind) for kind, t in found.items() if t is not None]
            if not candidates:
                break
            now, _, kind = min(candidates)
            c, d = at(clock, now), at(data, now)
            if falling:
                active = kind == 'down' and c <= threshold_V + LEVEL_TOLERANCE_V \
                    and clock_ref >= threshold_V - LEVEL_TOLERANCE_V
            else:
                active = kind == 'up' and c >= threshold_V - LEVEL_TOLERANCE_V \
                    and clock_ref <= threshold_V + LEVEL_TOLERANCE_V
            if active:
                clock_ref, held = c, c
                updates.append(now + hold_s)
            elif kind == 'return':
                data_ref, held = d, None
            else:
                clock_ref, data_ref, held = c, d, None
            events.append((now, kind + ('*' if active else ''), c, d, clock_ref, data_ref, held))
    stored = []
    i = 1
    for t in updates:
        while i < len(times) - 1 and times[i] < t:
            i += 1
        d = data[i]
        if times[i] > times[i - 1]:
            d = data[i - 1] + (data[i] - data[i - 1]) * (t - times[i - 1]) / (times[i] - times[i - 1])
        stored.append((t, logic(d)))
    return stored, events


def changes(times, values, tolerance):
    result = []
    previous = values[0]
    for t, value in zip(times, values):
        if abs(value - previous) > tolerance:
            result.append((t, value))
            previous = value
    return result


def run(name, **options):
    record = read_record(name)
    low_V, high_V, _, hold_s = parameters(name)
    stored, events = simulate(record['t_s'], record['in1_V'], record['in2_V'], 'falling' in name,
                              low_V, high_V, hold_s, **options)
    return record, stored, events


def compare(name, **options):
    """(맞는지, 최대 시각 차이 [s], 최대 값 차이)"""
    record, stored, _ = run(name, **options)
    measured = changes(record['t_s'], record['outputLogic'], 1e-9)
    predicted = changes([0.0] + [t for t, _ in stored], [0.0] + [v for _, v in stored], 1e-9)
    if len(measured) != len(predicted):
        return False, math.nan, math.nan
    time_error = max([abs(a[0] - b[0]) for a, b in zip(measured, predicted)], default=0.0)
    value_error = max([abs(a[1] - b[1]) for a, b in zip(measured, predicted)], default=0.0)
    return time_error < 1e-9 and value_error < 1e-6, time_error, value_error


def output_error(name):
    """저장 값 > 0.5면 V_OH, 아니면 V_OL (0.1 V). 1차 지연, 시간 상수 (t_pd - t_hold) R_L/(R_L + R_out). 오차 [V]."""
    record = read_record(name)
    _, _, output_high_V, hold_s = parameters(name)
    ratio = 1e4 / (1e4 + 25)
    q, worst = record['Q_V'][0], 0.0
    for i in range(1, len(record['t_s'])):
        target = (output_high_V if record['outputLogic'][i - 1] > 0.5 else 0.1) * ratio
        step = record['t_s'][i] - record['t_s'][i - 1]
        q = target + (q - target) * math.exp(-step / ((1e-6 - hold_s) * ratio))
        worst = max(worst, abs(q - record['Q_V'][i]))
    return worst


def record_names():
    paths = glob.glob(os.path.join(DATA, PREFIX + 'dff_*.csv'))
    return sorted(os.path.basename(path)[len(PREFIX):-4] for path in paths)


def main(arguments):
    names = record_names()
    if arguments[:1] == ['--events']:
        start, stop = (float(arguments[2]), float(arguments[3])) if len(arguments) > 3 else (0.0, math.inf)
        print('| t [us] | kind | C [V] | D [V] | C0 | D0 | H |\n|---|---|---|---|---|---|---|')
        for t, kind, c, d, c_ref, d_ref, held in run(arguments[1])[2]:
            if start <= t * 1e6 <= stop:
                print('| %.3f | %s | %.4f | %.4f | %.4f | %.4f | %s |'
                      % (t * 1e6, kind, c, d, c_ref, d_ref, '-' if held is None else '%.4f' % held))
    elif arguments[:1] == ['--variants']:
        variants = {'default': {}, 'data first': {'order': ('data', 'up', 'down', 'return')},
                    'return first': {'order': ('return', 'up', 'down', 'data')},
                    'data before return': {'order': ('up', 'down', 'data', 'return')},
                    'boundary excluded (1e-9 V)': {'tolerance_V': -1e-9},
                    'same direction while waiting': {'same_direction_while_held': True}}
        for label, options in variants.items():
            wrong = [name for name in names if not compare(name, **options)[0]]
            print('%s: %d/%d %s' % (label, len(names) - len(wrong), len(names), ' '.join(wrong)))
    else:
        good, time_error, value_error, voltage_error = 0, 0.0, 0.0, 0.0
        for name in names:
            passed, dt, dv = compare(name)
            good += passed
            if passed:
                time_error, value_error = max(time_error, dt), max(value_error, dv)
            else:
                print('FAIL', name)
            voltage_error = max(voltage_error, output_error(name))
        print('%d/%d. max time error %.2e s, stored value error %.2e, Q error %.2e V'
              % (good, len(names), time_error, value_error, voltage_error))
        return 0 if good == len(names) else 1
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
