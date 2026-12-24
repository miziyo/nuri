// 결과 패널 안의 작은 시간 그래프 (axis를 주면 진동수처럼 다른 가로 축. axis.isLog이면 두 축이 모두 로그): 선마다 이름을 붙이고, 3D에 보이는 시각을 십자선으로 보인다.

import { make } from './dom.js';
import { colorName, TimePlot } from './graph_plot.js';

export class TimeCurves {
  constructor(axis) {
    this.placed = axis?.isLog ? (values) => Float64Array.from(values, (value) => (value > 0 ? Math.log10(value) : NaN)) : (values) => values;
    this.plot = new TimePlot({ axis });
    this.names = make('div', { className: 'curve-names' });
    this.element = make('div', { className: 'curves' }, this.plot.element, this.names);
    this.plot.element.addEventListener('pointerleave', () => this.plot.setCursor(this.time));
  }

  // lines: [{ name, unit, times, values }]
  show(lines) {
    this.names.replaceChildren(...lines.map(({ name }, slot) => { const key = make('i', {}); key.style.background = `var(${colorName(slot)})`; return make('span', {}, key, name); }));
    this.plot.setSeries(lines.map((line, slot) => ({ ...line, slot, times: this.placed(line.times), values: this.placed(line.values) })));
  }

  mark(time) {
    this.time = this.placed([time])[0];
    this.plot.setCursor(this.time);
  }
}
