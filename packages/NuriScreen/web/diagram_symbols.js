// 블록의 기호. 가로 -24..24, 세로 -14..14 안의 선이다. 없는 기호는 블록 이름의 머리글자를 쓴다.
// 가로 선은 단자 쪽에서 시작한다. 색은 currentColor다.

const SVG = 'http://www.w3.org/2000/svg';
const circle = (x, y, r) => `M${x - r} ${y}a${r} ${r} 0 1 0 ${2 * r} 0a${r} ${r} 0 1 0 ${-2 * r} 0`;
const SPRING = 'M-24 0H-16L-13 -8L-7 8L-1 -8L5 8L11 -8L14 0H24';
const DAMPER = 'M-24 0H-2M-2 -7V7M-10 -10H10V10H-10M10 0H24';
const SOURCE = `M-24 0H-12M12 0H24${circle(0, 0, 12)}`;
const SENSOR = `${circle(0, 0, 13)}M-8 5L6 -7M6 -7L1 -6M6 -7L5 -2`;
const AXES = 'M-16 -13V11H18';
const GROUND = 'M-24 0H0V4M-10 4H10M-6 8H6M-2 12H2';
const VALVE = 'M-24 0H-14M-14 -9V9L14 -9V9ZM14 0H24';
const PIPE = 'M-24 0H-18M-18 -6H18V6H-18ZM18 0H24';
const PUMP = `M-24 0H-12M12 0H24${circle(0, 0, 12)}M-6 -10L12 0L-6 10`;
const TANK = 'M-14 -12V12H14V-12M-14 -3H14M-24 8H-14';
const GEAR = `${circle(-6, 0, 9)}${circle(9, 0, 5)}M-24 0H-15M14 0H24`;
const MASS = 'M-24 0H-12M-12 -10H14V10H-12Z';
const IGBT = 'M-24 0H-7M-7 -8V8M-3 -9V9M-3 -3L9 -10H24M-3 3L9 10H24M2 10H9L5 4';
const DIODE = 'M-24 0H-8M-8 -9V9L8 0ZM8 -9V9M8 0H24';
const COIL = 'M-24 0H-18a4.5 4.5 0 0 1 9 0a4.5 4.5 0 0 1 9 0a4.5 4.5 0 0 1 9 0a4.5 4.5 0 0 1 9 0H24';

const SYMBOLS = {
  resistor: 'M-24 0H-15L-12 -7L-7 7L-2 -7L3 7L8 -7L13 7L15 0H24',
  capacitor: 'M-24 0H-3M-3 -11V11M3 -11V11M3 0H24',
  inductor: COIL,
  dc_voltage_source: `${SOURCE}M-8 0H-3M-5.5 -2.5V2.5M3 0H8`,
  ac_voltage_source: `${SOURCE}M-7 0q3.5 -9 7 0t7 0`,
  controlled_voltage_source: 'M-24 0H-13L0 -13L13 0L0 13L-13 0M13 0H24M-8 0H-3M-5.5 -2.5V2.5M3 0H8',
  dc_current_source: `${SOURCE}M-7 0H7M3 -4L7 0L3 4`,
  ac_current_source: `${SOURCE}M-7 0q3.5 -9 7 0t7 0`,
  controlled_current_source: 'M-24 0H-13L0 -13L13 0L0 13L-13 0M13 0H24M-7 0H7M3 -4L7 0L3 4',
  diode: DIODE,
  event_igbt: IGBT, n_channel_igbt: IGBT, spice_nigbt: IGBT, igbt_ideal_switching: IGBT,
  recovery_diode: 'M-24 -3H-7M-7 -11V5L7 -3ZM7 -11V5M7 -3H24M-17 8H-4L1 14Q4 8 11 8H18',
  switch: 'M-24 0H-9L9 -10M10 0H24M10 0V-3',
  op_amp: 'M-14 -13V13L16 0ZM-11 -6H-6M-8.5 -8.5V-3.5M-11 6H-6',
  ideal_transformer: 'M-14 -13a4 4 0 0 1 0 8.7a4 4 0 0 1 0 8.7a4 4 0 0 1 0 8.7M14 -13a4 4 0 0 0 0 8.7a4 4 0 0 0 0 8.7a4 4 0 0 0 0 8.7M-3 -13V13M3 -13V13',
  rotational_electromechanical_converter: `${circle(0, 0, 13)}M-6 6V-6L0 2L6 -6V6`,
  translational_electromechanical_converter: `${circle(0, 0, 13)}M-6 6V-6L0 2L6 -6V6`,
  electrical_reference: GROUND, floating_reference: GROUND,
  mass: MASS, inertia: `M-24 0H-10M-10 -12H-2V12H-10ZM-2 -7H6V7H-2M6 0H24`,
  translational_spring: SPRING, rotational_spring: SPRING, translational_damper: DAMPER, rotational_damper: DAMPER,
  heat_rod: 'M-24 0H-18M18 0H24M-18 -7H18V7H-18ZM-9 -7V7M0 -7V7M9 -7V7M-12 -11.5H12M8 -14L12 -11.5L8 -9',
  thermal_mass: MASS, conductive_heat_transfer: 'M-24 0H-10M-10 -12H10V12H-10ZM10 0H24M-4 -12V12M4 -12V12',
  convective_heat_transfer: 'M-24 0H-14M-14 -12V12M-9 -8q4 -4 8 0t8 0t8 0M-9 0q4 -4 8 0t8 0t8 0M-9 8q4 -4 8 0t8 0t8 0',
  radiative_heat_transfer: 'M-14 -12V12M14 -12V12M-9 -6L9 -6M5 -9L9 -6L5 -3M9 6L-9 6M-5 3L-9 6L-5 9',
  temperature_source: `${SOURCE}M-5 -5H5M0 -5V7`,
  simple_gear: GEAR,
  constant: 'M-3 -8L2 -11V10M-4 10H8', step: `${AXES}M-16 7H0V-7H16`, ramp: `${AXES}M-16 7H-8L14 -9`,
  sine_wave: `${AXES}M-16 -1q8 -20 16 0t16 0`,
  gain: 'M-14 -13V13L16 0Z', integrator: 'M7 -10q-6 -5 -7 3L0 7q-1 8 -7 3', product: 'M-8 -8L8 8M8 -8L-8 8',
  divide: `M-9 0H9${circle(0, -7, 1.5)}${circle(0, 7, 1.5)}`, sum: `${circle(0, 0, 13)}M-7 0H7M0 -7V7`, saturation: 'M-18 9H-7L7 -9H18',
  dead_zone: 'M-18 9L-7 0H7L18 -9', abs: 'M-9 -10V10M9 -10V10M-4 4L0 -4L4 4', sign: 'M-16 8H0V-8H16', transfer_function: 'M-14 0H14M-3 -10H3M-9 9H-3M3 9H9M6 6V12',
  constant_delay: 'M-16 7H-6V-7H-2M2 7H8V-7H16', terminator: 'M-16 0H4M4 -9V9',
};

// 이름의 일부로 고르는 기호. 앞의 것이 먼저다.
const PATTERNS = [
  [/diode|led|thyristor|rectifier/, DIODE], [/transformer/, SYMBOLS.ideal_transformer], [/sensor|meter/, SENSOR],
  [/battery|cell/, 'M-24 0H-9M-9 -11V11M-3 -5V5M3 -11V11M9 -5V5M9 0H24'], [/motor|machine|pmsm|generator/, SYMBOLS.rotational_electromechanical_converter],
  [/pump|compressor|turbine|fan/, PUMP], [/valve|orifice|restriction/, VALVE], [/pipe|tube|elbow|bend|hose/, PIPE],
  [/tank|reservoir|accumulator|chamber|receiver/, TANK], [/gear|differential/, GEAR], [/spring/, SPRING], [/damper/, DAMPER],
  [/inductor|winding|coil|inductance/, COIL], [/capacitor/, SYMBOLS.capacitor], [/resistor|resistance|reluctance/, SYMBOLS.resistor],
  [/voltage_source/, SYMBOLS.dc_voltage_source], [/current_source/, SYMBOLS.dc_current_source], [/source|actuator/, SOURCE],
  [/clutch|brake/, 'M-24 0H-4M-4 -12V12M4 -12V12M4 0H24'], [/mass|inertia/, MASS], [/lookup_table/, 'M-14 -11H14V11H-14ZM-14 -4H14M-5 -11V11'],
  [/heat_exchanger|cooler|radiator/, 'M-24 0H-14L-9 -10L-3 10L3 -10L9 10L14 0H24M-18 -13H18V13H-18Z'],
];

const initials = (entry) => {
  const words = entry.type.split('_').filter(Boolean);
  return (words.length > 1 ? words.slice(0, 3).map((word) => word[0]).join('') : words[0].slice(0, 3)).toUpperCase();
};

// 기호 하나를 <g>로 만든다. 그림의 블록과 목록이 함께 쓴다.
export function symbolGroup(entry) {
  const group = document.createElementNS(SVG, 'g');
  const line = SYMBOLS[entry.type] ?? PATTERNS.find(([pattern]) => pattern.test(entry.type))?.[1];
  const shape = document.createElementNS(SVG, line ? 'path' : 'text');
  if (line) {
    for (const [name, value] of Object.entries({ d: line, fill: 'none', stroke: 'currentColor', 'stroke-width': 1.6, 'stroke-linejoin': 'round', 'stroke-linecap': 'round' })) shape.setAttribute(name, value);
  } else {
    for (const [name, value] of Object.entries({ 'text-anchor': 'middle', y: 5, fill: 'currentColor', 'font-size': 14, 'font-weight': 600 })) shape.setAttribute(name, value);
    shape.textContent = initials(entry);
  }
  group.append(shape);
  return group;
}

export function drawSymbol(entry) {
  const drawing = document.createElementNS(SVG, 'svg');
  drawing.setAttribute('viewBox', '-26 -16 52 32');
  drawing.append(symbolGroup(entry));
  return drawing;
}
