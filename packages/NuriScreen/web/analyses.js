// 화면에서 조건을 정할 수 있는 해석의 목록. 새 해석은 ANALYSES에 한 줄을 더한다.

import { randomShaking, shaking, structure, vibration } from './structure_conditions.js';
import { contact, contactRandom, contactShaking, contactVibration } from './contact_conditions.js';
import { heat, transientHeat } from './heat_conditions.js';
import { assemblyHeat, transientAssemblyHeat } from './heat_assembly_conditions.js';
import { flow } from './flow_conditions.js';
import { isAssemblyShape, isInternalFlow, lostFaces } from './conditions.js';

export const ANALYSES = { solid3d_static: structure, heat3d_steady: heat, heat3d_transient: transientHeat, solid3d_modal: vibration, solid3d_harmonic: shaking, solid3d_random: randomShaking, flow3d: flow };
// 부품이 여럿인 형상의 해석.
export const ASSEMBLY_ANALYSES = { solid3d_contact: contact, heat3d_steady: assemblyHeat, heat3d_transient: transientAssemblyHeat, solid3d_modal: contactVibration, solid3d_harmonic: contactShaking, solid3d_random: contactRandom };
export const analysesOf = (shape) => (isAssemblyShape(shape) ? ASSEMBLY_ANALYSES : ANALYSES);

// 지금 케이스의 해석. 화면에서 고칠 수 없는 케이스면 undefined다.
export function analysisOf(app) {
  const { solver } = app.case;
  if (solver === 'flow3d' && !isInternalFlow(app)) return undefined;
  return analysesOf(app.shape)[solver] ?? ANALYSES[solver] ?? ASSEMBLY_ANALYSES[solver];
}
// 물질의 표: 케이스의 표 이름과 화면의 이름.
export const SUBSTANCES = { material: '재질', fluid: '유체' };
export const substanceTable = (analysis) => analysis.table ?? 'material';

// 풀기 전에 꼭 정할 것. 목록에 없는 해석은 조작 case_check의 답만 본다.
export function missingOf(app) {
  const analysis = analysisOf(app);
  if (!analysis) return [];
  const table = substanceTable(analysis), lost = lostFaces(app);
  return [...(lost.length ? [`이 형상에 없는 면에 조건이 있습니다: ${lost.map((face) => (typeof face === 'number' ? `면 ${face}` : face)).join(', ')}. 그 조건의 면을 다시 고르거나 조건을 지우십시오.`] : []),
    ...(app.case.data[table] ? [] : [`${table === 'fluid' ? '유체를' : '재질을'} 고르십시오.`]), ...analysis.missing(app)];
}
