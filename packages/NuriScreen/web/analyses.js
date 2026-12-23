// 화면에서 조건을 정할 수 있는 해석의 목록. 새 해석은 ANALYSES에 한 줄을 더한다.

import { structure, vibration } from './structure_conditions.js';
import { heat } from './heat_conditions.js';

export const ANALYSES = { solid3d_static: structure, heat3d_steady: heat, solid3d_modal: vibration };

// 풀기 전에 꼭 정할 것. 목록에 없는 해석은 조작 case_check의 답만 본다.
export function missingOf(app) {
  const analysis = ANALYSES[app.case.solver];
  if (!analysis) return [];
  return [...(app.case.data.material ? [] : ['재질을 고르십시오.']), ...analysis.missing(app)];
}
