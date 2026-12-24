// 요소를 만드는 짧은 함수. 글은 늘 textContent로 넣는다 (파일의 이름이 HTML로 읽히지 않게).

export function make(tag, settings = {}, ...children) {
  const element = document.createElement(tag);
  for (const [name, value] of Object.entries(settings)) {
    if (value === undefined || value === null) continue;
    if (name.startsWith('on')) element.addEventListener(name.slice(2), value);
    else if (name in element && name !== 'list') element[name] = value;
    else element.setAttribute(name, value);
  }
  element.append(...children.filter((child) => child !== null && child !== undefined));
  return element;
}

export const facts = (pairs) => make('dl', { className: 'facts' }, ...pairs.flatMap(([name, value]) => [make('dt', {}, name), make('dd', {}, value)]));

// 숫자를 읽기 좋은 자리까지 쓴다.
export const short = (value, digits = 4) => Number(value.toPrecision(digits)).toLocaleString('ko-KR', { maximumFractionDigits: 6 });

export const exact = (value) => Number(value.toPrecision(12)); // 단위를 바꿀 때 생기는 끝자리를 지운다.

// 내용을 다시 만들되, 글을 적던 칸 (aria-label이 같은 칸)과 적던 글은 지킨다.
export function refill(container, ...children) {
  const active = container.contains(document.activeElement) ? document.activeElement : null;
  const [name, text] = [active?.getAttribute('aria-label'), active?.value];
  const isDirty = active?.matches('input:not([type="checkbox"]), textarea') && text !== active.defaultValue;
  container.replaceChildren(...children.filter((child) => child !== null && child !== undefined));
  const again = name && [...container.querySelectorAll('[aria-label]')].find((element) => element.getAttribute('aria-label') === name);
  if (!again) return;
  again.focus({ preventScroll: true });
  if (isDirty) again.value = text;
}
