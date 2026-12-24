// 요소를 만드는 짧은 함수. 글은 늘 textContent로 넣는다 (파일의 이름이 HTML로 읽히지 않게).

export function make(tag, settings = {}, ...children) {
  const element = document.createElement(tag);
  for (const [name, value] of Object.entries(settings)) {
    if (value === undefined || value === null) continue;
    if (name.startsWith('on')) element.addEventListener(name.slice(2), value);
    else if (name in element && name !== 'list') {
      if (name === 'value' && 'defaultValue' in element) element.defaultValue = value; // refill이 고친 칸인지 안다.
      element[name] = value;
    } else element.setAttribute(name, value);
  }
  element.append(...children.filter((child) => child !== null && child !== undefined));
  return element;
}

export const facts = (pairs) => make('dl', { className: 'facts' }, ...pairs.flatMap(([name, value]) => [make('dt', {}, name), make('dd', {}, value)]));

// 숫자를 읽기 좋은 자리까지 쓴다.
export const short = (value, digits = 4) => Number(value.toPrecision(digits)).toLocaleString('ko-KR', { maximumFractionDigits: 6 });

export const exact = (value) => Number(value.toPrecision(12)); // 단위를 바꿀 때 생기는 끝자리를 지운다.

const markTyped = (event) => { event.target.dataset.typed = ''; };

// 내용을 다시 만들되, 글을 적던 칸 (aria-label이 같은 칸)과 적던 글과 고른 글자는 지킨다.
export function refill(container, ...children) {
  container.addEventListener('input', markTyped, true); // 같은 함수는 한 번만 붙는다. 칸의 oninput보다 먼저 돈다.
  const active = container.contains(document.activeElement) ? document.activeElement : null;
  const [name, text, start, end] = [active?.getAttribute('aria-label'), active?.value, active?.selectionStart, active?.selectionEnd];
  const isText = active?.matches('input:not([type="checkbox"]), textarea'), isDirty = isText && text !== active.defaultValue;
  container.replaceChildren(...children.filter((child) => child !== null && child !== undefined));
  const again = name && [...container.querySelectorAll('[aria-label]')].find((element) => element.getAttribute('aria-label') === name);
  if (!again) return;
  again.focus({ preventScroll: true });
  if (isDirty) again.value = text;
  if (!isText || !again.matches('input, textarea')) return;
  // 고른 글자를 잃으면 새로 적는 숫자가 앞의 숫자에 이어 붙는다 (1 대신 10을 적으면 110). 숫자 칸은 고른 자리를 알려 주지 않는다.
  if (Number.isInteger(start)) again.setSelectionRange(start, end);
  else if ('typed' in active.dataset) {
    again.dataset.typed = '';
    again.value = '';
    again.value = text; // 값이 바뀌면 적는 자리가 글의 끝으로 간다.
  } else again.select();
}
