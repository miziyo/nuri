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
