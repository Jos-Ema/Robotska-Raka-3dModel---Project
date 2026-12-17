/** ui.js — лизгачи за зглобовите (по еден за секој DH зглоб, со ознака и вредност во степени). */
export function buildSliders(container, DH, onChange) {
  container.innerHTML = '';
  const sliders = [];

  DH.forEach((j, i) => {
    if (j.fixed) return; // фиксиран зглоб нема лизгач
    const wrap = document.createElement('div');
    wrap.className = 'slider-row';
    wrap.innerHTML = `
      <label>${j.name} <span class="val" id="val-${i}">0.0°</span></label>
      <input type="range" id="sl-${i}" min="${j.min}" max="${j.max}" step="0.5" value="0">
    `;
    container.appendChild(wrap);

    const input = wrap.querySelector('input');
    const out = wrap.querySelector('.val');
    input.addEventListener('input', () => {
      const deg = parseFloat(input.value);
      out.textContent = deg.toFixed(1) + '°';
      onChange(i, deg);
    });

    sliders.push({ input, out, idx: i });
  });

  return sliders;
}

export function updateSliders(sliders, qDeg) {
  sliders.forEach((s) => {
    const val = Number(qDeg[s.idx] || 0);
    s.input.value = val;
    s.out.textContent = val.toFixed(1) + '°';
  });
}

