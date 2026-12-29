// The image and the readout use the same unfiltered, integer-step records.
const data = JSON.parse(document.getElementById('samples').textContent);
const dt = Number(document.body.dataset.tick);
const display = x => Number(x.toPrecision(6)).toString().replace(/-/g, '−');
for (const panel of document.querySelectorAll('.inspect')) {
  const id = panel.dataset.id;
  const { bounds, channels } = data[id];
  const { segments } = panel.dataset;
  const commands = JSON.parse(segments);
  const area = panel.querySelector('.plot');
  const lines = [...area.querySelectorAll('i')];
  const slider = panel.querySelector('input');
  const count = Number(slider.max);
  const labels = panel.querySelectorAll('[data-ch]');

  function show(step) {
    slider.value = Math.max(1, Math.min(count, step));
    const n = Number(slider.value);
    panel.querySelector('.instant').textContent = `第 ${n} 拍   ·   ${(n*dt).toFixed(3)} s`;
    slider.setAttribute('aria-valuetext', `第 ${n} 拍，${(n*dt).toFixed(3)} 秒`);
    let left = n;
    for (const [ticks, ...u] of commands) {
      if (left <= ticks) {
        panel.querySelector('.command').textContent = u.join(' / ') + ' rad/s';
        break;
      }
      left -= ticks;
    }
    lines.forEach((line, i) => {
      const [x0, x1] = bounds.x[i];
      line.style.cssText = `top:${100*bounds.top}%; bottom:${100*bounds.bottom}%; left:${100*(x0+(x1-x0)*n/count)}%;`;
    });
    labels.forEach(row => {
      const [k, g] = channels[row.dataset.ch];
      [k[n-1],g[n-1],k[n-1]-g[n-1]].forEach((x,i) => {
        row.cells[i+1].textContent = display(x);
      });
    });
  }

  slider.addEventListener('input', () => show(slider.value));
  panel.querySelectorAll('button[data-move]').forEach(button => {
    button.addEventListener('click', () => show(Number(slider.value) + Number(button.dataset.move)));
  });
  panel.querySelectorAll('button[data-step]').forEach(button => {
    button.addEventListener('click', () => show(button.dataset.step));
  });
  area.addEventListener('click', event => {
    const box = area.getBoundingClientRect();
    const x = (event.clientX - box.left)/box.width;
    for (const [x0, x1] of bounds.x) {
      if (x >= x0 && x <= x1) show(Math.round(count * (x-x0)/(x1-x0)));
    }
  });
  show(slider.value);
  panel.classList.add('active');
}
