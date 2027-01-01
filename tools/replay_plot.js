// Embedded with numeric series in report.html; no network or local file reads.
const select = document.getElementById('channel');
const legend = document.getElementById('legend');
const lines = document.getElementById('lines');
const colors = { log: '#ad5a07', model: '#007b77', input: '#426bc7', error: '#8751ad' };
const labels = { log: '日志', model: '模型', input: '输入', error: '残差' };
const { n, start, dt, segment } = replay;
const steps = segment ? Math.round(segment / dt) : n;
const x = i => 94 + 864 * i / (n - 1);

function plot(curves, error) {
  const values = Object.values(curves).flatMap(points => points.map(p => p[1]));
  let lo = Math.min(...values), hi = Math.max(...values);
  if (error) { lo = Math.min(0, lo); hi = Math.max(0, hi); }
  const pad = Math.max(1e-8, (hi - lo) * .07);
  lo -= pad; hi += pad;
  const height = error ? 94 : 164;
  const y = v => 10 + height * (hi - v) / (hi - lo);
  const precision = Math.max(0, Math.min(10, 2 - Math.floor(Math.log10(hi - lo))));
  const ticks = error ? 2 : 4;
  let svg = `<svg viewBox="0 0 1010 ${height + 42}" font-size="12" fill="#476580">`;
  for (let j = 0; j <= ticks; j++) {
    const v = lo + (hi - lo) * j / ticks;
    svg += `<path stroke="#e1eaee" d="M94 ${y(v)}h864"/><text x="86" y="${y(v)+4}" text-anchor="end">${v.toFixed(precision)}</text>`;
  }
  for (let j = 0; j <= 8; j++) {
    const i = j * (n - 1) / 8;
    svg += `<path stroke="#e1eaee" d="M${x(i)} 10v${height}"/><text x="${x(i)}" y="${height+30}" text-anchor="middle">${(start + i*dt).toFixed((n-1)*dt < 1 ? 4 : 2)}</text>`;
  }
  if (error) svg += `<path stroke="#8593a0" d="M94 ${y(0)}h864"/>`;
  const dense = n / steps > 80;
  if (!dense) for (let i = steps; i < n; i += steps) {
    svg += `<path stroke="#657588" stroke-dasharray="4 4" d="M${x(i)} 10v${height}"/>`;
  }
  for (const [role, points] of Object.entries(curves)) {
    let last = -1, path = '';
    for (const [i, value] of points) {
      const block = Math.floor(i / steps);
      const move = last < 0 || (role !== 'log' && last !== block);
      path += (move ? 'M' : 'L') + x(i).toFixed(2) + ' ' + y(value).toFixed(2);
      if (dense && move) path += 'h.1';
      last = block;
    }
    svg += `<path d="${path}" fill="none" stroke="${colors[role]}" stroke-width="1.8" stroke-linecap="round" ${role === 'log' && curves.model ? 'stroke-dasharray="6 3"' : ''}/>`;
  }
  return svg + '</svg>';
}

function draw() {
  const group = replay.plots[select.value];
  legend.innerHTML = Object.keys(group.series[0].lines).map(k => `<span style="color:${colors[k]}">━ ${labels[k]}</span>`).join('')
    + (segment ? (n / steps > 80 ? `每 ${segment} s 重置` : '┆ 分段重置') : '');
  lines.innerHTML = group.series.map(s => {
    const { error, ...curves } = s.lines;
    return `<h3>${s.name}　<small>${group.unit}</small></h3>` + plot(curves, false)
      + (error ? '<small>残差 · 模型 − 日志</small>' + plot({ error }, true) : '');
  }).join('');
}
select.addEventListener('change', draw);
for (const link of document.querySelectorAll('[data-field]')) link.addEventListener('click', () => {
  select.value = link.dataset.field;
  draw();
});
draw();
