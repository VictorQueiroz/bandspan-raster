const worker = new Worker('raster-worker.js');
const canvas = document.querySelector('canvas');
const status = document.querySelector('#status');
const size = document.querySelector('#size');
let glyph = 'g';
let revision = 0;
function render() {
  for (const button of document.querySelectorAll('#choices button')) {
    button.setAttribute('aria-pressed', String(button.textContent === glyph));
  }
  document.querySelector('#amount').textContent = size.value + ' px';
  worker.postMessage({glyph, size: Number(size.value), revision: ++revision});
}
for (const letter of ['g', '&', 'R', 'Q', '8']) {
  const button = document.createElement('button');
  button.textContent = letter;
  button.onclick = () => { glyph = letter; render(); };
  document.querySelector('#choices').append(button);
}
let latest;
const view = document.querySelector('#view');
function paint() {
  if (!latest || latest.revision !== revision) return;
  const {side, bandspan, freetype} = latest;
  canvas.width = canvas.height = side;
  const ctx = canvas.getContext('2d');
  const img = ctx.createImageData(side, side);
  let changes = 0;
  let maximum = 0;
  bandspan.forEach((alpha, i) => {
    const delta = alpha - freetype[i];
    if (delta) changes++;
    maximum = Math.max(maximum, Math.abs(delta));
    let pixel = [33, 59, 45, view.value === 'freetype' ? freetype[i] : alpha];
    if (view.value === 'diff' && delta) {
      pixel = delta > 0 ? [155, 48, 9, 255] : [38, 82, 179, 255];
    }
    img.data.set(pixel, i * 4);
  });
  ctx.putImageData(img, 0, 0);
  status.textContent = changes + ' of ' + side * side + ' pixels differ · largest alpha difference ' + maximum + '/255';
  canvas.setAttribute('aria-label', view.selectedOptions[0].text + ' for ' + glyph);
}
view.onchange = paint;
worker.onmessage = ({data}) => {
  if (data.revision !== revision) return;
  if (data.error) { status.textContent = data.error; return; }
  latest = data;
  paint();
};
worker.onerror = () => { status.textContent = 'The renderer could not start.'; };
size.oninput = render;
render();

async function loadBenchmarks() {
  const response = await fetch('benchmark.json');
  if (!response.ok) throw Error('Benchmark data unavailable');
  const report = await response.json();
  for (const row of report.measurements) {
    const tr = document.querySelector('#timings').insertRow();
    for (const text of [row.size + ' px', row.firstBandspan.toFixed(2), row.firstFreetype.toFixed(2), row.bandspan.toFixed(2), row.freetype.toFixed(2)]) {
      tr.insertCell().textContent = text;
    }
  }
  const largest = report.measurements.at(-1);
  const previous = report.baseline?.measurements.find(row => row.size === largest.size);
  if (previous) {
    document.querySelector('#profile').textContent = 'At ' + largest.size +
      ' px, first draws took ' + previous.firstBandspan.toFixed(2) + ' µs on the previous build and ' +
      largest.firstBandspan.toFixed(2) + ' µs on this build. Bandspan selects the next union scanline from active edges and sorted contour minima, and copies cleaned rings directly when they need no intersection repair.';
  }
  document.querySelector('#protocol').textContent = report.cpu + ' · Node ' + report.node +
    ' · ' + report.font + ' · ' + report.glyphs + '. Each warmed-up WebAssembly renderer ran ' +
    report.rounds + ' alternating-order batches of ' + report.drawsPerRound +
    ' repeated draws per size. First-draw batches used 20 fresh faces and five distinct glyphs per face. Font loading and presentation are excluded.';
}
loadBenchmarks().catch(() => { document.querySelector('#protocol').textContent = 'Benchmark data could not be loaded.'; });
