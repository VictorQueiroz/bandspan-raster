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
worker.onmessage = ({data}) => {
  if (data.revision !== revision) return;
  if (data.error) { status.textContent = data.error; return; }
  canvas.width = canvas.height = data.side;
  const ctx = canvas.getContext('2d');
  const img = ctx.createImageData(data.side, data.side);
  data.alpha.forEach((a, i) => img.data.set([33, 59, 45, a], i * 4));
  ctx.putImageData(img, 0, 0);
  status.textContent = data.side + ' × ' + data.side + ' coverage mask';
};
worker.onerror = () => { status.textContent = 'The renderer could not start.'; };
size.oninput = render;
render();
