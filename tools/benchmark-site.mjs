// Run from the repository root after building the release WASM.
import fs from 'node:fs';
import os from 'node:os';
import { createHash } from 'node:crypto';
import { WASI } from 'node:wasi';

const wasm = fs.readFileSync('build/wasm/contour.wasm');
const wasi = new WASI({version:'preview1'});
const {instance} = await WebAssembly.instantiate(wasm, wasi.getImportObject());
wasi.initialize(instance);
const api = instance.exports;
const font = fs.readFileSync('website/CrimsonText-Regular.ttf');
function openFont() {
  const address = api.font_input(font.length);
  new Uint8Array(api.memory.buffer, address, font.length).set(font);
  if (!api.font_open()) throw Error('Font unavailable');
}
openFont();
const glyphs = Array.from('g&RQ8', char => {
  const id = api.glyph_for(char.codePointAt(0));
  return {id, advance:api.advance_em()};
});
const repeats = 200;
const rounds = 11;
const measurements = [];
for (const size of [13,32,64,92]) {
  const side = Math.ceil(1.15 * size);
  function sample(method) {
    const start = performance.now();
    for (let i=0; i<repeats; i++) {
      for (const {id, advance} of glyphs) {
        api.begin_canvas(side, side);
        if (!api.draw_glyph(id,size,(side-size*advance)/2,side*.72,method)) throw Error('Draw failed');
      }
    }
    return (performance.now()-start)*1000/(repeats*glyphs.length);
  }
  sample(0); sample(1);
  const samples = [[], []];
  for (let j=0;j<rounds;j++) {
    for (const method of [j%2,1-j%2]) samples[method].push(sample(method));
  }
  const firstDraw = [[], []];
  for (let j = 0; j < rounds; j++) {
    for (const method of [j%2, 1-j%2]) {
      let elapsed = 0;
      for (let pass = 0; pass < 20; pass++) {
        openFont();
        const start = performance.now();
        for (const {id, advance} of glyphs) {
          api.begin_canvas(side, side);
          if (!api.draw_glyph(id, size, (side-size*advance)/2, side*.72, method)) throw Error('First draw failed');
        }
        elapsed += performance.now() - start;
      }
      firstDraw[method].push(elapsed * 1000 / (20 * glyphs.length));
    }
  }
  const median = values => [...values].sort((a,b)=>a-b)[Math.floor(values.length/2)];
  measurements.push({size,bandspan:median(samples[0]),freetype:median(samples[1]),firstBandspan:median(firstDraw[0]),firstFreetype:median(firstDraw[1]),samples,firstDraw});
}
const report = {node:process.version,cpu:os.cpus()[0].model,rounds,drawsPerRound:repeats*glyphs.length,
  glyphs:'g&RQ8',font:'Crimson Text Regular',units:'microseconds per draw',wasmSha256:createHash('sha256').update(wasm).digest('hex'),measurements};
fs.writeFileSync('website/benchmark.json',JSON.stringify(report,null,2)+'\n');
