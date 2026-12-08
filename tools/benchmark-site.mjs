// Run from the repository root: node tools/benchmark-site.mjs [candidate.wasm [output.json [baseline.wasm]]]
import fs from 'node:fs';
import os from 'node:os';
import { createHash } from 'node:crypto';
import { WASI } from 'node:wasi';

const [candidate = 'build/wasm/contour.wasm', output = 'website/benchmark.json', baseline] = process.argv.slice(2);
const font = fs.readFileSync('website/CrimsonText-Regular.ttf');
const letters = 'g&RQ8';
const repeats = 200;
const roundsPerSeries = 41;
const series = 3;
async function load(file) {
  const wasm = fs.readFileSync(file);
  const wasi = new WASI({version:'preview1'});
  const {instance} = await WebAssembly.instantiate(wasm, wasi.getImportObject());
  wasi.initialize(instance);
  const api = instance.exports;
  function openFont() {
    const ptr = api.font_input(font.length);
    new Uint8Array(api.memory.buffer,ptr,font.length).set(font);
    if (!api.font_open()) throw Error('Font unavailable');
  }
  openFont();
  const glyphs = Array.from(letters,ch=>{
    const id=api.glyph_for(ch.codePointAt(0));
    return {id,advance:api.advance_em()};
  });
  function draws(size,method,first) {
    const side=Math.ceil(1.15*size);
    const batches=first?20:1, loops=first?1:repeats;
    let elapsed=0;
    for(let batch=0;batch<batches;batch++) {
      if(first) openFont();
      const start=performance.now();
      for(let i=0;i<loops;i++) for(const {id,advance} of glyphs) {
        api.begin_canvas(side,side);
        if(!api.draw_glyph(id,size,(side-size*advance)/2,side*.72,method)) throw Error('Draw failed');
      }
      elapsed+=performance.now()-start;
    }
    return elapsed*1000/(batches*loops*glyphs.length);
  }
  return {draws,report:{node:process.version,cpu:os.cpus()[0].model,rounds:roundsPerSeries*series,series,roundsPerSeries,drawsPerRound:repeats*letters.length,
    glyphs:letters,font:'Crimson Text Regular',units:'microseconds per draw',
    wasmSha256:createHash('sha256').update(wasm).digest('hex'),measurements:[]}};
}
const files = baseline ? [candidate, baseline] : [candidate];
const engines = await Promise.all(files.map(load));
const median = values => [...values].sort((a,b)=>a-b)[Math.floor(values.length/2)];
const sizes = [13,32,64,92];
for (const engine of engines) {
  engine.report.measurements = sizes.map(size => ({size,samples:[[],[]],firstDraw:[[],[]]}));
}
for (let pass=0; pass<series; pass++) {
  for (const size of pass % 2 ? [...sizes].reverse() : sizes) {
    const rows = engines.map(engine => engine.report.measurements[sizes.indexOf(size)]);
    for(const first of [false,true]) {
      // Alternate the build order independently of method order within each round.
      for(let j=-8;j<roundsPerSeries;j++) {
        for(const method of [j&1,1-(j&1)]) {
          for(let i=0;i<engines.length;i++) {
            const index=(i+((j>>1)&1))%engines.length;
            const time=engines[index].draws(size,method,first);
            if(j>=0) rows[index][first?'firstDraw':'samples'][method].push(time);
          }
        }
      }
    }
  }
}
for (const engine of engines) {
  for (const row of engine.report.measurements) {
    [row.bandspan,row.freetype]=row.samples.map(median);
    [row.firstBandspan,row.firstFreetype]=row.firstDraw.map(median);
  }
}
const report=engines[0].report;
if(baseline) report.baseline=engines[1].report;
fs.writeFileSync(output,JSON.stringify(report,null,2)+'\n');
