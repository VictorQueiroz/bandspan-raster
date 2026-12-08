// Compare two built reactors against the same TrueType font and draw sequence.
import fs from 'node:fs';
import { createHash } from 'node:crypto';
import assert from 'node:assert/strict';
import { WASI } from 'node:wasi';

const [before, after, fontPath = 'website/CrimsonText-Regular.ttf'] = process.argv.slice(2);
if (!before || !after) throw Error('Expected baseline.wasm candidate.wasm [font.ttf]');
const font = fs.readFileSync(fontPath);
async function load(file) {
  const wasi = new WASI({version:'preview1'});
  const {instance} = await WebAssembly.instantiate(fs.readFileSync(file), wasi.getImportObject());
  wasi.initialize(instance);
  const api = instance.exports;
  const address = api.font_input(font.length);
  new Uint8Array(api.memory.buffer, address, font.length).set(font);
  assert(api.font_open());
  return api;
}
const engines = await Promise.all([load(before),load(after)]);
// Pin the complete mask independently of the two-build comparison. Only the
// published specimen file owns this glyph ID and expected coverage.
const sha256 = bytes => createHash('sha256').update(bytes).digest('hex');
if (sha256(font) === '48e6c5d5ad1d01599d374ecb817e15890d1feb3b8a3a88e527d44c90389e1f06') {
  for (const api of engines) {
    const ptr = api.begin_canvas(26,26);
    assert(api.draw_glyph(21,13,13/3+.25,13.375,0));
    const mask = new Uint8Array(api.memory.buffer,ptr,26*26);
    assert.equal(mask[13*26+11],243,'Nonzero union at the crossing');
    assert.equal(sha256(mask),'f5918455bafa1d414dd0cc9a1b2b46b2c0f7aca579877e33d5b1c9392b637c72');
  }
}
let glyphCount = 0;
for (let i=0; i<font.readUInt16BE(4); i++) {
  const off=12+i*16;
  if (font.toString('ascii',off,off+4)==='maxp')
    glyphCount=font.readUInt16BE(font.readUInt32BE(off+8)+4);
}
assert(glyphCount);
let masks=0, bytes=0;
function check(id,size,side,x,y,method,overlap=false) {
  const planes=engines.map(api=>{
    const ptr=api.begin_canvas(side,side);
    assert(api.draw_glyph(id,size,x,y,method));
    if (overlap) assert(api.draw_glyph(id,size,x-2,y+1,method));
    return Buffer.from(api.memory.buffer,ptr,side*side);
  });
  if (!planes[0].equals(planes[1])) throw Error(JSON.stringify({id,size,side,x,y,method,overlap}));
  masks++;
  bytes+=planes[0].length;
}
for (let size=12;size<=92;size++) {
  const side=Math.ceil(1.15*size);
  for (const ch of 'g&RQ8') {
    const id=engines[0].glyph_for(ch.codePointAt(0));
    const x=(side-size*engines[0].advance_em())/2;
    for(const method of [0,1]) check(id,size,side,x,side*.72,method);
  }
}
for(const size of [13,32,64,92,128]) {
  const side=size*2;
  for(let id=0;id<glyphCount;id++) {
    // Fully visible first draw, cache admission, repeat on ink, then a clipped hit.
    check(id,size,side,size/3+.25,size+.375,0);
    check(id,size,side,size/3+.25,size+.375,0);
    check(id,size,side,size/3+.25,size+.375,0,true);
    check(id,size,side,-size+size/3+.25,size+.375,0,true);
  }
}
console.log(JSON.stringify({fontPath,glyphCount,masks,bytes,differingBytes:0}));
