import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { generate } from './rank-spectrum.mjs';

const header = readFileSync(new URL('../renderer/spectrum-dither.hpp', import.meta.url), 'utf8');
const entries = header.match(/spectrumDither\s*=\s*\{([^}]+)\}/s)[1].match(/\d+/g).map(Number);
const ranks = [...generate(42, 2, 137, 4)];
assert.deepEqual(entries, ranks);
assert.equal(new Set(ranks).size, 256);
console.log('Verified all 256 threshold ranks.');
