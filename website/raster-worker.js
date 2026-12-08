async function load() {
  let api;
  const wasi = {
    environ_get: () => 0,
    environ_sizes_get(count, bytes) {
      const view = new DataView(api.memory.buffer);
      view.setUint32(count, 0, true);
      view.setUint32(bytes, 0, true);
      return 0;
    },
    fd_close: () => 8, fd_prestat_get: () => 8,
    fd_prestat_dir_name: () => 8, fd_write: () => 8,
    proc_exit(code) { throw Error('Renderer exit ' + code); }
  };
  const [wasm, font] = await Promise.all([
    WebAssembly.instantiateStreaming(fetch('contour.wasm'), {wasi_snapshot_preview1: wasi}),
    fetch('CrimsonText-Regular.ttf').then(response => response.arrayBuffer())
  ]);
  api = wasm.instance.exports;
  api._initialize();
  const address = api.font_input(font.byteLength);
  if (!address) throw Error('Cannot allocate font data');
  new Uint8Array(api.memory.buffer, address, font.byteLength).set(new Uint8Array(font));
  if (!api.font_open()) throw Error('Cannot read specimen font');
  return api;
}
const ready = load();
onmessage = async ({data: {glyph, size, revision}}) => {
  try {
    const api = await ready;
    const id = api.glyph_for(glyph.codePointAt(0));
    const side = Math.ceil(size * 1.15);
    const pen = (side - size * api.advance_em()) / 2;
    function draw(method) {
      const ptr = api.begin_canvas(side, side);
      if (!ptr || !api.draw_glyph(id, size, pen, side * 0.72, method)) throw Error('Glyph unavailable');
      return new Uint8Array(api.memory.buffer, ptr, side * side).slice();
    }
    const bandspan = draw(0);
    const freetype = draw(1);
    postMessage({revision, side, bandspan, freetype}, [bandspan.buffer, freetype.buffer]);
  } catch {
    postMessage({revision, error: 'Could not render this specimen.'});
  }
};
