// Exact 16 x 16 DFT of binary masks. Frequency coordinates wrap modulo 16.
export const N = 256;
export const freq = i => [(i % 16) - 8, (i >> 4) - 8];
const cos = [], sin = [];
for (let k = 0; k < N; k++) {
  const [u,v] = freq(k);
  cos[k] = new Float64Array(N);
  sin[k] = new Float64Array(N);
  for (let p=0;p<N;p++) {
    const phase = 2*Math.PI*(u*(p%16)+v*(p>>4))/16;
    cos[k][p]=Math.cos(phase); sin[k][p]=Math.sin(phase);
  }
}
export function spectrum(ranks, count) {
  return cos.map((row,k) => {
    let a=0,b=0;
    for(let p=0;p<N;p++) if(ranks[p]<count) { a+=row[p]; b+=sin[k][p]; }
    return a*a+b*b;
  });
}
// Minimize weighted power in the low band and selected conjugate pair.
// The spatial interaction kernel is the inverse transform of these weights.
export function generate(seed, radius, point, weight) {
  function random() {
    seed=(Math.imul(seed,1664525)+1013904223)>>>0;
    return seed/4294967296;
  }
  const order=Array.from({length:N},(_,i)=>i);
  for(let i=N-1;i>0;i--) {const j=Math.floor(random()*(i+1)); [order[i],order[j]]=[order[j],order[i]];}
  const kernel=new Float64Array(N);
  cos.forEach((row,k)=>{
    const [u,v]=freq(k);
    if(!u&&!v)return;
    const w=Number(Math.hypot(u,v)<=radius)+(k===point?weight:0);
    for(let p=0;p<N;p++)kernel[p]+=w*row[p];
  });
  const delta=(a,b)=>(((a-b)&15)+16*(((a>>4)-(b>>4))&15));
  const field=new Float64Array(N), mask=new Uint8Array(N);
  function flip(p,on) {
    mask[p]=on;
    for(let q=0;q<N;q++)field[q]+=(on?1:-1)*kernel[delta(q,p)];
  }
  function best(on) {
    let score=Infinity, chosen;
    for(const p of order) if(mask[p]!==on) {
      const cost=(on?1:-1)*field[p];
      if(cost<score){score=cost; chosen=p;}
    }
    return chosen;
  }
  for(const p of order.slice(0,128))flip(p,1);
  for(let i=0;i<256;i++){
    const p=best(0); flip(p,0); const q=best(1);
    if(field[q]>=field[p]-1e-8){flip(p,1);break;}
    flip(q,1);
  }
  const half=mask.slice(), ranks=new Uint8Array(N);
  for(let i=127;i>=0;i--){const p=best(0); ranks[p]=i; flip(p,0);}
  for(const p of order) if(half[p])flip(p,1);
  for(let i=128;i<N;i++){const p=best(1);ranks[p]=i;flip(p,1);}
  return ranks;
}
