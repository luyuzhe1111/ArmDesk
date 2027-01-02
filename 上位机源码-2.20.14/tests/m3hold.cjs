const fs=require('node:fs'),assert=require('node:assert/strict'),path=require('node:path');
const sha=b=>require('node:crypto').createHash('sha256').update(b).digest('hex').toUpperCase();
const source=fs.readFileSync(process.argv[2]);
assert.equal(sha(source),'E95CF4C0FC7244C9C1423015DF992CED681E393E80A38003E1E3B7D4D9F9AFE0');
const [input]=JSON.parse(source),points=structuredClone(input.points);
for(const n of [11,22,33]){
  const before=points[n-2].pos[2],after=points[n].pos[2];
  assert.equal(before,-798.7);
  assert.equal(before,after);
  assert.equal(points[n-1].pos[2],-798.6);
  points[n-1].pos[2]=before;
}
function compile(pts){
  let pos=input.start,sv=input.servos;
  const step=360/3200,cap=3840;
  const steps=[];
  for(const [point,pt] of pts.entries()){
    const n=steps.length;
    assert(pt.drive===null&&pt.xy===null&&!pt.repeatServos);
    for(const [i,to] of pt.pos.entries()){
      const begin=pos[i],delta=to-begin;
      const total=Math.sign(delta)*Math.round(Math.abs(delta)/step);
      if(!total)continue;
      const count=Math.abs(total)<=cap?1:Math.ceil(Math.abs(total)/(cap-8));
      let used=0,from=begin;
      for(let a=1;a<=count;a++){
        const end=Math.round(total*a/count),p=end-used;
        const target=a===count?to:begin+end*step;
        assert(p!==0 && Math.abs(p)<=cap);
        steps.push({point,i,p,from,to:target});
        used=end;from=target;
      }
    }
    if(pt.grasp!==undefined){
      assert.equal(pt.grasp,450);
      steps.push({point,i:3,angle:750},{point,i:3,angle:pt.grasp});
    }
    pt.servos.forEach((angle,k)=>{
      if(k===0&&pt.grasp!==undefined)return;
      if(angle!==null && angle!==sv[k])steps.push({point,i:k+3,angle});
    });
    if(steps.length===n)steps.push({point,i:7,ms:500});
    pos=pt.pos;sv=pt.servos;
  }
  return steps;
}
assert.deepEqual(compile(input.points),input.steps);
const id=Date.now();

const doc={...input,name:'可选 三物料 M2目标230 M3放料保持原位',time:id,id,points,steps:compile(points)};
const omit=s=>s.i===2&&[11,12,22,23,33,34].includes(s.point+1);
assert.equal(doc.points.length,35);assert.equal(doc.steps.length,52);
assert.deepEqual(doc.steps,input.steps.filter(s=>!omit(s)));
assert(input.steps.filter(omit).every(s=>Math.abs(s.p)===1));
console.log('PASS only 6 M3 single-pulse reversal commands removed, 52 unchanged steps');
fs.writeFileSync(process.argv[3],JSON.stringify([doc]),{flag:'wx'});
