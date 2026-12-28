const fs=require('fs'),assert=require('assert'),vm=require('vm');
const els={},noop=()=>{}
class Option {constructor(t,v){this.value=v}}
function elem(id) {
 if(els[id])return els[id];return els[id]={style:{},options:[],clientWidth:1100,add(o){if(!this.options.length)this.value=o.value;this.options.push(o)},appendChild:noop,
 getContext:()=>new Proxy({},{get:()=>noop})}
}
const ctx={document:{getElementById:elem,createElement:elem},Option,window:{},requestAnimationFrame:noop}
const text=fs.readFileSync(process.argv[2]||'results/comparison.html','utf8').split('<script>')[1].split('</script>')[0]
vm.runInNewContext(text,ctx)
for(let o of els.select.options){els.select.value=o.value;els.select.onchange()
 for(let s of els.spot.options){els.spot.value=s.value;els.spot.onchange()}
 els.next.onclick();els.prev.onclick()
 if(!els.contact.hidden)els.contact.onclick()
 for(let k of ['B0','B7'])assert(els['v'+k].innerHTML.includes('目标净间隙'))
}
assert.equal(els.select.options.length,6);console.log(els.select.options.length,'sets')
