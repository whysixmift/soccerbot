const vm=require('node:vm'), assert=require('node:assert/strict'), fs=require('node:fs');
const code=fs.readFileSync('include/robot/phone_page.h','utf8').split('<script>')[1].split('</script>')[0];
const dirs=[...'FBLR'].map(dir=>({dataset:{dir},setPointerCapture(){},classList:{add(){},remove(){}}}));
const nodes={},sent=[];
let socket,now=0,pulse,gen=1;
class WS {
 constructor(){socket=this;this.readyState=1;this.bufferedAmount=0}
 send(frame){sent.push(frame.split(' '))}
 close(){this.readyState=3}
}
const ctx={window:{},location:{host:'192.168.4.1'},document:{body:{classList:{toggle(){}}},querySelectorAll:()=>dirs,getElementById:i=>nodes[i]??={value:20}},WebSocket:WS,setInterval(fn){pulse=fn},performance:{now:()=>now}};
vm.runInNewContext(code,ctx);
const ack=(ms=10,state='ready')=>{
 now+=ms;
 const [action,,,,seq]=sent.at(-1);
 if(action==='S')gen++;
 socket.onmessage({data:JSON.stringify({id:1,gen,seq:+seq,state,tick:now,yaw:0,l:0,r:0})});
};
const advance=ms=>{now+=ms;pulse()};
const cmd=c=>assert.equal(sent.at(-1)[0],c);
const e={isPrimary:true,pointerId:1,button:0,preventDefault(){}};
socket.onopen();cmd('?');ack();
for(let i=0;i<100;i++){advance(210);cmd('?');ack(i%7===0?270:14);assert.equal(nodes.status.textContent,'Terhubung')}
for(const b of dirs){
 b.onpointerdown(e);cmd(b.dataset.dir);ack();advance(65);cmd(b.dataset.dir);
 b.onpointerup(e);cmd('S');ack();
}
dirs[0].onpointerdown(e);advance(305);cmd('S');advance(1600);
assert(dirs[0].disabled);assert.equal(nodes.status.textContent,"Lambat");advance(2100);advance(510);socket.onopen();cmd('?');ack();advance(210);cmd('?');ack();
dirs[0].onpointerdown(e);ctx.window.onblur();cmd('S');ack();
nodes.panic.onpointerdown();cmd('X');ack(10,'stop');assert(dirs[0].disabled);
nodes.reset.onclick();cmd('C');ack();assert(!dirs[0].disabled);
advance(210);ack(10,'busy');assert(dirs[0].disabled);
console.log('PASS: idle jitter, 4 directions, release, stalled link, reconnect, blur, E-stop, reset, gamepad lock');

advance(210);ack(10,'other');assert(dirs[0].disabled);
advance(210);ack(390);assert.equal(nodes.status.textContent,'Lambat');
advance(210);ack();assert.equal(nodes.status.textContent,'Terhubung');
ctx.document.hidden=true;ctx.document.onvisibilitychange();assert(dirs[0].disabled);
ctx.document.hidden=false;ctx.document.onvisibilitychange();socket.onopen();cmd('?');ack();
assert(!dirs[0].disabled);console.log('PASS: observer, slow response, recovery, hidden tab');
