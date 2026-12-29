import init,{Corridor} from "./pkg/transit_reflex_local.js";
const ready=init();let game=null,timer=null,queued=0,phase=0;
function snapshot(){self.postMessage({state:JSON.parse(game.snapshot()),running:timer!==null})}
function pause(){if(timer!==null){clearInterval(timer);timer=null}}
function advance(code){const alive=game.advance(code);if(!alive)pause();return alive}
self.onmessage=async({data})=>{try{await ready;if(data.type==="reset"){pause();game?.free();game=new Corridor(data.seed,data.difficulty);queued=0;phase=0;snapshot()}else if(!game){throw Error("Initialize native corridor first")}else if(data.type==="start"){if(timer===null){timer=setInterval(()=>{try{const alive=advance(queued);queued=0;if(++phase%3===0||!alive)snapshot()}catch(e){pause();self.postMessage({error:String(e)})}},1000/60);snapshot()}}else if(data.type==="pause"){pause();snapshot()}else if(data.type==="input"){if(timer===null){advance(data.code);snapshot()}else queued=data.code}else if(data.type==="export"){self.postMessage({receipt:game.receipt()})}}catch(e){pause();self.postMessage({error:String(e)})}};
