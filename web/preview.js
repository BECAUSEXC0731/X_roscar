// 仅供直接打开本地 HTML 时预览，PlatformIO 不嵌入此文件。
document.querySelectorAll('nav a,.brand').forEach(a=>{
  a.href=a.id==='configLink'?'#config':'#drive';
});
window.onhashchange=()=>location.reload();
const demo={mode:'STA',drive:'auto',epoch:1,owner:0,ros:1,imu:1,lidar:1,ip:'192.168.1.42',
  uptimeMs:83000,rssi:-54,leaseStops:0,pingMisses:0,rosSessions:1,rosLastLoss:'none',
  rosMaxGapMs:58,imuMaxGapMs:12,udpErrors:0,publishErrors:0,
  period:20000,overruns:0,wheels:[0,0,0,0]};
const cfg={ssid:'X_ROSCAR',ip:'pc.local',port:8888,ns:'',kin_type:1,track:165,
  wheel_base:140,omega_scale:1,mm_per_tick:.28};
for(let i=1;i<=4;i++)Object.assign(cfg,{['kp'+i]:.28,['ki'+i]:.08,['kd'+i]:.01});
try{Object.assign(cfg,JSON.parse(sessionStorage.getItem('previewConfig')))}catch{}
demo.kin=Number(cfg.kin_type);

const presetStore={config:[],pid:[]};
try{
  const saved=JSON.parse(sessionStorage.getItem('previewPresets'));
  if(saved&&Array.isArray(saved.config)&&Array.isArray(saved.pid))
    Object.assign(presetStore,{config:saved.config,pid:saved.pid});
}catch{}
function savePreviewPresets(){
  try{sessionStorage.setItem('previewPresets',JSON.stringify(presetStore))}catch{}
}
function params(data){
  if(!data)return {};
  if(typeof data.entries==='function')return Object.fromEntries(data.entries());
  return {...data};
}
const CONFIG_KEYS=['ssid','ip','port','ns','kin_type','track','wheel_base','omega_scale','mm_per_tick'];
const PID_KEYS=[];
for(let i=1;i<=4;i++)for(const k of ['kp','ki','kd'])PID_KEYS.push(k+i);
function rememberConfigPreset(){
  const p={};
  for(const k of CONFIG_KEYS)p[k]=['ssid','ip','ns'].includes(k)?String(cfg[k]||''):Number(cfg[k]);
  p.has_pass=false;
  p.name=(p.ssid||'')+' · '+(p.ns||(p.kin_type?'麦轮':'差速'));
  const idx=presetStore.config.findIndex(x=>CONFIG_KEYS.every(k=>String(x[k])===String(p[k])));
  if(idx>=0){p.name=presetStore.config[idx].name||p.name;presetStore.config.splice(idx,1)}
  presetStore.config.unshift(p);
  presetStore.config=presetStore.config.slice(0,6);
  savePreviewPresets();
}
function rememberPidPreset(){
  const p={};
  for(const k of PID_KEYS)p[k]=Number(cfg[k]);
  p.name=(cfg.ns||(Number(cfg.kin_type)?'麦轮':'差速'))+' · PID';
  const idx=presetStore.pid.findIndex(x=>PID_KEYS.every(k=>String(x[k])===String(p[k])));
  if(idx>=0){p.name=presetStore.pid[idx].name||p.name;presetStore.pid.splice(idx,1)}
  presetStore.pid.unshift(p);
  presetStore.pid=presetStore.pid.slice(0,6);
  savePreviewPresets();
}
if(!presetStore.config.length)rememberConfigPreset();
if(!presetStore.pid.length)rememberPidPreset();

window.previewApi=async(path,data)=>{
  if(path==='/api/config')return cfg;
  if(path==='/api/presets'){
    if(data){
      const q=params(data);
      const list=q.kind==='config'?presetStore.config:q.kind==='pid'?presetStore.pid:null;
      const id=Number(q.id);
      if(q.action!=='delete'||!list||!Number.isInteger(id)||id<0||id>=list.length)
        return {ok:false,error:'预设不存在'};
      list.splice(id,1);
      savePreviewPresets();
      return {ok:true};
    }
    return {ok:true,
      config:presetStore.config.map((p,i)=>({...p,id:i})),
      pid:presetStore.pid.map((p,i)=>({...p,id:i}))};
  }
  if(path==='/api/stop'||path==='/api/mode'){
    demo.drive=path==='/api/stop'?'locked':data.action==='unlock'?'manual':'auto';
    demo.owner=0;demo.epoch++;demo.wheels.fill(0);
  }
  if(path==='/api/cmd'&&demo.drive!=='locked'){
    const x=data.vx*1000,y=data.vy*1000,r=data.wz*(+cfg.track+(demo.kin?+cfg.wheel_base:0))/2;
    demo.drive='manual';demo.wheels=[x-y-r,x+y-r,x-y+r,x+y+r];
    demo.owner=x||y||r?data.owner:0;
    if(!demo.owner)demo.epoch++;
  }
  if(path==='/save'||path==='/api/pid'){
    for(const [k,v] of Object.entries(params(data)))if(k in cfg)cfg[k]=v;
    demo.kin=Number(cfg.kin_type);
    try{sessionStorage.setItem('previewConfig',JSON.stringify(cfg))}catch{}
    if(path==='/save')rememberConfigPreset();else rememberPidPreset();
    return {ok:true,...demo};
  }
  return {...demo};
};
