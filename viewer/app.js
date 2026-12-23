// SPDX-FileCopyrightText: 2026 ASTER Humanoid contributors
// SPDX-License-Identifier: MIT
import * as T from 'three'
import {OrbitControls} from 'three/addons/controls/OrbitControls.js'
import {RoomEnvironment} from 'three/addons/environments/RoomEnvironment.js'
const $=s=>document.getElementById(s)
const v=(...a)=>new T.Vector3(...a)
const set=(s,x)=>{$(s).textContent=x}
const press=(b,on)=>b.setAttribute('aria-pressed',String(on))
const fmt=x=>Number(x).toLocaleString('en-US',{maximumFractionDigits:3})
const buttons=(el,label,fn,cls='')=>{
  const b=document.createElement('button')
  b.textContent=label;b.className=cls;b.onclick=fn;$(el).append(b)
  return b
}
const zones={
 all:['整機','整機總成','SYSTEM / 01','固定頸托、雙側肩臂、胸腰與骨盆、雙腿及前掌。從上方分區選擇總成，或搜尋實例。',r=>true],
 head:['頭頸','金屬頭骨與頸架','HEAD / 02','此區顯示 H01 的 14 件及原頸托 C04。眼窩與耳側只留安裝環。八支 M3 的有效牙深待確認。',r=>r.zone==='Head'||r.id==='C04'],
 arm:['左手臂','肩胛至五指','ARM / 03','肩前抬、外展與肱骨旋轉構成近端三軸。手肘用齒輪與螺桿傳動，手腕由前臂兩套直線驅動協作。',r=>r.zone==='LeftArm'||r.id==='S01'||/^S01_[FP]/.test(r.id)],
 hand:['腕與手','活動腕與五指','HAND / 04','兩根腕桿推拉萬向腕架，拇指與其餘四指各有指驅。圖中橙銅色路徑為中立姿勢佈線。',r=>r.zone==='LeftArm'&&/^(F|H|W|D\d\d|Nut[AB]|Rod[AB]|Slide[AB])$/.test(r.owner)],
 body:['胸腰','胸腰與骨盆','CORE / 05','腰轉、側傾與俯仰由三條軸分擔。琥珀色的肩、腰與髖部補強板採用 R2 版本。',r=>r.zone==='Body'],
 power:['機電','機載電腦與電池','POWER / 06','電腦位於胸腔，電池抽屜位於骨盆。插頭、線尾與隔振件僅為裝配包絡，尚未完成配電保護設計。',r=>['Computer','Battery'].includes(r.zone)],
 leg:['左腿','髖部至踝足','LEG / 07','膝部採同步帶，兩支小腿螺桿經球頭連桿協同改變踝足方向。橫向滑座側載須實測。',r=>['Thigh','Shin','Foot','LegCable'].includes(r.zone)||r.id.startsWith('PL_')],
 foot:['左足','前掌四連桿','FOOT / 08','M11P 曲柄、M12P 傳力桿、M16P 前掌搖臂與 M20P 足墊。可搜尋 M13H 和 M13F 查看兩端肩銷。',r=>r.zone==='Foot']
}
const handed={arm:['右手臂','右側肩胛至五指',r=>r.zone==='RightArm'||r.id==='C05'||/^C05_[FP]/.test(r.id)],
 hand:['右腕與手','右腕與五指',r=>r.zone==='RightArm'&&/^(F|H|W|D[0-9][0-9]|Nut[AB]|Rod[AB]|Slide[AB])$/.test(r.owner.replace(/^rt_/,''))],
 leg:['右腿','右髖部至踝足',r=>r.zone==='RightLeg'||r.id.startsWith('PR_')],
 foot:['右足','右前掌四連桿',r=>r.zone==='RightLeg'&&/^X_(M[12]|TM1)/.test(r.id)]}
for (const [key,[label,title,filter]] of Object.entries(handed)){
   zones[key+'R']=[label,title,zones[key][2]+' R','右側鏡像配置用於比對機構空間。螺紋、馬達側別、線束和插頭鐘位須另核。',filter]
}
const opts={diag:['斜視',[.58,.14,1]],front:['正面',[0,0,1]],side:['側面',[1,0,0]],back:['背面',[0,0,-1]],top:['俯視',[0,1,.0001]]}
const layers={metal:'骨架',drive:'驅動',fastener:'緊固',cable:'走線',other:'其餘'}
const layerOf=r=>['cable','plug'].includes(r.role)?'cable':['drive','belt','bearing'].includes(r.role)?'drive':r.role==='fastener'?'fastener':r.role==='part'&&!['BUY','KIT','PU','POM','PA12'].includes(r.material)?'metal':'other'
const scene=new T.Scene(),camera=new T.OrthographicCamera(-1,1,1,-1,.00001,40)
const objects=new Map(),visibleLayers=new Set(Object.keys(layers)),zbuttons={},lbuttons={},vbuttons={}
const highlight=new T.MeshStandardMaterial({color:0xf87936,metalness:.38,roughness:.29,emissive:0x612103})
const xray=new T.MeshStandardMaterial({color:0xfa671b,roughness:.49,metalness:.28,emissive:0x8c1c00,transparent:true,depthTest:false,opacity:.91})
const model=$('model')
let renderer,controls,db,mode='all',view='diag',picked=null,isolate=false,dirty=true
function meshFor(meta,offset,bytes,node,materials){
  // This unpacker accepts only the flat, tightly packed GLB emitted by tools/mesh.py.
  const geom=new T.BufferGeometry()
  const prim=meta.meshes[node.mesh].primitives[0]
  const attr=(i,n)=>{
    const a=meta.accessors[i],b=meta.bufferViews[a.bufferView]
    const C={5126:Float32Array,5125:Uint32Array,5123:Uint16Array}[a.componentType]
    if(!C||b.byteStride||a.sparse||b.buffer!==0||node.matrix||node.translation||node.scale||node.rotation)
      throw new Error('請使用 ASTER 的原始機構 GLB')
    return new T.BufferAttribute(new C(bytes,offset+b.byteOffset+(a.byteOffset||0),n*a.count),n)
  }
  geom.setAttribute('position',attr(prim.attributes.POSITION,3))
  geom.setAttribute('normal',attr(prim.attributes.NORMAL,3))
  geom.setIndex(attr(prim.indices,1));geom.computeBoundingBox()
  const o=new T.Mesh(geom,materials[prim.material])
  o.name=node.name
  const row=db.parts[o.name]
  if(!row||objects.has(o.name))throw new Error('實例編號不一致')
  o.userData={row,layer:layerOf(row),original:o.material}
  objects.set(o.name,o);scene.add(o)
}
function metric(name,value){
  const el=document.createElement('div');el.className='metric'
  const a=document.createElement('span'),b=document.createElement('strong')
  a.textContent=name;b.textContent=value;el.append(a,b);$('metrics').append(el)
}
function info(){
  $('metrics').replaceChildren();$('actions').replaceChildren()
  const group=zones[mode]
  if (!picked){
    set('code',group[2]);set('title',group[1]);set('intro',group[3])
    const rows=Object.values(db.parts).filter(group[4])
    const fixed=rows.filter(r=>db.fasteners[r.id]).length
    const routes=rows.filter(r=>db.routes[r.id]).length
    metric('區內實體',fmt(rows.length)+' 件')
    metric('模型估重',fmt(rows.reduce((a,r)=>a+Number(r.design_g),0)/1000)+' kg')
    metric('螺絲與肩銷',fmt(fixed)+' 筆')
    metric('線路',fmt(routes)+' 條')
    if(mode==='all')metric('設計身高','1,700 mm')
    return
  }
  const r=picked.userData.row
  const f=db.fasteners[r.id],w=db.routes[r.id]
  set('code',r.id);set('title',r.name);set('intro',r.notes||'未附個別註記，請依裝配基準和圖面檢查。')
  for(const [k,x] of [['料號',r.code],['父連桿',r.owner],['材質或分類',r.material],['製程',r.process],['設計估重',fmt(r.design_g)+' g']])metric(k,x)
  if(f){
    metric('鎖入件',f.into)
    metric('名義旋入',fmt(f.nominal_engagement_mm)+' mm')
    metric('底部餘量',f.bottom_margin_mm?fmt(f.bottom_margin_mm)+' mm':'牙深待確認')
    if(objects.has(f.into))buttons('actions','查看鎖入件',()=>select(objects.get(f.into),true))
  }
  if(w){
    metric('中心線長',fmt(w.length_mm)+' mm')
    metric('外徑',fmt(2*w.radius_mm)+' mm')
    metric('估算最小彎曲半徑',fmt(w.min_bend_estimate_mm)+' mm')
  }
  buttons('actions',isolate?'回到總成':'只看此件',()=>{isolate=!isolate;show(true)},'primary')
  buttons('actions','定位',()=>aim(picked))
  buttons('actions','取消選取',()=>select(null,true))
}
function aim(only=null){
  const bounds=new T.Box3()
  for(const o of objects.values()) if(only?o===only:o.visible)bounds.union(o.geometry.boundingBox)
  if(bounds.isEmpty())return
  const c=bounds.getCenter(v()),s=bounds.getSize(v()),dir=v(...opts[view][1]).normalize()
  const d=Math.max(s.length()*2.4,.1)
  controls.target.copy(c);camera.position.copy(c).addScaledVector(dir,d)
  camera.lookAt(c);camera.updateMatrixWorld()
  const mat=camera.matrixWorldInverse,box=bounds.clone().applyMatrix4(mat),size=box.getSize(v())
  const a= Math.max(.001,size.y,size.x/(camera.right*1.70))
  camera.zoom=2/(a*1.23)
  controls.minZoom=.18;controls.maxZoom=Math.max(1400,camera.zoom*4)
  camera.updateProjectionMatrix();controls.update()
  for(const key in vbuttons)press(vbuttons[key],key===view)
  dirty=true
}
function show(reframe){
  let count=0,sum=0
  for(const o of objects.values()){
    const {row,layer,original}=o.userData
    o.visible=isolate?o===picked:zones[mode][4](row)&&visibleLayers.has(layer)
    o.material=o===picked?(isolate?highlight:xray):original
    if(o.visible){count++;sum+=Number(row.design_g)}
  }
  for(const k in zbuttons)press(zbuttons[k],k===mode)
  for(const k in lbuttons){press(lbuttons[k],visibleLayers.has(k));lbuttons[k].disabled=isolate}
  set('total',count?'顯示 '+fmt(count)+' 件 · '+fmt(sum/1000)+' kg':'未顯示零件，請開啟圖層')
  info();if(reframe)aim();dirty=true
}
function clearSearch(){ $('options').replaceChildren();$('search').value='' }
function select(o,reframe=false){
  const old=isolate
  isolate=false;picked=o
  if(o){
    const r=o.userData.row
    if (!zones[mode][4](r))mode='all'
    visibleLayers.add(o.userData.layer)
  }
  clearSearch();show(old||(!o&&reframe))
  if(o&&reframe)aim(o)
}
function reset(k){
  clearSearch();mode=k;view='diag';picked=null;isolate=false
  Object.keys(layers).forEach(x=>visibleLayers.add(x));show(true)
}
function resize(){
  const r=$('stage').getBoundingClientRect()
  if(r.width<=0||r.height<=0)return
  renderer.setSize(r.width,r.height,false);camera.right=r.width/r.height;camera.left=-camera.right
  camera.updateProjectionMatrix();aim()
}
function search(){
  const term=$('search').value.trim().toLowerCase()
  $('options').replaceChildren()
  if(!term)return
  const hits=[...objects.values()].filter(o=>{
    const r=o.userData.row
    return [r.id,r.code,r.name].some(t=>t.toLowerCase().includes(term))
  }).sort((a,b)=>Number(b.name.toLowerCase()===term)-Number(a.name.toLowerCase()===term))
  if(!hits.length){set('options','查無符合的零件。');return}
  for(const obj of hits.slice(0,15)){
    buttons('options',obj.name+' · '+obj.userData.row.name,()=>select(obj,true))
  }
}
function attach(){
  for(const k of ['all','head','body','power','arm','armR','hand','handR','leg','legR','foot','footR'])zbuttons[k]=buttons('zones',zones[k][0],()=>reset(k))
  for(const k of Object.keys(opts))vbuttons[k]=buttons('views',opts[k][0],()=>{view=k;aim()})
  for(const k of Object.keys(layers))lbuttons[k]=buttons('layers',layers[k],()=>{
    if(visibleLayers.has(k))visibleLayers.delete(k);else visibleLayers.add(k)
    if(picked&&!visibleLayers.has(picked.userData.layer))picked=null
    show(false)
  })
  $('reset').onclick=()=>reset('all')
  $('theme').onclick=()=>{
    const night=$('stage').classList.toggle('night')
    set('theme',night?'淺色背景':'深色背景')
    press($('theme'),night)
  }
  $('about').onclick=()=>$('license').showModal()
  $('search').oninput=search
  $('search').onkeydown=e=>{
    if(e.key==='Enter')$('options').querySelector('button')?.click()
    if(e.key==='Escape')clearSearch()
  }
  let at
  const ray=new T.Raycaster()
  model.addEventListener('pointerdown',e=>{at=[e.clientX,e.clientY,e.pointerId]})
  model.addEventListener('pointerup',e=>{
    if(!at||at[2]!==e.pointerId||Math.hypot(at[0]-e.clientX,at[1]-e.clientY)>4||e.button!==0)return
    const r=model.getBoundingClientRect()
    ray.setFromCamera({x:2*(e.clientX-r.left)/r.width-1,y:1-2*(e.clientY-r.top)/r.height},camera)
    const hit=ray.intersectObjects([...objects.values()].filter(o=>o.visible),false)[0]
    if(hit)select(hit.object)
    else if(!isolate)select(null,true)
  })
  document.addEventListener('keydown',e=>{
    if(e.key==='Escape'&&!$('license').open&&document.activeElement!==$('search'))select(null,true)
  })
}
async function open(){
  renderer=new T.WebGLRenderer({canvas:model,alpha:true,antialias:true,powerPreference:'high-performance',preserveDrawingBuffer:true})
  renderer.toneMapping=T.NeutralToneMapping;renderer.toneMappingExposure=.81;renderer.setPixelRatio(Math.min(devicePixelRatio,1.75));renderer.outputColorSpace=T.SRGBColorSpace
  controls=new OrbitControls(camera,model);controls.enableDamping=false
  controls.addEventListener('change',()=>dirty=true)
  const env=new RoomEnvironment(),pm=new T.PMREMGenerator(renderer)
  scene.environment=pm.fromScene(env,.025).texture;scene.environmentIntensity=.62;env.dispose();pm.dispose()
  scene.add(new T.HemisphereLight(0xf1faff,0xc5d4da,.56))
  for(const [col,p,x,y,z] of [[0xfff1e1,2.3,-4,6,6],[0xb8e4ff,2.3,3,4,-4],[0xffffff,1.45,4,1,4],[0x93bdd0,1.2,-3,-4,0]]){
    const s=new T.DirectionalLight(col,p);s.position.set(x,y,z);scene.add(s)
  }
  const encoded=$('binary').textContent.trim();$('binary').remove()
  const decoded=atob(encoded),u=new Uint8Array(decoded.length)
  for(let i=0;i<u.length;i++)u[i]=decoded.charCodeAt(i)
  const stream=new Blob([u]).stream().pipeThrough(new DecompressionStream('gzip'))
  const data=await new Response(stream).arrayBuffer()
  const len=new DataView(data).getUint32(0,true)
  const decoder=new TextDecoder()
  db=JSON.parse(decoder.decode(new Uint8Array(data,4,len)))
  const bytes=data.slice(4+len)
  const n=new DataView(bytes).getUint32(12,true)
  const meta=JSON.parse(decoder.decode(new Uint8Array(bytes,20,n)))
  const mats=meta.materials.map(m=>{
    const p=m.pbrMetallicRoughness
    return new T.MeshStandardMaterial({color:new T.Color(...p.baseColorFactor.slice(0,3)),roughness:p.roughnessFactor,metalness:p.metallicFactor})
  })
  for (const node of meta.nodes)meshFor(meta,28+n,bytes,node,mats)
  if(objects.size!==db.info.solids)throw new Error('零件數與清單不符')
  attach();reset('all');resize()
  new ResizeObserver(resize).observe($('stage'))
  function draw(){
    if(dirty){renderer.render(scene,camera);dirty=false}
    requestAnimationFrame(draw)
  }
  draw();$('status').hidden=true
  document.body.dataset.ready='yes'
}
open().catch(e=>{set('status','載入失敗，請使用支援 WebGL 2 與 gzip 的桌面瀏覽器。'+e.message);console.error(e)})
