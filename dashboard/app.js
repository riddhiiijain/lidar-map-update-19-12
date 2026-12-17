/* CEC201 point-cloud viewer. Dependency-free; point cloud data is never uploaded. */
(() => {
  'use strict';
  const $ = id => document.getElementById(id);
  const config = window.PROJECT_CONFIG || {};
  const fnum = new Intl.NumberFormat('en-US');
  const team = String(config.teamName || config.teamNumber || '').trim();
  $('teamLabel').textContent = team ? `Team ${team}` : 'Not specified';
  $('topbarTeam').textContent = team ? `Team ${team}` : 'Team —';
  document.title = `${config.projectName || 'LiDAR Model Update'} | Team ${team || 'CEC201'}`;
  let toastTimeout;
  function toast(message) {
    $('toast').textContent = message;
    $('toast').classList.add('show');
    clearTimeout(toastTimeout);
    toastTimeout = setTimeout(() => $('toast').classList.remove('show'), 5000);
  }
  const canvas = $('glCanvas');
  let gl;
  try { gl = canvas.getContext('webgl', { antialias: true, preserveDrawingBuffer: true, alpha: true }); }
  catch (_) {}
  // Lightweight 2D projection fallback for computers where WebGL is disabled.
  let ctx2d = gl ? null : canvas.getContext('2d');
  if (!gl && !ctx2d) toast('This browser cannot create a 3D viewer. Try Chrome, Firefox, or Edge.');
  const view = { yaw: 0.76, pitch: 0.39, distance: 10, baseDistance: 10, target: [0, 0, 0], pointSize: Number(config.viewer?.defaultPointSize) || 2.5, model: null, isDrag: false, dragX: 0, dragY: 0, pan: false };
  const $size = $('pointSize');
  $size.value = String(view.pointSize); $('pointSizeVal').textContent = `${view.pointSize}px`;
  $size.addEventListener('input', () => { view.pointSize = Number($size.value); $('pointSizeVal').textContent = `${view.pointSize}px`; });

  // PLY scalar types. Both ASCII and binary little-/big-endian vertex records are supported.
  const types = {
    char: ['getInt8', 1], int8: ['getInt8', 1], uchar: ['getUint8', 1], uint8: ['getUint8', 1],
    short: ['getInt16', 2], int16: ['getInt16', 2], ushort: ['getUint16', 2], uint16: ['getUint16', 2],
    int: ['getInt32', 4], int32: ['getInt32', 4], uint: ['getUint32', 4], uint32: ['getUint32', 4],
    float: ['getFloat32', 4], float32: ['getFloat32', 4], double: ['getFloat64', 8], float64: ['getFloat64', 8]
  };
  function parsePLY(buffer, maxPoints) {
    const prefix = new TextDecoder('ascii').decode(buffer.slice(0, Math.min(buffer.byteLength, 262144)));
    const match = /(?:^|\n)end_header[ \t]*\r?\n/.exec(prefix);
    if (!match) throw new Error('PLY header was not found or is too large.');
    const dataStart = match.index + match[0].length;
    const header = prefix.slice(0, dataStart).replace(/\r/g, '').split('\n');
    if (header[0].trim() !== 'ply') throw new Error('This file is not a valid PLY point cloud.');
    let format = '', total = 0, readingVertices = false, properties = [];
    for (const line of header) {
      const fields = line.trim().split(/\s+/);
      if (fields[0] === 'format') format = fields[1];
      if (fields[0] === 'element') {
        readingVertices = fields[1] === 'vertex';
        if (readingVertices) total = Number(fields[2]);
      }
      if (fields[0] === 'property' && readingVertices) {
        if (fields[1] === 'list') throw new Error('Variable-length vertex properties are not supported. Export a standard vertex-only PLY.');
        if (!types[fields[1]]) throw new Error(`Unsupported PLY vertex type: ${fields[1]}`);
        properties.push({ name: fields[2].toLowerCase(), type: fields[1], bytes: types[fields[1]][1] });
      }
    }
    if (!Number.isSafeInteger(total) || total <= 0) throw new Error('No vertex records found in this PLY.');
    if (!['ascii', 'binary_little_endian', 'binary_big_endian'].includes(format)) throw new Error(`Unsupported PLY format: ${format}`);
    const p = name => properties.findIndex(x => x.name === name);
    const ix = p('x'), iy = p('y'), iz = p('z');
    if ([ix, iy, iz].some(i => i < 0)) throw new Error('The PLY must contain vertex properties x, y, and z.');
    const red = p('red') >= 0 ? p('red') : p('diffuse_red');
    const green = p('green') >= 0 ? p('green') : p('diffuse_green');
    const blue = p('blue') >= 0 ? p('blue') : p('diffuse_blue');
    const hasColors = red >= 0 && green >= 0 && blue >= 0;
    const stride = Math.max(1, Math.ceil(total / Math.max(1000, maxPoints)));
    const positions = new Float32Array(Math.ceil(total / stride) * 3);
    const colors = new Float32Array(positions.length);
    const min = [Infinity, Infinity, Infinity], max = [-Infinity, -Infinity, -Infinity];
    let rendered = 0, valid = 0;
    let binaryView, rowBytes = 0, offsets;
    if (format !== 'ascii') {
      offsets = properties.map(o => {const v = rowBytes; rowBytes += o.bytes; return v;});
      if (dataStart + total * rowBytes > buffer.byteLength) throw new Error('PLY data is incomplete or truncated.');
      binaryView = new DataView(buffer);
    }
    const little = format === 'binary_little_endian';
    let asciiLines, asciiPtr = 0;
    if (format === 'ascii') asciiLines = new TextDecoder('utf-8').decode(buffer.slice(dataStart));
    function colorValue(value, type) {
      if (!Number.isFinite(value)) return 0;
      let d = (type === 'ushort' || type === 'uint16') ? 65535 : (type === 'uchar' || type === 'uint8') ? 255 : (value > 1 ? 255 : 1);
      return Math.max(0, Math.min(1, value / d));
    }
    const colorIdx = [red, green, blue];
    function consume(values, i) {
      const x = values[ix], y = values[iy], z = values[iz];
      if (![x, y, z].every(Number.isFinite)) return;
      valid++;
      min[0] = Math.min(x, min[0]); min[1] = Math.min(y, min[1]); min[2] = Math.min(z, min[2]);
      max[0] = Math.max(x, max[0]); max[1] = Math.max(y, max[1]); max[2] = Math.max(z, max[2]);
      if (i % stride !== 0) return;
      const off = rendered * 3;
      positions[off] = x; positions[off + 1] = y; positions[off + 2] = z;
      if (hasColors) {
        for (let j = 0; j < 3; j++) colors[off + j] = colorValue(values[colorIdx[j]], properties[colorIdx[j]].type);
      } else { colors[off] = 0.36; colors[off + 1] = 0.87; colors[off + 2] = 0.82; }
      rendered++;
    }
    if (binaryView) {
      const values = new Array(properties.length);
      for (let i = 0; i < total; i++) {
        const start = dataStart + i * rowBytes;
        // Decode coordinates for all vertices for accurate extents; decode RGB only for sampled vertices.
        values[ix] = binaryView[types[properties[ix].type][0]](start + offsets[ix], little);
        values[iy] = binaryView[types[properties[iy].type][0]](start + offsets[iy], little);
        values[iz] = binaryView[types[properties[iz].type][0]](start + offsets[iz], little);
        if (hasColors && i % stride === 0) for (const j of colorIdx) values[j] = binaryView[types[properties[j].type][0]](start + offsets[j], little);
        consume(values, i);
      }
    } else {
      for (let i = 0; i < total; i++) {
        let end = asciiLines.indexOf('\n', asciiPtr);
        if (end < 0) end = asciiLines.length;
        const line = asciiLines.slice(asciiPtr, end).trim();
        asciiPtr = end + 1;
        if (!line) throw new Error(`PLY vertex line ${i + 1} is missing.`);
        const vals = line.split(/\s+/).map(Number);
        if (vals.length < properties.length) throw new Error(`PLY vertex ${i + 1} has insufficient properties.`);
        consume(vals, i);
      }
    }
    if (!valid || !rendered) throw new Error('The point cloud has no finite 3D coordinates.');
    const center = [(min[0]+max[0])/2, (min[1]+max[1])/2, (min[2]+max[2])/2];
    // Open3D/typical geospatial coordinates are Z-up; WebGL viewer uses Y-up.
    for (let i = 0; i < rendered; i++) {
      const o = i * 3, x = positions[o], y = positions[o+1], z = positions[o+2];
      positions[o] = x - center[0]; positions[o+1] = z - center[2]; positions[o+2] = -(y - center[1]);
    }
    return { positions: positions.slice(0, rendered*3), colors: colors.slice(0, rendered*3), total, valid, rendered, min, max, hasColors, format, stride };
  }

  const cross = (a,b) => [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]];
  const norm = a => {const l = Math.hypot(...a)||1;return a.map(x=>x/l)};
  function lookAt(eye, at) {
    const z = norm(eye.map((x,i) => x-at[i])), x = norm(cross([0,1,0],z)), y = cross(z,x);
    return new Float32Array([x[0],y[0],z[0],0,x[1],y[1],z[1],0,x[2],y[2],z[2],0,-x.reduce((s,v,i)=>s+v*eye[i],0),-y.reduce((s,v,i)=>s+v*eye[i],0),-z.reduce((s,v,i)=>s+v*eye[i],0),1]);
  }
  function perspective(fov, ratio, near, far) {
    const f = 1 / Math.tan(fov / 2), nf = 1/(near-far);
    return new Float32Array([f/ratio,0,0,0,0,f,0,0,0,0,(far+near)*nf,-1,0,0,2*far*near*nf,0]);
  }
  let shaderProgram, attrs, uniforms, pointsBuffer, colorsBuffer, gridBuffer, gridColorBuffer, gridCount=0;
  function shader(type, source) {
    const sh = gl.createShader(type); gl.shaderSource(sh,source); gl.compileShader(sh);
    if(!gl.getShaderParameter(sh,gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(sh));
    return sh;
  }
  if (gl) {
    try {
      const vertex = shader(gl.VERTEX_SHADER, 'attribute vec3 aPos; attribute vec3 aColor; uniform mat4 uProj; uniform mat4 uView; uniform float uSize; varying vec3 vColor; void main(){vColor=aColor;gl_Position=uProj*uView*vec4(aPos,1.0);gl_PointSize=uSize;}');
      const frag = shader(gl.FRAGMENT_SHADER, 'precision mediump float;varying vec3 vColor;uniform float uPoints;void main(){if(uPoints>0.5){vec2 p=gl_PointCoord*2.0-1.0;if(dot(p,p)>1.0)discard;}gl_FragColor=vec4(vColor,1.0);}');
      shaderProgram=gl.createProgram();gl.attachShader(shaderProgram,vertex);gl.attachShader(shaderProgram,frag);gl.linkProgram(shaderProgram);
      if (!gl.getProgramParameter(shaderProgram,gl.LINK_STATUS)) throw new Error(gl.getProgramInfoLog(shaderProgram));
      attrs = {position:gl.getAttribLocation(shaderProgram,'aPos'),color:gl.getAttribLocation(shaderProgram,'aColor')};
      uniforms = {projection:gl.getUniformLocation(shaderProgram,'uProj'),view:gl.getUniformLocation(shaderProgram,'uView'),size:gl.getUniformLocation(shaderProgram,'uSize'),points:gl.getUniformLocation(shaderProgram,'uPoints')};
      pointsBuffer=gl.createBuffer();colorsBuffer=gl.createBuffer();gridBuffer=gl.createBuffer();gridColorBuffer=gl.createBuffer();
      gl.enable(gl.DEPTH_TEST);gl.depthFunc(gl.LEQUAL);
    } catch(err) { console.warn('WebGL setup unavailable; using projected point viewer:', err);gl=null;ctx2d=canvas.getContext('2d'); }
  }
  function sendArray(buffer,array) {gl.bindBuffer(gl.ARRAY_BUFFER,buffer);gl.bufferData(gl.ARRAY_BUFFER,array,gl.STATIC_DRAW);}
  function bindAttrib(buffer,loc) {gl.bindBuffer(gl.ARRAY_BUFFER,buffer);gl.enableVertexAttribArray(loc);gl.vertexAttribPointer(loc,3,gl.FLOAT,false,0,0);}
  function makeGrid(maxRange, minFloor) {
    const extent = Math.max(maxRange,0.0001)*0.85, spacing = extent / 8;
    const pts=[], cols=[];
    const add = (a,b,c) => {pts.push(...a,...b);cols.push(...c,...c);};
    for(let i=-8;i<=8;i++){
      const q=i*spacing;
      const c=i===0?[0.14,0.45,0.47]:[0.10,0.21,0.27];
      add([-extent,minFloor,q],[extent,minFloor,q],c);
      add([q,minFloor,-extent],[q,minFloor,extent],c);
    }
    gridCount = pts.length/3;
    sendArray(gridBuffer,new Float32Array(pts));sendArray(gridColorBuffer,new Float32Array(cols));
  }
  function resizeGL(){
    if(!gl && !ctx2d)return;
    const bounds=canvas.getBoundingClientRect(), dpr=Math.min(window.devicePixelRatio||1,2);
    const w=Math.max(1,Math.floor(bounds.width*dpr)),h=Math.max(1,Math.floor(bounds.height*dpr));
    if(canvas.width!==w||canvas.height!==h){canvas.width=w;canvas.height=h;if(gl)gl.viewport(0,0,w,h);}
  }
  let last2dDraw = 0;
  function draw(){
    if(ctx2d && view.model && performance.now()-last2dDraw>42){
      last2dDraw=performance.now();resizeGL();
      const w=canvas.width,h=canvas.height;ctx2d.clearRect(0,0,w,h);
      const eye=[view.target[0]+view.distance*Math.cos(view.pitch)*Math.sin(view.yaw),view.target[1]+view.distance*Math.sin(view.pitch),view.target[2]+view.distance*Math.cos(view.pitch)*Math.cos(view.yaw)];
      const forward=norm(eye.map((v,i)=>v-view.target[i]));
      const right=norm(cross([0,1,0],forward));const up=cross(forward,right);
      const points=view.model.positions, rgb=view.model.colors, n=view.model.rendered;
      const skip=Math.max(1,Math.ceil(n/30000));const focal=h/(2*Math.tan(Math.PI/6));const size=view.pointSize*Math.min(window.devicePixelRatio||1,2);
      for(let i=0;i<n;i+=skip){const j=i*3;const delta=[points[j]-eye[0],points[j+1]-eye[1],points[j+2]-eye[2]];
        const depth=-delta.reduce((sum,v,k)=>sum+v*forward[k],0);if(depth<=0.00001)continue;
        const x=w/2+delta.reduce((sum,v,k)=>sum+v*right[k],0)*focal/depth;
        const y=h/2-delta.reduce((sum,v,k)=>sum+v*up[k],0)*focal/depth;
        if(x<0||y<0||x>w||y>h)continue;
        ctx2d.fillStyle=`rgb(${Math.round(rgb[j]*255)},${Math.round(rgb[j+1]*255)},${Math.round(rgb[j+2]*255)})`;
        ctx2d.fillRect(x-size*.5,y-size*.5,size,size);
      }
    }
    if(gl){
      resizeGL();gl.clearColor(0.025,0.065,0.105,0);gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);
      if(view.model){
        const e=[view.target[0]+view.distance*Math.cos(view.pitch)*Math.sin(view.yaw),view.target[1]+view.distance*Math.sin(view.pitch),view.target[2]+view.distance*Math.cos(view.pitch)*Math.cos(view.yaw)];
        gl.useProgram(shaderProgram);
        gl.uniformMatrix4fv(uniforms.projection,false,perspective(Math.PI/3,canvas.width/canvas.height,Math.max(0.00001,view.distance/10000),Math.max(100,view.distance*1000)));
        gl.uniformMatrix4fv(uniforms.view,false,lookAt(e,view.target));
        gl.uniform1f(uniforms.size,view.pointSize * Math.min(window.devicePixelRatio||1,2));
        gl.uniform1f(uniforms.points,0);
        bindAttrib(gridBuffer,attrs.position);bindAttrib(gridColorBuffer,attrs.color);gl.drawArrays(gl.LINES,0,gridCount);
        gl.uniform1f(uniforms.points,1);
        bindAttrib(pointsBuffer,attrs.position);bindAttrib(colorsBuffer,attrs.color);
        gl.drawArrays(gl.POINTS,0,view.model.rendered);
      }
    }
    requestAnimationFrame(draw);
  }
  requestAnimationFrame(draw);

  function fit(){if(!view.model)return;view.yaw=.76;view.pitch=.39;view.target=[0,0,0];view.distance=view.baseDistance;}
  $('resetBtn').addEventListener('click',fit);$('fitBtn').addEventListener('click',fit);
  const viewport=$('viewport');
  viewport.addEventListener('pointerdown',event=>{
    if(!view.model||event.target.tagName==='BUTTON')return;
    if(event.button!==0&&event.button!==1)return;
    view.isDrag=true;view.dragX=event.clientX;view.dragY=event.clientY;view.pan=event.shiftKey||event.button===1;
    viewport.setPointerCapture(event.pointerId);
  });
  viewport.addEventListener('pointermove',event=>{
    if(!view.isDrag)return;
    const dx=event.clientX-view.dragX,dy=event.clientY-view.dragY;
    view.dragX=event.clientX;view.dragY=event.clientY;
    if(view.pan){
      const ratio=view.distance/viewport.clientHeight*1.45;
      const right=[Math.cos(view.yaw),0,-Math.sin(view.yaw)];
      const up=[-Math.sin(view.pitch)*Math.sin(view.yaw),Math.cos(view.pitch),-Math.sin(view.pitch)*Math.cos(view.yaw)];
      for(let i=0;i<3;i++)view.target[i]+=(-dx*right[i]+dy*up[i])*ratio;
    }else{view.yaw-=dx*.008;view.pitch=Math.max(-1.5,Math.min(1.5,view.pitch+dy*.008));}
  });
  viewport.addEventListener('pointerup',()=>view.isDrag=false);
  viewport.addEventListener('pointercancel',()=>view.isDrag=false);
  viewport.addEventListener('wheel',event=>{if(!view.model)return;event.preventDefault();view.distance=Math.max(view.baseDistance*.01,Math.min(view.baseDistance*70,view.distance*Math.exp(event.deltaY*.0012)));},{passive:false});
  viewport.addEventListener('dblclick',fit);
  $('fullscreenBtn').addEventListener('click',()=>{if(document.fullscreenElement)document.exitFullscreen();else viewport.requestFullscreen?.().catch(()=>toast('Fullscreen not available.'));});
  $('screenshotBtn').addEventListener('click',()=>{
    if(!view.model||(!gl&&!ctx2d))return toast('Load your final point cloud before saving a screenshot.');
    const a=document.createElement('a');a.download=(team || 'CEC201')+'_LiDAR_model_view.png';a.href=canvas.toDataURL('image/png');a.click();
  });
  const fileInput=$('plyInput');
  ['uploadTopBtn','uploadEmptyBtn','uploadPanelBtn'].forEach(id=>$(id).addEventListener('click',()=>fileInput.click()));
  fileInput.addEventListener('change',()=>{const file=fileInput.files?.[0];if(file)loadFile(file);fileInput.value='';});
  let drops=0;
  document.addEventListener('dragover',e=>{e.preventDefault();});
  document.addEventListener('drop',e=>{e.preventDefault();});
  viewport.addEventListener('dragenter',e=>{e.preventDefault();drops++;$('dropOverlay').hidden=false;});
  viewport.addEventListener('dragleave',e=>{e.preventDefault();drops=Math.max(0,drops-1);if(!drops)$('dropOverlay').hidden=true;});
  viewport.addEventListener('drop',e=>{e.preventDefault();drops=0;$('dropOverlay').hidden=true;const file=e.dataTransfer?.files?.[0];if(file)loadFile(file);});

  function formatNumber(n){if(n===0)return '0';if(Math.abs(n)>=1000||Math.abs(n)<.001)return n.toExponential(2);return Number(n.toPrecision(4)).toLocaleString('en-US');}
  function formatBytes(bytes){if(bytes<1024)return `${bytes} B`;if(bytes<1048576)return `${(bytes/1024).toFixed(1)} KB`;if(bytes<1073741824)return `${(bytes/1048576).toFixed(1)} MB`;return `${(bytes/1073741824).toFixed(2)} GB`;}
  function report(model,name,size){
    $('statPoints').textContent=fnum.format(model.valid);$('statPointsHelp').textContent=model.valid===model.total?'All vertices valid':`${fnum.format(model.total-model.valid)} non-finite vertices ignored`;
    $('statRendered').textContent=fnum.format(model.rendered);
    const ranges=model.max.map((v,i)=>v-model.min[i]);
    const diagonal=Math.hypot(...ranges);
    $('statExtent').textContent=formatNumber(diagonal);
    $('statColors').textContent=model.hasColors?'RGB':'No (teal)';
    $('detailName').textContent=name;$('detailFormat').textContent=model.format.replaceAll('_',' ');
    $('detailSize').textContent=formatBytes(size);
    $('detailRanges').textContent=ranges.map((v,i)=>`${'XYZ'[i]}: ${formatNumber(v)}`).join(' / ');
    $('filePill').textContent=name.length>25?`${name.slice(0,23)}…`:name;
    $('viewStatus').textContent='MODEL LOADED';
    $('footerInfo').textContent=`${name} · ${fnum.format(model.rendered)} rendered points${model.stride>1?' · subsampled for display':''}`;
    $('emptyState').hidden=true;
    $('viewport').setAttribute('aria-label',`Interactive 3D rendering of ${name}. Drag to orbit; scroll to zoom; shift-drag to pan.`);
    view.model=model;view.baseDistance=Math.max(diagonal*1.5,0.0001);fit();
    if(gl){sendArray(pointsBuffer,model.positions);sendArray(colorsBuffer,model.colors);}
    const floor=model.min[2]-(model.min[2]+model.max[2])/2-Math.max(diagonal*.025,.000001);
    if(gl)makeGrid(Math.max(...ranges),floor);
    toast(`Loaded ${fnum.format(model.valid)} points from ${name}.`);
  }
  let loading=false;
  async function loadBuffer(buffer,name,bytes){
    if(loading)return; loading=true;$('loadingState').hidden=false;
    await new Promise(resolve=>setTimeout(resolve,60));
    try{
      if(!gl && !ctx2d)throw new Error('No supported viewer is available in this browser.');
      const max=Math.min(1000000,Math.max(1000,Number(config.viewer?.maxRenderedPoints)||450000));
      const model=parsePLY(buffer,max);
      report(model,name,bytes);
    }catch(error){console.error(error);toast('Could not load model: '+error.message);}
    finally{loading=false;$('loadingState').hidden=true;}
  }
  async function loadFile(file){
    if(!file.name.toLowerCase().endsWith('.ply'))return toast('Select a .ply point-cloud file.');
    if(file.size>1.3e9)return toast('The file is too large for the in-browser preview. Export a downsampled PLY to visualize.');
    try{await loadBuffer(await file.arrayBuffer(),file.name,file.size);}
    catch(err){toast('File could not be read: '+err.message);}
  }
  // When deployed, the dashboard loads the final merged PLY automatically if it is bundled.
  async function loadBundled(){
    if(location.protocol==='file:')return;
    const modelPath=(config.modelPath||'data/final_merged_cloud.ply');
    try{
      const response=await fetch(modelPath,{cache:'no-store'});
      if(!response.ok)return;
      const buffer=await response.arrayBuffer();
      const basename=modelPath.split('/').pop()||'final_merged_cloud.ply';
      await loadBuffer(buffer,basename,buffer.byteLength);
    } catch(error){console.warn('No bundled point cloud available:',error);}
  }
  loadBundled();
})();
