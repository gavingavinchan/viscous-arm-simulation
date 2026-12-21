import * as T from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { gunzipSync, strFromU8 } from 'fflate';
const $ = (id) => document.getElementById(id),
  V = (...a) => new T.Vector3(...a),
  { PI, sin, cos, sqrt, abs, min, max, hypot, round, atan2 } = Math,
  D = PI / 180;
const decode = (s, C = Uint8Array) => {
  const a = atob(s),
    b = new Uint8Array(a.length);
  for (let i = 0; i < b.length; i++) b[i] = a.charCodeAt(i);
  return new C(b.buffer);
};
function start() {
  const data = JSON.parse(strFromU8(gunzipSync(decode('GEODATA'))));
  let B = 10,
    dz = -18,
    H,
    q,
    s,
    c,
    O,
    fr = 0,
    working = 101,
    id,
    f,
    k,
    dist,
    mode = 'Arms',
    margin,
    markInfo,
    aimDist,
    focus = -1;
  const rig = new T.Scene(),
    base = new T.Scene(),
    extras = new T.Scene(),
    walls = new T.Scene(),
    out = new T.OrthographicCamera(-800, 800, 600, -600, 5, 6000),
    cam = new T.PerspectiveCamera(50, 4 / 3, 1, 3000);
  function renderer(id) {
    let r = new T.WebGLRenderer({
      canvas: $(id),
      antialias: true,
      alpha: false,
      powerPreference: 'high-performance',
    });
    r.autoClear = false;
    return r;
  }
  const exterior = renderer('external'),
    live = renderer('live');
  out.up.set(0, 0, 1);
  cam.up.set(0, -1, 0);
  const control = new OrbitControls(out, $('external'));
  control.enablePan = false;
  control.minZoom = 0.65;
  control.maxZoom = 4;
  control.rotateSpeed = 0.72;
  control.maxPolarAngle = 1.73;
  const solid = (color, alpha = 1) =>
    new T.MeshBasicMaterial({
      color,
      side: T.DoubleSide,
      transparent: alpha < 1,
      opacity: alpha,
      depthWrite: alpha === 1,
    });
  function mesh(parent, geo, mat, loc) {
    const m = new T.Mesh(geo, mat);
    if (loc) m.position.copy(loc);
    parent.add(m);
    return m;
  }
  const box = (parent, whd, loc, mat) => mesh(parent, new T.BoxGeometry(...whd), mat, V(...loc));
  function group(parent) {
    const g = new T.Group();
    parent.add(g);
    return g;
  }
  const frame = group(base),
    instrument = group(extras),
    field = group(extras),
    jp = group(extras),
    water = group(extras),
    envelope = group(extras);
  function clear(g) {
    g.traverse((o) => {
      if (o.geometry) o.geometry.dispose();
    });
    g.clear();
  }
  function bar(g, a, b, r, mat) {
    const d = b.clone().sub(a);
    if (d.length() < 0.01) return;
    const o = mesh(g, new T.CylinderGeometry(r, r, d.length(), 10), mat, a.clone().lerp(b, 0.5));
    o.quaternion.setFromUnitVectors(V(0, 1, 0), d.normalize());
    return o;
  }
  function line(g, vs, r, m) {
    for (let i = 1; i < vs.length; i++) bar(g, vs[i - 1], vs[i], r, m);
  }
  function ball(g, p, r, m) {
    return mesh(g, new T.SphereGeometry(r, 28, 16), m, p);
  }
  const blue = solid(0x185bd0),
    blueSheet = solid(0x326afa, 0.115),
    steel = solid(0x416071),
    tint = solid(0x62b6cb, 0.045),
    rim = solid(0x5795a6, 0.63),
    waterline = solid(0x388e9f, 0.72),
    orange = solid(0xeb6511),
    slice = solid(0xff9624, 0.102),
    navy = solid(0x122938),
    axis = solid(0x007a73),
    cream = solid(0xffffff);
  function uniformMat(col, metal) {
    return new T.ShaderMaterial({
      side: T.DoubleSide,
      uniforms: { paint: { value: new T.Vector3(...col) }, metal: { value: metal } },
      vertexShader: `
attribute float ao; varying vec3 N; varying vec3 P; varying float A;
void main(){N=normalize(mat3(modelMatrix)*normal);P=(modelMatrix*vec4(position,1.)).xyz;A=ao;gl_Position=projectionMatrix*viewMatrix*vec4(P,1.);}`,
      fragmentShader: `
varying vec3 N;varying vec3 P;varying float A;uniform vec3 paint;uniform float metal;
float light(vec3 R,vec3 axis,float size){return smoothstep(size,1.,dot(R,normalize(axis)));}
void main(){
 vec3 n=normalize(N);if(!gl_FrontFacing)n=-n;
 vec3 viewdir=normalize(cameraPosition-P),r=reflect(-viewdir,n);
 float a=clamp(A,.0,1.);
 float edge=pow(max(0.,1.-abs(dot(n,viewdir))),3.);
 float key=dot(n,normalize(vec3(-.46,-.62,.92)));
 float fill=dot(n,normalize(vec3(.92,.41,.66)));
 float glint=light(r,vec3(-.7,-.72,1.),.67)+.62*light(r,vec3(.7,.45,.61),.75)+.52*light(r,vec3(-.25,.8,.17),.81);
 float l=.565+.28*max(0.,key)+.16*max(0.,fill)+.13*n.z;
 float refl=.615+.23*r.z+.128*sin(8.*r.z)+.23*smoothstep(.14,.21,r.z);
 glint+=.48*light(r,vec3(.2,-1.,.38),.9)+.35*light(r,vec3(-.38,.11,-1.),.85);
 glint+=.32*smoothstep(.9,.99,abs(dot(r,normalize(vec3(.87,-.46,.25)))));
 vec3 col=paint*mix(l,.39*l+.56*refl,metal)+vec3(.86,.94,1.)*(glint*(.105+.32*metal)+edge*.21);
 col*=.48+.51*sqrt(a);
 col+=vec3(.03,.065,.087)+.04*n.z;
 gl_FragColor=vec4(col,1.);}`,
    });
  }
  const metals = {
    'Satin aluminium': [[0.91, 0.964, 0.985], 0.68],
    'Teal anodized spacers': [[0.08, 0.49, 0.52], 0.45],
    'Anodized graphite': [[0.174, 0.222, 0.248], 0.42],
    'Machined steel': [[0.515, 0.573, 0.61], 0.85],
    'Optical glass': [[0.02, 0.05, 0.075], 0.6],
    'Gripper pads': [[0.09, 0.104, 0.112], 0.12],
  };
  const paints = {};
  for (const [name, [rgb, met]] of Object.entries(metals)) paints[name] = uniformMat(rgb, met);
  const jaws = [],
    groups = [{}, {}];
  for (const [link, name, p, n, idx] of data.shapes) {
    let xyz = Float32Array.from(decode(p, Int16Array), (x) => x / 64),
      na = decode(n, Int8Array),
      norm = new Int8Array(xyz.length),
      ao = new Float32Array(xyz.length / 3);
    for (let i = 0; i < ao.length; i++) {
      for (let j = 0; j < 3; j++) norm[i * 3 + j] = na[i * 4 + j];
      ao[i] = na[i * 4 + 3] / 127;
    }
    let geo = new T.BufferGeometry();
    geo.setAttribute('position', new T.BufferAttribute(xyz, 3));
    geo.setAttribute('normal', new T.BufferAttribute(norm, 3, true));
    geo.setAttribute('ao', new T.BufferAttribute(ao, 1));
    geo.setIndex(new T.BufferAttribute(decode(idx, Uint16Array), 1));
    for (let j = 0; j < 2; j++) {
      const parent = (groups[j][link] ??= group(rig));
      mesh(parent, geo, paints[name]);
      if (link.startsWith('gripper')) jaws.push([parent, xyz]);
    }
  }
  const volumes = {};
  for (const depth of [28, 10]) {
    let volume = (volumes[depth] = group(envelope));
    for (const [i, [verts, indices]] of (depth === 28 ? data.reach : data.lower).entries()) {
      let g = new T.BufferGeometry();
      g.setAttribute(
        'position',
        new T.BufferAttribute(
          Float32Array.from(decode(verts, Int16Array), (x) => x / 32),
          3,
        ),
      );
      g.setIndex(new T.BufferAttribute(decode(indices, Uint16Array), 1));
      let m = solid([0x1983f0, 0xef9121, 0x00946d][i], [0.125, 0.125, 0.26][i]);
      m.side = T.FrontSide;
      mesh(volume, g, m);
    }
  }
  function applyPose(fr) {
    bottom.uniforms.shadowMapTex.value = maps[B === 10 ? 'low' + fr : fr];
    for (let j = 0; j < 2; j++)
      for (let [link, g] of Object.entries(groups[j])) {
        g.matrixAutoUpdate = false;
        g.matrix.fromArray(data.poses[fr][j][link]);
        g.matrix.elements[14] += dz;
        g.matrixWorldNeedsUpdate = true;
      }
    rig.updateMatrixWorld(true);
  }
  const poseTitle = { 0: 'Resting · Low fold', 1: 'Grasp', 51: 'Lift +5 cm', 101: 'Lift +10 cm' };
  function otherPose() {
    return fr === 0 ? working : 0;
  }
  function pose() {
    if (fr) working = fr;
    applyPose(fr);
    for (const b of document.querySelectorAll('[data-p]'))
      b.setAttribute('aria-pressed', +b.dataset.p === fr);
    $('poseName').textContent = poseTitle[fr];
    $('otherName').textContent = poseTitle[otherPose()];
    $('alternate').textContent = fr ? 'with rest' : 'with ' + poseTitle[working].toLowerCase();
    $('markKey').hidden = fr === 0;
    $('aim').textContent = fr ? 'Aim at grasp' : 'Aim at tips';
    $('restNote').hidden = fr !== 0 && !$('compare').checked;
    $('paired').hidden = !$('compare').checked;
  }
  const maps = {};
  for (let [i, bytes] of Object.entries(data.shadows)) {
    let tex = new T.DataTexture(decode(bytes), 246, 214, T.RedFormat);
    tex.minFilter = tex.magFilter = T.LinearFilter;
    tex.needsUpdate = true;
    maps[i] = tex;
  }
  const bottom = new T.ShaderMaterial({
    uniforms: { shadowMapTex: { value: maps[fr] } },
    vertexShader: `varying vec2 xy;void main(){xy=position.xy;gl_Position=projectionMatrix*modelViewMatrix*vec4(position,1.);}`,
    fragmentShader: `
varying vec2 xy;uniform sampler2D shadowMapTex;void main(){
 vec2 a=abs(xy),u=abs(fract(xy/100.+.5)-.5)/max(fwidth(xy/100.),vec2(.00001));
 float grid=1.-smoothstep(.0,1.,min(u.x,u.y));
 float shadow=texture2D(shadowMapTex,xy/vec2(980.,850.)+.5).r;
 float mount=exp(-length(max(abs(vec2(a.x,xy.y)-vec2(230.,256.))-vec2(60.,156.),vec2(0.)))/19.);
 vec3 col=vec3(.804,.852,.872)-shadow*.39-mount*.22+grid*.10;
 gl_FragColor=vec4(col,1.);
}`,
    side: T.DoubleSide,
  });
  mesh(base, new T.PlaneGeometry(980, 850), bottom, V(0, 0, 10));
  box(base, [1000, 870, 10], [0, 0, 4.8], navy);
  const wallMat = solid(0xe0e8eb),
    satin = solid(0xa0b7c2),
    pole = solid(0x486471);
  function tank() {
    volumes[10].visible = B === 10;
    volumes[28].visible = B === 28;
    clear(water);
    clear(walls);
    clear(frame);
    clear(jp);
    for (let i of [-1, 1]) {
      let x = 230 * i;
      box(frame, [120, 313, B], [x, 256.5, 10 + B / 2], steel);
      box(frame, [80, 12, H - 10], [x, 419, (H + 10) / 2], pole);
      box(frame, [59, 2, H - 76], [x, 412, H / 2 + 24], satin);
      for (let y of [380])
        for (let dx of [-36, 36])
          mesh(frame, new T.CylinderGeometry(5, 5, 3, 18), navy, V(x + dx, y, 11 + B)).rotation.x = PI / 2;
      let P = V(x, 180, 11 + B);
      bar(jp, P, V(x, 180, H), 2, blue);
      ball(jp, P, 8, blue);
      bar(water, V(i * 496, -431, 0), V(i * 496, -431, H), 2.1, rim);
      bar(water, V(i * 496, 431, 0), V(i * 496, 431, H), 2.1, rim);
      box(walls, [10, 850, H], [495 * i, 0, H / 2], wallMat);
      box(walls, [1000, 10, H], [0, 430 * i, H / 2], wallMat);
    }
    for (let z of [10, H - 20, H]) {
      let x = z === H ? 496 : 490,
        y = z === H ? 431 : 425;
      line(
        water,
        [
          [-x, -y],
          [x, -y],
          [x, y],
          [-x, y],
          [-x, -y],
        ].map((a) => V(...a, z)),
        z === H ? 2.9 : 1.65,
        z === H - 20 ? waterline : rim,
      );
    }
    box(water, [979, 849, H - 30], [0, 0, (H - 10) / 2], tint);
    mesh(jp, new T.PlaneGeometry(460, H - 10 - B), blueSheet, V(0, 180, (H + 10 + B) / 2)).rotation.x =
      PI / 2;
    for (let z of [10 + B, H]) bar(jp, V(-230, 180, z), V(230, 180, z), 2, blue);
    bar(water, V(0, -425, H - 30), V(0, 425, H - 30), 3, navy);
    for (let y of [425, 180, -170, -425]) ball(water, V(0, y, H - 30), 6, blue);
  }
  function angle() {
    const elev = fr === 0 ? 170.718 : 92 + fr,
      dy = 425 - dist - (fr === 0 ? -76.411 : -170);
    return round((2 * atan2(dy, H - 30 - elev - dz)) / D) / 2;
  }
  function basis() {
    H = +$('height').value;
    dist = +$('pos').value;
    id = +$('optic').value;
    [f, k] = id ? [595.18954, -0.075833896] : [630.287252, -0.258707423];
    if ($('track').checked) $('pitch').value = angle();
    q = +$('pitch').value;
    c = cos(q * D);
    s = sin(q * D);
    O = V(0, 425 - dist, H - 30);
    cam.position.copy(O);
    cam.up.set(0, -c, s);
    cam.lookAt(O.clone().add(V(0, -s, -c)));
    cam.fov = (2 * atan2(240, f)) / D;
    cam.updateProjectionMatrix();
    cam.updateMatrixWorld();
  }
  function ray(u, v) {
    const w = sqrt(f * f - k * (u * u + v * v)),
      dir = V(-u, -s * w - c * v, s * v - c * w);
    let t = (H - 40) / -dir.z;
    if (dir.y < 0) t = min(t, (850 - dist) / -dir.y);
    else if (dir.y > 0) t = min(t, dist / dir.y);
    if (dir.x) t = min(t, 490 / abs(dir.x));
    return O.clone().addScaledVector(dir, t);
  }
  function frustum() {
    clear(field);
    clear(instrument);
    let axisDir = V(0, -s, -c),
      quaternion = new T.Quaternion().setFromUnitVectors(V(0, 0, -1), axisDir);
    let body = box(instrument, [48, 34, 22], O.clone().addScaledVector(axisDir, -13).toArray(), navy);
    body.quaternion.copy(quaternion);
    bar(
      instrument,
      O.clone().addScaledVector(axisDir, -2),
      O.clone().addScaledVector(axisDir, 6),
      15,
      orange,
    );
    ball(instrument, O, 13, orange);
    bar(instrument, O.clone().addScaledVector(axisDir, 4), O.clone().addScaledVector(axisDir, 15), 9, navy);
    let boundary = [],
      vertices = [],
      pts = [
        [-320, -240],
        [320, -240],
        [320, 240],
        [-320, 240],
        [-320, -240],
      ];
    for (let j = 0; j < 4; j++) {
      let [u, v] = pts[j],
        [U, W] = pts[j + 1];
      let start = ray(u, v);
      bar(field, O, start, 1.9, orange);
      for (let i = 0; i < 64; i++) {
        let a = ray(u + ((U - u) * i) / 64, v + ((W - v) * i) / 64),
          b = ray(u + ((U - u) * (i + 1)) / 64, v + ((W - v) * (i + 1)) / 64);
        vertices.push(...O.toArray(), ...a.toArray(), ...b.toArray());
        boundary.push(a);
      }
    }
    let g = new T.BufferGeometry();
    g.setAttribute('position', new T.Float32BufferAttribute(vertices, 3));
    mesh(field, g, slice);
    boundary.push(boundary[0]);
    let path = [];
    for (let i = 0; i < boundary.length; i++) {
      let a = boundary[i];
      if (!path.length || a.distanceTo(path.at(-1)) > 0.04) path.push(a);
    }
    if (path.length > 2)
      mesh(
        field,
        new T.TubeGeometry(new T.CatmullRomCurve3(path, false, 'centripetal'), 240, 2.6, 6),
        orange,
      );
    let end = ray(0, 0);
    for (let i = 0; i < 22; i++)
      bar(field, O.clone().lerp(end, i / 22), O.clone().lerp(end, (i + 0.55) / 22), 1.8, axis);
    ball(field, end, 7, axis);
    jp.visible = $('plane').checked;
    field.visible = $('cone').checked;
    envelope.visible = $('reach').checked;
  }
  const buffer = new T.WebGLRenderTarget(1280, 960, { samples: 2 }),
    quad = new T.Scene(),
    screenCam = new T.OrthographicCamera(-1, 1, 1, -1, 0, 1);
  const warp = new T.ShaderMaterial({
    uniforms: { img: { value: buffer.texture }, kf: { value: 0 } },
    vertexShader: `
varying vec2 v;void main(){v=uv;gl_Position=vec4(position.xy,0.,1.);}`,
    fragmentShader: `
uniform sampler2D img;uniform float kf;varying vec2 v;
void main(){vec2 d=v-.5;vec2 b=d*vec2(640.,480.);vec2 uv=.5+d*inversesqrt(1.-kf*dot(b,b));vec3 col=texture2D(img,uv).rgb;gl_FragColor=vec4(col,1.);
}`,
    depthTest: false,
    depthWrite: false,
  });
  mesh(quad, new T.PlaneGeometry(2, 2), warp);
  const viewInfo = {
    Base: [1, -0.32, 0.21],
    Arms: [0.94, -0.9, 0.6],
    Iso: [1, -1, 1],
    Top: [0, -0.000001, 1],
    Side: [1, 0, 0.000001],
    Front: [0, -1, 0.000001],
  };
  function view(name) {
    mode = name;
    $('section').hidden = name !== 'Base';
    if (name === 'Base') control.target.set(230, 248, 85);
    else control.target.set(0, name === 'Arms' ? 95 : 0, name === 'Arms' ? 174 : H / 2);
    out.position.copy(
      V(...viewInfo[name])
        .normalize()
        .multiplyScalar(2600)
        .add(control.target),
    );
    out.zoom = { Base: 3.85, Arms: 1.79, Iso: 0.876, Side: 1.52, Top: 1.24, Front: 1.4 }[name];
    out.updateProjectionMatrix();
    control.update();
    document
      .querySelectorAll('[data-view]')
      .forEach((b) => b.setAttribute('aria-pressed', b.dataset.view === mode));
  }
  function measure(fr, secondary = false) {
    let ctx = $('marks').getContext('2d');
    if (!secondary) {
      ctx.setTransform(2, 0, 0, 2, 0, 0);
      ctx.clearRect(0, 0, 640, 480);
    }
    let blocked = 0,
      outside = 0,
      allOff = true;
    margin = 240;
    for (const [parent, xyz] of jaws) {
      const m = parent.matrixWorld.elements;
      for (let i = 0; i < xyz.length; i += 3) {
        let x = xyz[i],
          y = xyz[i + 1],
          z = xyz[i + 2],
          u = -(m[0] * x + m[4] * y + m[8] * z + m[12]),
          b = O.y - (m[1] * x + m[5] * y + m[9] * z + m[13]),
          a = O.z - (m[2] * x + m[6] * y + m[10] * z + m[14]),
          v = b * c - a * s,
          w = b * s + a * c;
        let r2 = w * w + k * (u * u + v * v);
        if (w <= 0 || r2 <= 0) {
          margin = -Infinity;
          break;
        }
        let scale = f / sqrt(r2);
        if (abs(u) * scale <= 320 && abs(v) * scale <= 240) allOff = false;
        margin = min(margin, 320 - abs(u) * scale, 240 - abs(v) * scale);
      }
    }
    if (fr !== 0)
      for (let j = 0; j < 2; j++) {
        let b = O.y + 170,
          a = O.z - (92 + fr + dz),
          v = b * c - a * s,
          w = b * s + a * c,
          r = f / sqrt(w * w + k * (89 * 89 + v * v)),
          x = 320 + (j ? -89 : 89) * r,
          y = 240 - v * r;
        if (!(x >= 0 && x < 640 && y >= 0 && y < 480 && w > 0)) {
          outside++;
          continue;
        }
        let ok = data.vis[[fr, H - dz, j].join('-')][dist] === '1';
        if (!ok) blocked++;
        if (secondary || !$('show').checked) continue;
        ctx.beginPath();
        if (ok) ctx.arc(x, y, 9, 0, 2 * PI);
        else {
          ctx.moveTo(x - 8, y - 8);
          ctx.lineTo(x + 8, y + 8);
          ctx.moveTo(x - 8, y + 8);
          ctx.lineTo(x + 8, y - 8);
        }
        ctx.lineWidth = 7;
        ctx.strokeStyle = '#fff';
        ctx.stroke();
        ctx.lineWidth = 4;
        ctx.strokeStyle = ok ? '#008268' : '#c82541';
        ctx.stroke();
      }
    let msg =
      fr === 0
        ? 'Closed jaws'
        : outside
          ? 'Grasp centers outside frame'
          : blocked
            ? 'Grasp centers blocked'
            : 'Both grasp centers clear';
    let report =
      msg +
      ' · ' +
      (allOff
        ? 'Jaws outside frame'
        : margin >= 0
          ? margin.toFixed(1) + ' px spare'
          : Number.isFinite(margin)
            ? (-margin).toFixed(1) + ' px cropped'
            : 'Jaws outside frame');
    if (secondary) {
      $('otherResult').textContent = report;
      return;
    }
    $('result').textContent = report;
    $('posVal').textContent = (dist / 10).toFixed(1) + ' cm';
    $('pitchVal').textContent = (q > 0 ? '+' : '') + q + '°';
    $('pos').setAttribute('aria-valuetext', $('posVal').textContent + ' from back wall');
    $('pitch').setAttribute('aria-valuetext', q + ' degrees from down');
    $('where').textContent =
      dist === 245
        ? 'On the J1 plane'
        : (abs(dist - 245) / 10).toFixed(1) + ' cm ' + (dist > 245 ? 'ahead of' : 'behind') + ' J1';
    $('angle').textContent = !q
      ? 'Straight down'
      : abs(q) + '° ' + (q > 0 ? 'forward' : 'backward') + ' from vertical';
    $('plateInfo').innerHTML =
      'Support <b>' +
      B +
      ' mm</b> + arm flange <b>6 mm</b> = <b>' +
      (B + 6) +
      ' mm</b> to motor · Jaw clearance above floor <b>' +
      ((fr === 0 ? 134.43 : 62.17 + fr - 1) + B - 10).toFixed(1) +
      ' mm</b>';
    $('support').style.height = B * 2 + 'px';
    $('support').textContent = B + ' mm support';
    $('read').innerHTML =
      'Lens <b>' +
      (H - 40) / 10 +
      ' cm</b> above the floor · <b>1 cm</b> underwater · <b>46 cm</b> J1 spacing' +
      (dist < 20 || dist > 830 ? ' · Check housing clearance' : '');
  }
  function drawTank() {
    exterior.setClearColor(0xe9eef2);
    exterior.clear();
    exterior.render(base, out);
    exterior.render(rig, out);
    exterior.render(extras, out);
  }
  function drawFeed() {
    live.setRenderTarget(buffer);
    live.setClearColor(0xd0dfe3);
    live.clear();
    live.render(base, cam);
    live.render(walls, cam);
    live.render(rig, cam);
    live.setRenderTarget(null);
    live.clear();
    warp.uniforms.kf.value = k / (f * f);
    live.render(quad, screenCam);
  }
  function copyView(src, id) {
    const dst = $(id),
      canvas = src.domElement;
    if (dst.width !== canvas.width || dst.height !== canvas.height) {
      dst.width = canvas.width;
      dst.height = canvas.height;
    }
    dst.getContext('2d', { alpha: false }).drawImage(canvas, 0, 0);
  }
  function compare(feed) {
    if (!$('compare').checked) return;
    const other = otherPose();
    applyPose(other);
    drawTank();
    copyView(exterior, 'tank2');
    if (feed) {
      measure(other, true);
      drawFeed();
      copyView(live, 'feed2');
    }
    applyPose(fr);
  }
  function orbit() {
    compare(false);
    drawTank();
  }
  function full() {
    basis();
    frustum();
    compare(true);
    measure(fr);
    drawTank();
    drawFeed();
  }
  function size() {
    for (let r of [exterior, live]) {
      let w = Math.ceil((r.domElement.parentNode.clientWidth * min(devicePixelRatio, 2)) / 4) * 4;
      w = min(1800, max(720, w));
      r.setSize(w, w * 0.75, false);
    }
  }
  let token = 0;
  function later() {
    if (!token)
      token = requestAnimationFrame(() => {
        token = 0;
        full();
      });
  }
  function reset(track = false) {
    basis();
    if (track) $('pitch').value = angle();
    full();
  }
  $('track').onchange = () => reset($('track').checked);
  $('pitch').oninput = () => {
    $('track').checked = false;
    later();
  };
  $('pos').oninput = later;
  $('plate').onchange = () => {
    B = +$('plate').value;
    dz = B - 28;
    tank();
    pose();
    reset($('track').checked);
  };
  $('height').onchange = () => {
    basis();
    tank();
    view(mode);
    reset($('track').checked);
  };
  for (const id of ['plane', 'reach', 'cone', 'show', 'optic']) $(id).onchange = full;
  $('compare').onchange = () => {
    pose();
    full();
  };
  $('park').onclick = () => {
    fr = 0;
    pose();
    $('pos').value = 50;
    reset(true);
  };
  function setPose(p) {
    fr = p;
    pose();
    reset($('track').checked);
  }
  for (let b of document.querySelectorAll('[data-p]')) b.onclick = () => setPose(+b.dataset.p);
  for (let b of document.querySelectorAll('[data-view]'))
    b.onclick = () => {
      view(b.dataset.view);
      orbit();
    };
  for (let b of document.querySelectorAll('[data-big]'))
    b.onclick = () => {
      let n = +b.dataset.big;
      focus = focus === n ? -1 : n;
      $('panels').className = 'panels' + (focus === -1 ? '' : ' focus' + focus);
      document
        .querySelectorAll('[data-big]')
        .forEach((btn) => (btn.textContent = +btn.dataset.big === focus ? 'Restore' : 'Enlarge'));
      size();
      full();
    };
  $('aim').onclick = () => reset(true);
  $('j1').onclick = () => {
    $('pos').value = 245;
    reset(true);
  };
  $('tips').onclick = () => {
    $('pos').value = fr === 0 ? 501 : 595;
    reset(true);
  };
  $('clear').onclick = () => {
    if (fr === 0) {
      fr = working;
      pose();
    }
    let p = 0;
    for (let t of [1, 51, 101])
      for (let j of [0, 1]) p = max(p, 1 + data.vis[[t, H - dz, j].join('-')].lastIndexOf('0'));
    $('pos').value = p + (H === 550 && B === 28 && id === 0 ? 2 : 20);
    reset(true);
  };
  $('status').hidden = true;
  basis();
  pose();
  tank();
  view('Arms');
  size();
  full();
  control.addEventListener('change', orbit);
  control.addEventListener('start', () =>
    document.querySelectorAll('[data-view]').forEach((b) => b.setAttribute('aria-pressed', 'false')),
  );
  window.addEventListener('resize', () => {
    size();
    later();
  });
  //TEST
}
try {
  start();
} catch (e) {
  $('status').hidden = true;
  $('error').hidden = false;
  $('error').textContent = 'The 3D viewer needs WebGL 2. ' + e.message;
  console.error(e.stack);
}
