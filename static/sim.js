// A schematic side view, not a physics simulation or a reachability estimate.
function robot(pose, dual) {
  if (!pose) return '';
  const [x,y,z,,pitch,,grip] = pose;
  const tx = 457 + (x-250)*1.25 - y*.60, ty = 258 - (z-220)*1.1 + y*.34;
  const a = (60-pitch)*Math.PI/180 + .34;
  const wx = tx-115*Math.cos(a), wy=ty-115*Math.sin(a);
  // Two planar links meet at a movable elbow.
  const bx=201, by=286, dx=wx-bx, dy=wy-by;
  const d = Math.hypot(dx,dy) || .001, k=(d*d+148**2-143**2)/(2*d);
  const h=Math.sqrt(Math.max(0,148**2-k*k));
  const ex=bx+(dx*k+dy*h)/d, ey=by+(dy*k-dx*h)/d;
  function link(x1,y1,x2,y2,w) {
    const len = Math.hypot(x1-x2,y1-y2);
    return `<g transform="translate(${x1} ${y1}) rotate(${Math.atan2(y2-y1,x2-x1)*180/Math.PI})">
      <rect x="0" y="${-w/2+4}" width="${len}" height="${w}" rx="15" fill="#0e1d29"/>
      <rect x="0" y="${-w/2}" width="${len}" height="${w}" rx="15" fill="url(#steel)"/>
      <rect x="30" y="-6" width="${Math.max(0,len-60)}" height="12" rx="6" fill="#556b78"/>
      <path d="M36 0H${len-36}" stroke="#293c48" stroke-width="5" stroke-linecap="round"/>
      <rect x="${len-32}" y="${-w/2}" width="6" height="${w}" fill="#008c82"/>
      </g>`;
  }
  function joint(px,py,r) {
    return `<g transform="translate(${px},${py})">
      <circle cx="6" cy="5" r="${r+2}" fill="#304353"/>
      <circle r="${r}" fill="url(#edge)" stroke="#a7bdc7"/>
      <circle r="${r*.8}" fill="#233643" stroke="#0c1b25" stroke-width="2"/>
      <circle r="${r*.59}" fill="#364c59" stroke="#50d4bb" stroke-width="2"/>
      <circle r="${r*.38}" fill="url(#edge)"/>
      ${[0,90,180,270].map(t=>`<circle transform="rotate(${t})" cx="${r*.7}" r="1.5" fill="#78909e"/>`).join("")}
      </g>`;
  }
  const gap=grip*.42;
  return `
    <ellipse cx="255" cy="358" rx="170" ry="52" fill="url(#shade)"/>
    <path d="M129 350v15q75 32 146 0v-15" fill="#334d5b"/>
    <ellipse cx="202" cy="350" rx="73" ry="22" fill="#56707d" stroke="#8ca7b1"/>
    <path d="M150 345v-20q52-23 104 0v20q-52 25-104 0" fill="#152936"/>
    <path d="M150 337q52 25 104 0" fill="none" stroke="#46cdb6" stroke-width="4"/>
    <path d="M153 324l12-38h74l12 38q-49 23-98 0" fill="url(#edge)"/>
    ${link(bx,by,ex,ey,52)}${joint(bx,by,35)}
    ${link(ex,ey,wx,wy,43)}${joint(ex,ey,31)}
    <g transform="translate(${wx},${wy}) rotate(${a*180/Math.PI})">
      <rect x="4" y="-19" width="47" height="38" rx="4" fill="url(#steel)"/>
      <rect x="27" y="-21" width="8" height="42" rx="2" fill="#344c5b"/>
      <rect x="40" y="-23" width="6" height="46" fill="#128b80"/>
      <rect x="48" y="-37" width="23" height="74" rx="5" fill="url(#edge)"/>
      <rect x="63" y="-32" width="11" height="64" rx="4" fill="#172a36"/>
      ${[-1,1].map(s=>`<g transform="scale(1 ${s}) translate(0 ${gap/2})">
        <path d="M66 0h16l8 6h31v9H87l-8-5H66Z" fill="#2d4451" stroke="#a1bac4" stroke-width="1.5"/>
        <rect x="101" y="0" width="20" height="8" rx="1" fill="#b7cbd1"/>
      </g>`).join("")}
    </g>${joint(wx,wy,24)}
    <path d="M${tx} ${ty+12} V${347+y*.34}" stroke="#5cdbca" opacity=".55" stroke-dasharray="4 5"/>
    <ellipse cx="${tx}" cy="${347+y*.34}" rx="17" ry="7" fill="#4bf5ce20" stroke="#3dc7ae"/>
    <circle cx="${tx}" cy="${ty}" r="12" fill="none" stroke="#66ead3" stroke-dasharray="3 3"/>
    <circle cx="${tx}" cy="${ty}" r="3" fill="#7efce7"/>
    ${dual?'':`    <path d="M${tx+9} ${ty-10}l26-34h38" stroke="#76d8c8" fill="none"/>
    <text x="${tx+39}" y="${ty-51}" font-family="monospace" font-size="14" fill="#a7ede2">TCP</text>
`}`;
}

function labeledArm(id,pose,active){
  const center=id==='a'?104:536;
  const color=id==='a'?'#4ce2be':'#81b8ff';
  const label=id.toUpperCase()+' 臂'+(active?' · 执行中':'');
  return `<g data-model="${id}">
    <g transform="translate(${id==='a'?-26:666} 64) scale(${id==='a'?0.64:-0.64} 0.64)" opacity="1">
      ${robot(pose,true)}
    </g>
    <g transform="translate(${center} 340)">
      <rect x="-56" y="-16" rx="16" width="112" height="32" fill="#10232d" stroke="${color}"/>
      <text y="5" fill="${color}" font-size="14" font-weight="600" text-anchor="middle">${label}</text>
    </g>
  </g>`;
}

export function draw(el, poses, moving) {
  const dual = Object.keys(poses).length===2;
  const grid = Array.from({length: 31}, (_,i) => {
    const u = (i-15)*48;
    return `<path d="M${u} -700v1400M-700 ${u}h1400"/>`;
  }).join("");
  el.innerHTML = `<svg viewBox="0 0 640 450" xmlns="http://www.w3.org/2000/svg">
    <defs>
      <linearGradient id="steel" x1="0" y1="0" x2="0" y2="1">
        <stop stop-color="#8ba3b0"/><stop offset=".15" stop-color="#f9fdff"/><stop offset=".48" stop-color="#d2dee5"/>
        <stop offset=".83" stop-color="#8ca4b2"/><stop offset="1" stop-color="#526977"/>
      </linearGradient>
      <linearGradient id="edge" x2=".8" y2="1"><stop stop-color="#fff"/><stop offset="1" stop-color="#728d9c"/></linearGradient>
      <radialGradient id="glow"><stop stop-color="#274957"/><stop offset="1" stop-color="#11232e"/></radialGradient>
      <radialGradient id="shade"><stop stop-color="#06121d" stop-opacity=".9"/><stop offset="1" stop-color="#081b26" stop-opacity="0"/></radialGradient>
      <linearGradient id="fade" x2="0" y2="1"><stop offset=".14" stop-color="black"/><stop offset=".77" stop-color="white"/></linearGradient>
      <mask id="floor"><rect x="-120" width="900" height="450" fill="url(#fade)"/></mask>
    </defs>
    <ellipse cx="310" cy="207" rx="415" ry="300" fill="url(#glow)"/>
    <g mask="url(#floor)"><g transform="matrix(.87 .40 -.87 .40 320 334)" stroke="#65909c" opacity=".38" stroke-width=".8">${grid}</g></g>
    ${dual ? labeledArm('a',poses.a,moving==='a')+labeledArm('b',poses.b,moving==='b') : robot(Object.values(poses)[0],false)}
    <g transform="translate(${dual?320:66} 344)" stroke-width="2" font-size="14" font-family="monospace">
      <path d="M0 0l32 14" stroke="#fd977d"/><text x="37" y="21" fill="#fd977d">X</text>
      <path d="M0 0l-32 14" stroke="#5fdbb9"/><text x="-44" y="21" fill="#5fdbb9">Y</text>
      <path d="M0 0v-34" stroke="#80c8ff"/><text x="-4" y="-40" fill="#80c8ff">Z</text>
      <circle r="3" fill="white"/>
    </g>
  </svg>`;
}
