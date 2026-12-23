'use strict';
(() => {
  const $ = id => document.getElementById(id);
  const clip = JSON.parse($('clip').textContent);
  $('clip').remove();
  const frames = clip.frames, n = frames.length;
  const orange = '#ffb466', mint = '#64e0c5';
  const hasOld = f => f.points.length > 0, hasAI = f => f.ai.length > 0;
  const differs = f => hasOld(f) !== hasAI(f);
  const pad = (n, len = 2) => String(n).padStart(len, '0');
  const time = sec => {
    const t = Math.round(sec * 100);
    return pad(Math.floor(t / 6000)) + ':' + pad(Math.floor(t / 100) % 60) + '.' + pad(t % 100);
  };
  const pressed = (id, value) => $(id).setAttribute('aria-pressed', String(value));
  const oldCount = frames.filter(hasOld).length, newCount = frames.filter(hasAI).length;
  const differences = frames.filter(differs).length;
  const oldOnly = frames.filter(f => hasOld(f) && !hasAI(f)).length;
  function latency(side) {
    const times = frames.map(f => f.ms[side]).sort((a,b) => a - b);
    const p = rank => times[Math.ceil(rank * n) - 1].toFixed(2);
    return 'P50 ' + p(.5) + ' · P95 ' + p(.95) + ' ms';
  }
  $('source').textContent = clip.demo ? '合成演示  /  ' + clip.title : clip.title;
  $('model').textContent = clip.model;
  $('model').title = clip.model;
  const light = clip.red ? '红灯' : '蓝灯';
  $('meta').textContent = [clip.width + ' × ' + clip.height, Number(clip.fps.toFixed(2)) + ' FPS',
    n + ' 帧', (clip.builtin ? '' : '经典算法 · ') + light, '源帧 ' + clip.start + '–' +
    (clip.start + n - 1)].join('  ·  ');
  $('oldCount').textContent = oldCount;
  $('newCount').textContent = newCount;
  $('diffCount').textContent = differences;
  $('details').textContent = '仅经典 ' + oldOnly + ' · 仅 AI ' + (differences - oldOnly);
  $('oldP').textContent = latency(0);
  $('newP').textContent = latency(1);
  $('count').textContent = '共 ' + n + ' 帧';
  $('duration').textContent = '/ ' + time(n/clip.fps);
  $('note').textContent = 'OpenCV ' + clip.opencv + '  ·  ' +
    (clip.demo ? '程序生成的模拟场景。' : '本地录像片段。') +
    (clip.builtin ? 'PanelNet 仅用合成数据训练，分数为模型置信度，实拍表现需要另行验证。' :
      '自备模型 ' + clip.model + '，输入边长 ' + clip.yolo.size + '，类别 ' +
      (clip.yolo.classId < 0 ? '全部' : clip.yolo.classId) + '，阈值 ' + Number(clip.yolo.confidence.toFixed(4)) +
      '。颜色选项只用于左侧。') +
    (clip.truncated ? ' 后续片段可用 --start ' + (clip.start + n) + ' 生成。' : '');
  $('jump').disabled = !differences;
  $('play').disabled = n < 2;
  $('seek').max = Math.max(1,n-1);
  $('seek').disabled = n < 2;
  function rail(id, present, color) {
    const c = $(id);
    c.width = n * 8; c.height = 12;
    const ctx = c.getContext('2d');
    frames.forEach((f,i) => {
      ctx.fillStyle = present(f) ? color : '#323942';
      ctx.fillRect(i*8,0,n<190 ? 7 : 8,12);
    });
  }
  rail('oldTrack', hasOld, orange);
  rail('newTrack', hasAI, mint);

  // One image per index. Never paint one side before the other has its results.
  const cache = new Map();
  function photo(i) {
    if (cache.has(i)) return cache.get(i);
    const p = new Promise((resolve,reject) => {
      const im = new Image();
      im.onload = () => resolve(im);
      im.onerror = () => reject(new Error('无法解码第 ' + (clip.start + i) + ' 帧'));
      im.src = 'data:image/jpeg;base64,' + frames[i].jpg;
    });
    cache.set(i,p);
    if (cache.size > 14) cache.delete(cache.keys().next().value);
    return p;
  }
  let shown = -1, requested = 0, currentImage = null;
  let combined = false, roi = false, loop = true, playing = false;
  let anchor = 0, anchorTime = 0, raf;
  function paint(canvas, img, f, old, ai) {
    if (canvas.width !== img.width || canvas.height !== img.height) {
      canvas.width = img.width;
      canvas.height = img.height;
    }
    const ctx = canvas.getContext('2d');
    ctx.drawImage(img, 0, 0);
    ctx.save();
    ctx.scale(canvas.width / clip.width, canvas.height / clip.height);
    const u = clip.width / 640;
    ctx.lineJoin = 'round';
    if (old && roi) {
      ctx.strokeStyle = '#ffce9acc';
      ctx.setLineDash([6*u,4*u]);
      ctx.lineWidth = 1.6*u;
      ctx.strokeRect(...f.roi);
      ctx.setLineDash([]);
    }
    if (old && hasOld(f)) {
      ctx.strokeStyle = orange; ctx.fillStyle = orange; ctx.lineWidth = 2*u;
      ctx.beginPath();
      f.points.forEach(([x,y],i) => i ? ctx.lineTo(x,y) : ctx.moveTo(x,y));
      ctx.closePath(); ctx.stroke();
      for (const [x,y] of f.points) {
        ctx.beginPath(); ctx.arc(x,y,3.5*u,0,Math.PI*2); ctx.fill();
      }
    }
    if (ai) for (const [x,y,w,h,score] of f.ai) {
      ctx.strokeStyle = mint; ctx.fillStyle = '#64e0c512';
      ctx.lineWidth = 2*u;
      ctx.fillRect(x,y,w,h); ctx.strokeRect(x,y,w,h);
      const label = score >= .9995 ? '>99.9%' : (score*100).toFixed(1) + '%';
      ctx.font = 'bold ' + (13*u) + 'px monospace';
      const labelWidth = ctx.measureText(label).width + 12*u;
      const left = Math.max(0,Math.min(x-u, clip.width-labelWidth));
      const top = y >= 22*u ? y-21*u : y;
      ctx.fillStyle = mint; ctx.fillRect(left,top,labelWidth,21*u);
      ctx.fillStyle = '#102523'; ctx.fillText(label,left+6*u,top+15*u);
    }
    ctx.restore();
  }
  const chapters = [...$('chapters').querySelectorAll('button')];
  const showChapters = clip.demo && clip.start === 0 && n === 144;
  if (showChapters) {
    $('chapters').hidden = false;
    chapters.forEach((button, i) => {
      // Open representative frames while keeping one source timeline.
      button.onclick = () => seek([0,75,118][i]);
    });
  }
  function redraw() {
    if (shown < 0) return;
    const f = frames[shown];
    paint($('left'), currentImage, f, true, combined);
    if (!combined) paint($('right'), currentImage, f, false, true);
    $('oldTime').textContent = f.ms[0].toFixed(2) + ' ms';
    $('newTime').textContent = f.ms[1].toFixed(2) + ' ms';
    $('oldState').textContent = hasOld(f) ? '已检出' : '未检出';
    $('newState').textContent = hasAI(f) ? '已检出 · ' + f.ai.length : '未检出';
    $('oldState').classList.toggle('off', !hasOld(f));
    $('newState').classList.toggle('off', !hasAI(f));
    $('at').textContent = time(shown/clip.fps);
    $('frame').textContent = 'F ' + pad(clip.start + shown,4);
    $('seek').value = shown;
    $('seek').setAttribute('aria-valuetext', '源帧 ' + (clip.start + shown));
    $('marker').style.left = (100 * (shown + .5) / n) + '%';
    $('prev').disabled = shown === 0;
    $('next').disabled = shown === n - 1;
    if (showChapters) chapters.forEach((button,i) =>
      button.setAttribute('aria-current', String(Math.floor(shown/48) === i)));
    $('screens').dataset.index = shown;
  }
  function show(index) {
    requested = Math.max(0, Math.min(n-1, index));
    const id = requested;
    photo(id).then(im => {
      if (id !== requested) return;
      currentImage = im;
      shown = id;
      redraw();
      for (let i=1; i<=4 && i<n; i++) photo((id+i)%n).catch(()=>{});
    }).catch(error => {
      pause();
      $('error').hidden = false;
      $('error').textContent = error.message;
    });
  }
  function pause() {
    playing = false;
    cancelAnimationFrame(raf);
    $('play').querySelector('use').setAttribute('href','#playIcon');
    $('play').setAttribute('aria-label','播放');
  }
  function tick(now) {
    if (!playing) return;
    const next = anchor + Math.floor(Math.max(0, now-anchorTime) * clip.fps * Number($('speed').value)/1000);
    if (next >= n && !loop) { pause(); show(n-1); return; }
    if (next % n !== requested && shown === requested) show(next % n);
    raf = requestAnimationFrame(tick);
  }
  function resetTime() { anchor = requested; anchorTime = performance.now(); }
  function toggle() {
    if (n < 2) return;
    if (playing) { pause(); return; }
    if (requested === n-1) show(0);
    playing = true;
    resetTime();
    $('play').querySelector('use').setAttribute('href','#pauseIcon');
    $('play').setAttribute('aria-label','暂停');
    raf = requestAnimationFrame(tick);
  }
  function seek(index) { pause(); show(index); }
  function jump() {
    for (let k=1; k<=n; k++) {
      const i = (requested+k) % n;
      if (differs(frames[i])) { seek(i); break; }
    }
  }
  function switchMode(value) {
    combined = value;
    $('screens').classList.toggle('combined',combined);
    pressed('split',!combined); pressed('stack',combined);
    redraw();
  }
  $('split').onclick = () => switchMode(false);
  $('stack').onclick = () => switchMode(true);
  $('roi').onclick = () => { roi = !roi; pressed('roi',roi); redraw(); };
  $('loop').onclick = () => { loop = !loop; pressed('loop',loop); };
  $('prev').onclick = () => seek(requested - 1);
  $('next').onclick = () => seek(requested + 1);
  $('play').onclick = $('left').onclick = $('right').onclick = toggle;
  $('jump').onclick = jump;
  $('speed').onchange = resetTime;
  $('seek').oninput = () => seek(Number($('seek').value));
  document.addEventListener('visibilitychange', () => { if (document.hidden) pause(); });
  document.addEventListener('keydown', e => {
    if ($('modal').open || e.target.tagName === 'SELECT' || e.ctrlKey || e.metaKey || e.altKey) return;
    switch (e.key.toLowerCase()) {
      case ' ': if (e.target.tagName === 'BUTTON') return; toggle(); break;
      case 'arrowleft': seek(requested-1); break;
      case 'arrowright': seek(requested+1); break;
      case 'r': $('roi').click(); break;
      case 'd': jump(); break;
      case 'v': switchMode(!combined); break;
      default: return;
    }
    e.preventDefault();
  });

  function dialog(exporting) {
    pause();
    $('heading').textContent = exporting ? '导出回放数据' : '查看与操作';
    $('exportPanel').hidden = !exporting;
    $('helpPanel').hidden = exporting;
    $('modal').showModal();
  }
  $('help').onclick = () => dialog(false);
  $('export').onclick = () => dialog(true);
  $('close').onclick = () => $('modal').close();
  function download(blob, name) {
    const a = document.createElement('a');
    a.href = URL.createObjectURL(blob);
    a.download = 'roboBase-' + name;
    a.click();
    setTimeout(() => URL.revokeObjectURL(a.href),2000);
    $('modal').close();
  }
  $('jsonSave').onclick = () => {
    const data = {...clip, frames:frames.map(({jpg,...f},i)=>({...f,index:clip.start+i}))};
    download(new Blob([JSON.stringify(data)], {type:'application/json'}),'results.json');
  };
  $('csvSave').onclick = () => {
    const lines = ['frame,clip_seconds,legacy_present,ai_count,legacy_ms,ai_ms,one_sided'];
    frames.forEach((f,i) => lines.push([clip.start+i,(i/clip.fps).toFixed(6),+hasOld(f),
      f.ai.length,...f.ms,+differs(f)].join(',')));
    download(new Blob([lines.join('\r\n')],{type:'text/csv'}),'frames.csv');
  };
  $('pictureSave').onclick = () => {
    if (!currentImage) return;
    const frameNumber = clip.start + shown;
    const c = document.createElement('canvas'), part = document.createElement('canvas');
    const w = currentImage.width;
    c.width = w*2+4; c.height = currentImage.height+46;
    const ctx = c.getContext('2d');
    ctx.fillStyle = '#10141a'; ctx.fillRect(0,0,c.width,c.height);
    ctx.font = 'bold 16px monospace';
    for (let k=0;k<2;k++) {
      const left = k*(w+4);
      paint(part,currentImage,frames[shown],k===0,k===1);
      ctx.drawImage(part,left,46);
      ctx.fillStyle = k ? mint : orange;
      const label = k ? 'AI / ' + clip.model : '2020 / OpenCV';
      const count = k ? frames[shown].ai.length : Number(hasOld(frames[shown]));
      const tag = count ? 'DETECTED' : 'NO DETECTION';
      ctx.fillText(label + '   #'+pad(frameNumber,4)+(clip.demo?'   SYNTHETIC':''),left+15,29,Math.max(1,w-(w >= 360 ? 170 : 28)));
      if (w >= 360) {
        if (!count) ctx.fillStyle = '#929caa';
        ctx.fillText(tag, left+w-ctx.measureText(tag).width-16,29);
      }
    }
    c.toBlob(blob => { if (blob) download(blob,'frame-'+frameNumber+'.png'); });
  };
  show(0);
})();
