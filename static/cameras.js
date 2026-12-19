// One in-flight request per device. Only decoded, recent frames qualify for control.
class Feed {
  constructor(name, label, token, zoom) {
    this.name = name;
    this.token = token;
    this.stamp = 0;
    this.freshAt = 0;
    this.tile = document.createElement('button');
    this.tile.className = 'camera';
    this.tile.dataset.camera = name;
    this.tile.type = 'button';
    this.tile.title = '点击放大或还原';
    this.tile.setAttribute('aria-label', label + '画面');
    this.tile.setAttribute('aria-pressed','false');
    this.tile.addEventListener('click', () => zoom(this));
    this.tile.innerHTML = `
      <span class="camera-bar"><strong></strong>
        <span class="rate"></span><svg><use href="#expandIcon"/></svg>
      </span>
      <span class="picture"><img hidden><span class="camera-note"></span></span>`;
    this.tile.querySelector('strong').textContent = label;
    this.img = this.tile.querySelector('img');
    this.img.alt = label;
    this.note = this.tile.querySelector('.camera-note');
    this.rate = this.tile.querySelector('.rate');
    this.offline('正在连接…');
  }

  offline(message) {
    this.img.hidden = true;
    this.note.hidden = false;
    this.note.textContent = message;
    this.tile.classList.remove('online');
    this.rate.textContent = '';
    this.stamp = 0;
    this.count = 0;
    this.since = performance.now();
    if (this.url) {
      this.img.removeAttribute('src');
      URL.revokeObjectURL(this.url);
      this.url = null;
    }
  }

  recent() {
    return this.stamp > 0 && performance.now() - this.freshAt < 750;
  }

  start() {
    this.stop();
    this.offline('正在连接…');
    this.abort = new AbortController();
    this.pull(this.abort.signal);
  }

  stop() {
    clearTimeout(this.timer);
    this.abort?.abort();
    this.offline('未连接');
  }

  async pull(signal) {
    const start = performance.now();
    const request = new AbortController();
    const cancel = () => request.abort();
    const timeout = setTimeout(cancel, 1400);
    signal.addEventListener('abort', cancel, {once:true});
    let wait = 100;
    try {
      const response = await fetch('/frame/' + encodeURIComponent(this.name), {
        headers:{'X-Piper-Key':this.token}, cache:'no-store',
        signal: request.signal
      });
      if (signal.aborted) return;
      if (response.status === 202) {
        this.offline('正在连接…');
        wait = 250;
      } else {
        if (!response.ok) throw new Error('camera unavailable');
        const stamp = Number(response.headers.get('X-Frame-Stamp'));
        const blob = await response.blob();
        if (signal.aborted) return;
        if (!(stamp > 0) || performance.now()-start > 650) throw new Error('stale frame');
        if (stamp !== this.stamp) {
          const url = URL.createObjectURL(blob);
          const decoded = new Image();
          decoded.src = url;
          try {
            await decoded.decode();
            if (signal.aborted) return;
            if (performance.now()-start > 650) throw new Error('late decode');
            this.img.src = url;
            if (this.url) URL.revokeObjectURL(this.url);
            this.url = url;
          } finally {
            if (this.url !== url) URL.revokeObjectURL(url);
          }
          this.img.hidden = false;
          this.note.hidden = true;
          this.stamp = stamp;
          this.freshAt = performance.now();
          this.tile.classList.add('online');
          this.count++;
          if (this.freshAt - this.since >= 1000) {
            this.rate.textContent = Math.round(this.count*1000/(this.freshAt-this.since))+' fps';
            this.since = this.freshAt;
            this.count = 0;
          }
        }
        wait = Math.max(10, 83 - (performance.now()-start));
      }
    } catch {
      if (signal.aborted) return;
      this.offline('画面中断 · 正在重试');
      wait = 500;
    } finally {
      clearTimeout(timeout);
      signal.removeEventListener('abort', cancel);
    }
    if (!signal.aborted) this.timer = setTimeout(() => this.pull(signal), wait);
  }
}

export class CameraGrid {
  constructor(root, counter, onZoom) {
    this.root = root;
    this.counter = counter;
    this.onZoom = onZoom;
    this.feeds = new Map();
  }

  configure(cameras, token) {
    this.stop();
    this.feeds.clear();
    this.root.replaceChildren();
    for (const name of ['top','wrist_a','wrist_b']) {
      if (!cameras[name]) continue;
      const feed = new Feed(name, cameras[name], token, f => this.zoom(this.focus===f ? null : f));
      this.feeds.set(name, feed);
      this.root.append(feed.tile);
    }
    this.root.dataset.count = this.feeds.size;
  }

  start() {
    this.root.hidden = this.counter.hidden = false;
    for (const feed of this.feeds.values()) feed.start();
    this.update();
  }

  stop() {
    this.zoom(null);
    this.root.hidden = this.counter.hidden = true;
    for (const feed of this.feeds.values()) feed.stop();
  }

  zoom(feed) {
    if (feed) this.onZoom();
    this.focus = feed;
    this.root.classList.toggle('zoom', Boolean(feed));
    for (const f of this.feeds.values()) {
      f.tile.setAttribute('aria-pressed',String(feed===f));
      f.tile.title = feed===f ? '返回同屏' : '放大' + f.img.alt;
    }
  }

  update() {
    if (this.root.hidden) return;
    let count = 0;
    for (const feed of this.feeds.values()) {
      if (feed.recent()) count++;
      else if (feed.stamp) feed.offline('画面过期 · 正在重试');
    }
    this.counter.textContent = count + '/' + this.feeds.size + ' 在线';
    this.counter.classList.toggle('partial', count !== this.feeds.size);
  }

  controlFrame(arm, pinned) {
    if (this.root.hidden || this.focus) return null;
    for (const name of ['top','wrist_'+arm]) {
      if (pinned && pinned!==name) continue;
      const feed = this.feeds.get(name);
      if (feed?.recent()) return feed;
    }
    return null;
  }
}
