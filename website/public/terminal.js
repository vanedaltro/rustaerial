// Plays a recording of the terminal app. Every cell is drawn here, also the dots of Braille
// letters, because fonts give those different widths.
export async function terminal(canvas, { onTime } = {}) {
  const cw = 9, ch = 19, pen = canvas.getContext('2d'), known = {};
  let cast, next = 0, seconds = 0, speed = 1, rows = [], seen = false, frame = 0, last = 0, paused = matchMedia('(prefers-reduced-motion: reduce)').matches;
  const paper = '#151a22', text = '#e6edf5';
  const hue = (c, other) => c === 'default' ? other : /^[0-9a-f]{6}$/.test(c) ? `#${c}` : other;

  function row(y) {
    const runs = rows[y] ?? []; let x = 0;
    pen.fillStyle = paper; pen.fillRect(0, y * ch, canvas.width, ch);
    for (let i = 0; i < runs.length; i += 2) {
      let [front, back, bold, turned] = cast.styles[runs[i]];
      front = hue(front, text); back = hue(back, paper); if (turned) [front, back] = [back, front];
      const letters = [...runs[i + 1]];
      if (back !== paper) { pen.fillStyle = back; pen.fillRect(x * cw, y * ch, letters.length * cw, ch); }
      pen.fillStyle = front; pen.font = `${bold ? 700 : 400} 14.6px "Overpass Mono", ui-monospace, monospace`;
      for (const letter of letters) {
        const code = letter.codePointAt(0), X = x * cw, Y = y * ch;
        if (code >= 0x2800 && code < 0x2900) {
          for (let b = 0; b < 8; b++) if (code >> b & 1) {
            const right = b === 7 || (b > 2 && b < 6), down = b > 5 ? 3 : b % 3;
            pen.fillRect(X + (right ? 5.4 : .9), Y + 1.1 + down * 4.75, 2.5, 2.5);
          }
        } else if (code === 0x2500) pen.fillRect(X, Y + 9, cw, 1.2);
        else if (code > 0x2580 && code <= 0x2588) { const h = (code - 0x2580) / 8 * ch; pen.fillRect(X, Y + ch - h, cw, h); }
        else if (letter !== ' ') pen.fillText(letter, X, Y + 14);
        x++;
      }
    }
  }
  function to(goal) {
    const changed = new Set();
    if (goal < seconds || next === 0) { next = 0; rows = []; for (let y = 0; y < cast.rows; y++) changed.add(y); }
    while (next < cast.frames.length && cast.frames[next][0] <= goal) for (const [y, runs] of cast.frames[next++][1]) { rows[y] = runs; changed.add(y); }
    seconds = goal; changed.forEach(row); onTime?.(seconds, cast.seconds);
  }
  function loop(now) {
    frame = requestAnimationFrame(loop); const step = Math.min((now - last) / 1000, .2) * speed; last = now;
    if (!paused) to(seconds + step > cast.seconds + 1.5 * speed ? 0 : seconds + step);
  }
  const wake = () => {
    const go = seen && !document.hidden && cast;
    if (go && !frame) { last = performance.now(); frame = requestAnimationFrame(loop); }
    if (!go && frame) { cancelAnimationFrame(frame); frame = 0; }
  };
  new IntersectionObserver(([e]) => { seen = e.isIntersecting; wake(); }).observe(canvas);
  document.addEventListener('visibilitychange', wake);
  await Promise.all(['400', '700'].map(w => document.fonts.load(`${w} 14px "Overpass Mono"`))).catch(() => {});
  return {
    async show(name, rate = 1) {
      const data = await (known[name] ??= fetch(`data/terminal-${name}.json`).then(r => { if (!r.ok) throw new Error(r.status); return r.json(); }));
      cast = data; speed = rate; next = 0; seconds = 0;
      const scale = Math.min(Math.max(devicePixelRatio, 1.5), 2);
      canvas.width = cast.columns * cw * scale; canvas.height = cast.rows * ch * scale; pen.setTransform(scale, 0, 0, scale, 0, 0);
      to(paused ? cast.seconds * .55 : 0); wake();
    },
    seek: to, pause(on) { paused = on; }, get paused() { return paused; },
  };
}
