const $ = (s, root = document) => root.querySelector(s), $$ = (s, root = document) => [...root.querySelectorAll(s)];

for (const code of $$('.code')) {
  const button = Object.assign(document.createElement('button'), { type: 'button', textContent: 'Copy' });
  button.onclick = async () => {
    try { await navigator.clipboard.writeText($('pre', code).textContent.trim()); button.textContent = 'Copied'; }
    catch { button.textContent = 'Select it by hand'; }
    setTimeout(() => { button.textContent = 'Copy'; }, 1600);
  };
  code.append(button);
}
const press = (buttons, chosen) => buttons.forEach(b => b.setAttribute('aria-pressed', b === chosen));

const ABOUT = {
  race: 'One learned policy, five starts. It flies four gates in turn, at up to 11 m/s, and passes 20 to 23 of them in these 15 seconds. The copies do not meet: each has its own world.',
  formation: '32 drones, one policy that each of them runs for itself. Every drone sees the way to its own place and its four nearest neighbours.',
  slung_load: 'A load of 0.2 kg hangs from a rope of 0.8 m that only pulls. The policy brings the load, not the drone, to the ring.',
  motor_failure: 'In most episodes one of the six rotors stops, one to four seconds after the start. The policy is not told. It holds its place and lets the heading go.',
};
const canvas = $('#flight');
if (canvas) (async () => {
  const bar = $('#flight-time i'), about = $('#flight-about'), buttons = $$('[data-flight]');
  try {
    const { flights, swarm } = await import('./scene.js');
    const scene = await flights(canvas, { onTime: (s, all) => { bar.style.transform = `scaleX(${s / all})`; } });
    $('.fallback')?.remove(); window.flightScene = scene;
    const ride = $('#ride'), stop = $('#stop');
    for (const b of buttons) b.onclick = async () => { await scene.show(b.dataset.flight); press(buttons, b); about.textContent = ABOUT[b.dataset.flight]; };
    ride.onclick = () => { const on = ride.getAttribute('aria-pressed') !== 'true'; ride.setAttribute('aria-pressed', on); scene.ride(on); };
    const label = () => { stop.textContent = scene.paused ? 'Play' : 'Pause'; }; label();
    stop.onclick = () => { scene.pause(!scene.paused); label(); };
    new IntersectionObserver(([e], me) => { if (e.isIntersecting) { me.disconnect(); swarm($('#swarm')); } }, { rootMargin: '400px' }).observe($('#swarm'));
  } catch (error) {
    console.warn('The 3D view cannot be shown:', error); canvas.hidden = true; $('#flight-buttons').hidden = true; $('#flight-time').hidden = true;
  }
})();

const screen = $('#terminal');
if (screen) (async () => {
  const about = $('#terminal-about'), buttons = $$('[data-cast]'), stop = $('#terminal-stop');
  const TEXT = {
    fly: 'Recorded in the real app: <code>F</code> starts the autopilot, then keys set the speed, the height and the turn.',
    training: 'A real training of the hover task, 1,024 drones at once, four times as fast as it was. Other programs kept the computer busy.',
  };
  try {
    const { terminal } = await import('./terminal.js');
    const player = await terminal(screen, { onTime: (s, all) => { $('#terminal-time i').style.transform = `scaleX(${Math.min(s / all, 1)})`; } });
    const label = () => { stop.textContent = player.paused ? 'Play' : 'Pause'; }; label();
    stop.onclick = () => { player.pause(!player.paused); label(); };
    for (const b of buttons) b.onclick = async () => { await player.show(b.dataset.cast, b.dataset.cast === 'training' ? 4 : 1); press(buttons, b); about.innerHTML = TEXT[b.dataset.cast]; };
    await player.show('fly'); window.terminalPlayer = player;
  } catch (error) { console.warn('The recording cannot be shown:', error); screen.replaceWith(Object.assign(new Image(), { src: 'images/terminal.png', alt: screen.getAttribute('aria-label') })); }
})();

if ($('#engine')) import('./engine.js').catch(error => console.warn('The numbers of the engine cannot be shown:', error));

const trip = $('#tour');
if (trip) (async () => {
  const box = $('.tour-view'), stop = $('#tour-stop'), rail = $$('.tour-rail a');
  const mark = name => rail.forEach(a => a.hash === `#${name}` ? a.setAttribute('aria-current', 'true') : a.removeAttribute('aria-current'));
  try {
    const { tour } = await import('./tour.js');
    const scene = await tour(trip, { labels: $('#tour-labels'), onView(name, mood) { box.dataset.mood = mood; mark(name); } });
    const label = () => { stop.textContent = scene.paused ? 'Play' : 'Pause'; }; label();
    stop.onclick = () => { scene.pause(!scene.paused); label(); };
    const seen = new IntersectionObserver(all => { for (const e of all) if (e.isIntersecting) scene.go(e.target.dataset.view); }, { rootMargin: '-50% 0px -50% 0px' });
    scene.go('start'); scene.start(); $$('[data-view]').forEach(s => seen.observe(s));
  } catch (error) { console.warn('The 3D view cannot be shown:', error); trip.hidden = stop.hidden = true; }
})();
