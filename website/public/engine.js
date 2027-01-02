// The page about the engine: a slider over results of the engine, and a plot. data/engine.json has
// the numbers, and website/record/engine.py makes them.
const $ = id => document.getElementById(id);
const { rows, jump } = await (await fetch('data/engine.json')).json();

const slider = $('asked'), number = (value, digits) => value.toLocaleString('en', { minimumFractionDigits: digits, maximumFractionDigits: digits });
slider.max = rows.length - 1;
const show = () => {
  const [asked, speed, voltage, current, acceleration] = rows[slider.value];
  $('asked-out').textContent = `${number(asked, 2)} N`;
  slider.setAttribute('aria-valuetext', `${number(asked, 2)} newtons`);
  $('lab-speed').textContent = `${number(speed * 30 / Math.PI, 0)} rpm`;
  $('lab-voltage').textContent = `${number(voltage, 2)} V`;
  $('lab-current').textContent = `${number(current, 2)} A`;
  $('lab-power').textContent = `${number(voltage * current, 0)} W`;
  const still = Math.abs(acceleration) < 0.005;
  $('lab-acceleration').textContent = `${still ? '0.00' : (acceleration > 0 ? '+' : '\u2212') + number(Math.abs(acceleration), 2)} m/s\u00b2`;
  $('lab-words').textContent = still ? 'It hovers: four times 2.943 N carry its weight.'
    : asked === 0 ? 'The rotors stand still, and it falls freely.'
    : acceleration < 0 ? 'The thrust is smaller than the weight, so it sinks faster and faster.'
    : 'The thrust is larger than the weight, so it climbs faster and faster.';
  // Weight and thrust have the same scale: the weight is 86 long, and each arrow is two rotors.
  for (const id of ['push-a', 'push-b']) {
    $(id).setAttribute('y2', 172 - 2 * asked * 86 / 11.772);
    $(id).toggleAttribute('marker-end', false);
    if (asked > 0.3) $(id).setAttribute('marker-end', 'url(#tip)');
    $(id).style.visibility = asked > 0 ? 'visible' : 'hidden';
  }
};
$('weight').setAttribute('marker-end', 'url(#tip)');
slider.value = rows.findIndex(row => row[0] === 2.943);
slider.addEventListener('input', show);
show();

const shown = jump.filter(([time]) => time >= 0.01 && time <= 0.04);
const x = time => 70 + (time - 0.01) / 0.03 * 545, y = speed => 205 - (speed - 480) / 200 * 180;
const line = (x1, y1, x2, y2) => `<line x1="${x1}" y1="${y1}" x2="${x2}" y2="${y2}" stroke="#d9d6c0"/>`;
$('jump').innerHTML = [500, 550, 600, 650].map(speed => `${line(70, y(speed), 615, y(speed))}<text x="60" y="${y(speed) + 5}" text-anchor="end">${speed}</text>`).join('')
  + [10, 20, 30, 40].map(time => `<text x="${x(time / 1000)}" y="235" text-anchor="${time === 40 ? 'end' : 'middle'}">${time} ms</text>`).join('')
  + `<text x="70" y="18">rotor speed in rad/s</text><line x1="${x(0.02)}" x2="${x(0.02)}" y1="24" y2="205" stroke="#a8551b" stroke-dasharray="5 5"/>`
  + `<text x="${x(0.02) - 8}" y="120" text-anchor="end" fill="#a8551b">new command</text>`
  + `<polyline fill="none" stroke="#c90f74" stroke-width="2.5" points="${shown.map(([time, speed]) => `${x(time)},${y(speed)}`).join(' ')}"/>`
  + shown.map(([time, speed]) => `<circle cx="${x(time)}" cy="${y(speed)}" r="4.5" fill="#c90f74"/>`).join('');
