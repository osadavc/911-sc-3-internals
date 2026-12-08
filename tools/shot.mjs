// Drive the app in a throwaway headless Chrome and take screenshots.
//
//   node tools/shot.mjs <url> <out.png> [--w 1440] [--h 900] [--wait 4000]
//   node tools/shot.mjs <url> --seq steps.json [--w ..] [--h ..] [--wait ..]
//
// steps.json: [{"eval":"js"}, {"wait":800}, {"click":[x,y]}, {"hover":[x,y]},
//   {"drag":[x1,y1,x2,y2]}, {"wheel":[x,y,deltaY]}, {"key":"e"}, {"shot":"a.png"}]
// "/" is the car; the engine explorer is /engine.html.
// In dev the car exposes window.__car (its store), the explorer window.__app =
// { useStore, clock }, and both window.__pages (the move between them).
// Console errors/warnings and eval results are printed.
import { spawn } from 'node:child_process';
import { existsSync, mkdtempSync, readFileSync, rmSync, writeFileSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';

const args = process.argv.slice(2);
const flag = (name, fallback) => {
  const i = args.indexOf(`--${name}`);
  return i >= 0 ? args.splice(i, 2)[1] : fallback;
};
const width = Number(flag('w', 1440));
const height = Number(flag('h', 900));
const firstWait = Number(flag('wait', 4000));
const seqFile = flag('seq');
const [url, out] = args;
if (!url || (!out && !seqFile)) {
  console.error('usage: node tools/shot.mjs <url> <out.png> | <url> --seq steps.json');
  process.exit(2);
}
const steps = seqFile ? JSON.parse(readFileSync(seqFile, 'utf8')) : [{ shot: out }];
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

const profile = mkdtempSync(join(tmpdir(), 'flat6-chrome-'));
const chrome = spawn('/Applications/Google Chrome.app/Contents/MacOS/Google Chrome', [
  '--headless=new', '--remote-debugging-port=0', `--user-data-dir=${profile}`,
  `--window-size=${width},${height}`, '--no-first-run', '--use-angle=metal', '--hide-scrollbars', 'about:blank',
], { stdio: 'ignore' });

try {
  const portFile = join(profile, 'DevToolsActivePort');
  for (let i = 0; i < 100 && !existsSync(portFile); i++) await sleep(150);
  await sleep(200);
  const port = readFileSync(portFile, 'utf8').split('\n')[0];
  let target;
  for (let i = 0; i < 50 && !target; i++) {
    target = (await (await fetch(`http://127.0.0.1:${port}/json/list`)).json()).find((t) => t.type === 'page');
    if (!target) await sleep(150);
  }
  const ws = new WebSocket(target.webSocketDebuggerUrl);
  await new Promise((r) => ws.addEventListener('open', r));
  let id = 0;
  const pending = new Map();
  ws.addEventListener('message', (e) => {
    const m = JSON.parse(e.data);
    if (m.id) return pending.get(m.id)?.(m);
    if (m.method === 'Runtime.exceptionThrown') {
      console.log('[page exception]', m.params.exceptionDetails.exception?.description ?? m.params.exceptionDetails.text);
    }
    if (m.method === 'Runtime.consoleAPICalled' && ['error', 'warning'].includes(m.params.type)) {
      console.log(`[console.${m.params.type}]`, m.params.args.map((a) => a.value ?? a.description).join(' ').slice(0, 400));
    }
  });
  const send = (method, params = {}) =>
    new Promise((r) => {
      pending.set(++id, (m) => r(m.result ?? m.error));
      ws.send(JSON.stringify({ id, method, params }));
    });
  await send('Runtime.enable');
  await send('Emulation.setDeviceMetricsOverride', { width, height, deviceScaleFactor: 1, mobile: width < 600 });
  if (width < 600) await send('Emulation.setTouchEmulationEnabled', { enabled: false });
  await send('Page.navigate', { url });
  await sleep(firstWait);

  const mouse = (type, x, y, extra = {}) => send('Input.dispatchMouseEvent', { type, x, y, button: 'left', ...extra });
  for (const step of steps) {
    if (step.eval) {
      const r = await send('Runtime.evaluate', { expression: step.eval, returnByValue: true, awaitPromise: true });
      if (r.exceptionDetails) console.log('[eval error]', r.exceptionDetails.exception?.description);
      else if (r.result?.value !== undefined) console.log('[eval]', JSON.stringify(r.result.value));
    }
    if (step.hover) await mouse('mouseMoved', ...step.hover, { button: 'none' });
    if (step.click) {
      const [x, y] = step.click;
      await mouse('mouseMoved', x, y, { button: 'none' });
      await mouse('mousePressed', x, y, { clickCount: 1, buttons: 1 });
      await mouse('mouseReleased', x, y, { clickCount: 1 });
    }
    if (step.drag) {
      const [x1, y1, x2, y2] = step.drag;
      await mouse('mouseMoved', x1, y1, { button: 'none' });
      await mouse('mousePressed', x1, y1, { clickCount: 1, buttons: 1 });
      for (let i = 1; i <= 12; i++) {
        await mouse('mouseMoved', x1 + ((x2 - x1) * i) / 12, y1 + ((y2 - y1) * i) / 12, { buttons: 1 });
        await sleep(20);
      }
      await mouse('mouseReleased', x2, y2, { clickCount: 1 });
    }
    if (step.wheel) {
      const [x, y, deltaY] = step.wheel;
      await send('Input.dispatchMouseEvent', { type: 'mouseWheel', x, y, deltaX: 0, deltaY });
    }
    if (step.key) {
      const key = step.key;
      const text = key.length === 1 ? key : key === 'Space' ? ' ' : undefined;
      const k = key === 'Space' ? ' ' : key;
      const code = key === 'Space' ? 'Space' : key.length === 1 ? `Key${key.toUpperCase()}` : key;
      await send('Input.dispatchKeyEvent', { type: 'keyDown', key: k, code, text });
      await send('Input.dispatchKeyEvent', { type: 'keyUp', key: k, code });
    }
    if (step.wait) await sleep(step.wait);
    if (step.shot) {
      if (!step.wait) await sleep(300);
      const shot = await send('Page.captureScreenshot', { format: 'png' });
      writeFileSync(step.shot, Buffer.from(shot.data, 'base64'));
      console.log('saved', step.shot);
    }
  }
  ws.close();
} finally {
  chrome.kill('SIGKILL');
  await sleep(200);
  rmSync(profile, { recursive: true, force: true });
}
