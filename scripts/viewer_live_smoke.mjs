import { writeFile } from 'node:fs/promises';

const endpoint = process.argv[2] ?? 'http://127.0.0.1:9222';
const screenshot = process.argv[3] ?? 'out/phase6-viewer.png';
const expectedCount = process.argv[4] ?? '10000';
const pageMarker = process.argv[5] ?? '127.0.0.1:4173';
const enableRealistic = process.argv[6] === 'true';
const deadline = Date.now() + 10_000;
let target;
while (Date.now() < deadline) {
  try {
    const targets = await (await fetch(`${endpoint}/json`)).json();
    target = targets.find((candidate) =>
      candidate.type === 'page' && candidate.url.includes(pageMarker));
    if (target) break;
  } catch {}
  await new Promise((resolve) => setTimeout(resolve, 100));
}
if (!target) throw new Error('viewer Chrome DevTools target did not become ready');

const socket = new WebSocket(target.webSocketDebuggerUrl);
await new Promise((resolve, reject) => {
  socket.onopen = resolve;
  socket.onerror = reject;
});
let nextId = 1;
const pending = new Map();
socket.onmessage = (event) => {
  const message = JSON.parse(event.data);
  if (!message.id) return;
  const waiter = pending.get(message.id);
  if (!waiter) return;
  pending.delete(message.id);
  if (message.error) waiter.reject(new Error(message.error.message));
  else waiter.resolve(message.result);
};
function command(method, params = {}) {
  const id = nextId++;
  socket.send(JSON.stringify({ id, method, params }));
  return new Promise((resolve, reject) => pending.set(id, { resolve, reject }));
}

await command('Runtime.enable');
await command('Page.enable');
while (Date.now() < deadline) {
  const result = await command('Runtime.evaluate', {
    expression: `Boolean(document.querySelector('[data-testid="file-loader"] button'))`,
    returnByValue: true,
  });
  if (result.result.value) break;
  await new Promise((resolve) => setTimeout(resolve, 100));
}
const click = await command('Runtime.evaluate', {
  expression: `(() => { const button = document.querySelector('[data-testid="file-loader"] button'); if (!button) return false; button.click(); return true; })()`,
  returnByValue: true,
});
if (!click.result.value) throw new Error('viewer live button did not become ready');

let status = null;
while (Date.now() < deadline) {
  const result = await command('Runtime.evaluate', {
    expression: `JSON.stringify({
      href: location.href,
      title: document.title,
      readyState: document.readyState,
      body: document.body?.innerText?.slice(0, 500),
      connection: document.querySelector('[data-testid="conn-label"]')?.textContent,
      count: document.querySelector('[data-testid="hud-drone-count"]')?.textContent,
      canvases: document.querySelectorAll('canvas').length
    })`,
    returnByValue: true,
  });
  status = JSON.parse(result.result.value);
  if (status.connection?.trim() === 'CONNECTED' && status.count?.trim() === expectedCount) break;
  await new Promise((resolve) => setTimeout(resolve, 200));
}
if (status?.connection?.trim() !== 'CONNECTED' || status?.count?.trim() !== expectedCount) {
  throw new Error(`viewer did not render the live run: ${JSON.stringify(status)}`);
}
if (enableRealistic) {
  const toggle = await command('Runtime.evaluate', {
    expression: `(() => {
      const button = document.querySelector('[data-testid="realistic-toggle"]');
      if (!button) return 'missing';
      if (button.getAttribute('aria-pressed') !== 'true') button.click();
      return button.getAttribute('aria-pressed');
    })()`,
    returnByValue: true,
  });
  if (toggle.result.value === 'missing') {
    throw new Error('viewer realistic toggle was not found');
  }
  const realisticDeadline = Date.now() + 10_000;
  let realisticEnabled = false;
  while (Date.now() < realisticDeadline) {
    const result = await command('Runtime.evaluate', {
      expression: `document.querySelector('[data-testid="realistic-toggle"]')?.getAttribute('aria-pressed')`,
      returnByValue: true,
    });
    if (result.result.value === 'true') {
      realisticEnabled = true;
      break;
    }
    await new Promise((resolve) => setTimeout(resolve, 100));
  }
  if (!realisticEnabled) throw new Error('viewer realistic mode did not activate');
  // Terrain, HDR, and five obstacle variants load asynchronously after the
  // mode switch. Give the browser several render frames before capture.
  await new Promise((resolve) => setTimeout(resolve, 5000));
}
const capture = await command('Page.captureScreenshot', { format: 'png' });
await writeFile(screenshot, Buffer.from(capture.data, 'base64'));
console.log(JSON.stringify({ ...status, screenshot }));
socket.close();
