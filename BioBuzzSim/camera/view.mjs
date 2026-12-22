// Live view for people: http://localhost:<port>/ shows every camera as an MJPEG stream.
// Listens on 127.0.0.1 only. Pictures are encoded only while someone is watching.

import {createServer} from 'node:http';
import {Worker} from 'node:worker_threads';

/** @typedef {{show:(name:string,picture:{width:number,height:number,data:Uint8ClampedArray})=>void, close:()=>Promise<void>}} LiveView */

const BOUNDARY = 'frame';
const LOCAL_HOST = /^(localhost|127\.0\.0\.1)(:\d+)?$/; // other Host names are a web page trying to reach in

const page = (names) => `<!doctype html><html lang="en"><meta charset="utf-8"><title>BioBuzzSim cameras</title>
<style>body{font:16px system-ui;margin:24px;background:#fff;color:#1b1b1b}img{display:block;max-width:100%;background:#ddd}</style>
<h1>BioBuzzSim cameras</h1>
${names.map((n) => `<h2>${n}</h2><img src="/${n}" alt="Live picture from ${n}">`).join('\n')}</html>`;

/**
 * @param {number} port @param {string[]} names camera names (letters, digits, - and _ only) @param {(text:string)=>void} log
 * @returns {Promise<LiveView|null>} null when the port cannot be used; the cameras work without it
 */
export async function startView(port, names, log) {
  /** @type {Map<string, Set<import('node:http').ServerResponse>>} */
  const watchers = new Map(names.map((n) => [n, new Set()]));
  /** @type {Map<string, Buffer>} */
  const latest = new Map();

  const send = (res, picture) => {
    if (res.writableNeedDrain) return; // a slow viewer skips pictures instead of piling them up
    res.write(`--${BOUNDARY}\r\nContent-Type: image/jpeg\r\nContent-Length: ${picture.length}\r\n\r\n`);
    res.write(picture);
    res.write('\r\n');
  };

  const server = createServer((req, res) => {
    if (!LOCAL_HOST.test(req.headers.host ?? '') || req.method !== 'GET') {
      res.writeHead(403).end();
      return;
    }
    const name = (req.url ?? '/').slice(1).split('?')[0];
    if (name === '') {
      res.writeHead(200, {'Content-Type': 'text/html; charset=utf-8'}).end(page(names));
      return;
    }
    const group = watchers.get(name);
    if (!group) {
      res.writeHead(404).end();
      return;
    }
    res.writeHead(200, {'Content-Type': `multipart/x-mixed-replace; boundary=${BOUNDARY}`, 'Cache-Control': 'no-store'});
    res.flushHeaders(); // answer now, even if no picture has been drawn yet
    group.add(res);
    res.on('close', () => group.delete(res));
    const picture = latest.get(name);
    if (picture) send(res, picture);
  });

  const problem = await new Promise((done) => {
    server.once('error', done);
    server.listen(port, '127.0.0.1', () => done(null));
  });
  if (problem) {
    log(`no live view: port ${port} cannot be used (${problem.code ?? problem.message}); the cameras still work`);
    return null;
  }
  server.on('error', (error) => log(`live view: ${error.message}`));

  const worker = new Worker(new URL('./jpeg-worker.mjs', import.meta.url));
  /** @type {Set<string>} */
  const encoding = new Set();
  worker.on('message', ({name, jpeg}) => {
    encoding.delete(name);
    const picture = Buffer.from(jpeg);
    latest.set(name, picture);
    for (const res of watchers.get(name) ?? []) send(res, picture);
  });
  worker.on('error', (error) => log(`live view encoder stopped: ${error.message}`));
  log(`live view at http://localhost:${port}/`);

  return {
    show(name, {width, height, data}) {
      if (encoding.has(name) || !watchers.get(name)?.size) return;
      encoding.add(name);
      const copy = data.slice();
      worker.postMessage({name, width, height, data: copy}, [copy.buffer]);
    },
    async close() {
      await worker.terminate();
      server.closeAllConnections?.();
      await new Promise((done) => server.close(done));
    },
  };
}
