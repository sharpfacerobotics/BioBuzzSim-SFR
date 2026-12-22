#!/usr/bin/env node
// Simulated robot cameras for BioBuzzSim: JSON lines on stdin, one reply line each on stdout.
// Protocol "biobuzz-camera-1" (see protocol.mjs). Logs go to stderr only.

import {createInterface} from 'node:readline';
import {createSession} from './protocol.mjs';

const session = createSession({log: (text) => process.stderr.write(`[camera] ${text}\n`)});

for await (const line of createInterface({input: process.stdin, crlfDelay: Infinity})) {
  if (!line.trim()) continue;
  const {reply, quit} = await session.handle(line);
  await new Promise((done) => process.stdout.write(`${JSON.stringify(reply)}\n`, done));
  if (quit) break;
}
await session.close();
process.exit(0);
