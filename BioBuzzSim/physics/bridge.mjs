#!/usr/bin/env node
// BioBuzzSim physics helper. JSON lines over stdin/stdout: one request line -> exactly one reply line.
// Protocol "biobuzz-bridge-1" (see the shared bridge design). stdout carries replies only; logs go to stderr.
//
//   node BioBuzzSim/physics/bridge.mjs

import {createInterface} from 'node:readline';

// Anything that logs (Rapier's WASM loader included) must not corrupt the reply stream.
for (const level of ['log', 'info', 'warn', 'debug']) console[level] = (...args) => console.error(...args);

const {loadRapier, Simulation} = await import('./sim.mjs');
const {handleLine} = await import('./protocol.mjs');

const sim = new Simulation(await loadRapier());
const lines = createInterface({input: process.stdin, crlfDelay: Infinity, terminal: false});

for await (const line of lines) {
  if (!line.trim()) continue;
  const {reply, quit} = handleLine(sim, line);
  process.stdout.write(`${JSON.stringify(reply)}\n`);
  if (quit) break;
}
sim.dispose();
process.stdin.pause();
process.exitCode = 0;
