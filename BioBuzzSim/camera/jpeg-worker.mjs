// Encodes live-view pictures off the main thread, so watching does not slow the replies.

import {createRequire} from 'node:module';
import {parentPort} from 'node:worker_threads';

const jpeg = createRequire(import.meta.url)('jpeg-js');
const QUALITY = 70; // assumption: plenty for a person watching

parentPort?.on('message', ({name, width, height, data}) => {
  parentPort?.postMessage({name, jpeg: jpeg.encode({width, height, data}, QUALITY).data});
});
