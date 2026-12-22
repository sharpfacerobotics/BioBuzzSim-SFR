// Writes a snapshot, but only to a .png inside one directory, symbolic links included.

import {lstat, mkdir, realpath, writeFile} from 'node:fs/promises';
import path from 'node:path';

const isInside = (root, target) => {
  const steps = path.relative(root, target);
  return steps !== '' && steps !== '..' && !steps.startsWith(`..${path.sep}`) && !path.isAbsolute(steps);
};

/** The real location of the deepest part of a path that exists. @param {string} target */
async function nearestReal(target) {
  try {
    return await realpath(target);
  } catch (error) {
    if (/** @type {any} */ (error).code !== 'ENOENT') throw error;
    return nearestReal(path.dirname(target));
  }
}

/**
 * @param {string} directory @param {unknown} file relative path @param {() => Buffer} encode
 * @returns {Promise<string>} what is wrong with the path, or '' once written
 */
export async function writeInside(directory, file, encode) {
  if (typeof file !== 'string' || !file || file.includes('\0')) return 'file must be a relative path';
  if (path.isAbsolute(file) || path.win32.isAbsolute(file)) return 'file must be a relative path';
  if (path.extname(file).toLowerCase() !== '.png') return 'file must end in .png';
  const root = await realpath(directory), target = path.resolve(root, file), folder = path.dirname(target);
  if (!isInside(root, target)) return 'file must stay inside the working directory';
  const real = await nearestReal(folder);
  if (real !== root && !isInside(root, real)) return 'file must stay inside the working directory';
  await mkdir(folder, {recursive: true});
  const existing = await lstat(target).catch(() => null);
  if (existing && !existing.isFile()) return 'file exists and is not a plain file';
  await writeFile(target, encode());
  return '';
}
