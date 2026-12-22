import assert from 'node:assert/strict';
import test from 'node:test';
import {intrinsics} from '../pinhole.mjs';
import {detectTags} from '../tag-detect.mjs';
import {tagGrid} from '../tag-pattern.mjs';
import {draw, HIGH, LEVEL, LIMELIGHT, SIZE, tagFacingX} from './helpers.mjs';
import {PUBLISHED, publishedGrid} from './published-tags.mjs';

const IDS = Object.keys(PUBLISHED).map(Number);

test('the pattern of every HIVE tag matches the picture AprilRobotics publishes', () => {
  assert.equal(IDS.length, 16);
  for (const id of IDS) assert.deepEqual([...tagGrid(id)], publishedGrid(id).flat(), `id ${id}`);
});

test('an upright tag is drawn as published: not mirrored, turned or upside down', () => {
  const distance = 0.5, cell = SIZE / 8;
  for (const id of IDS) {
    const {data, k, width} = draw(LIMELIGHT, {x: distance, y: 0, heading: Math.PI}, {tags: [tagFacingX(id)]}, {...LEVEL, z: HIGH});
    const seen = publishedGrid(id).map((row, r) => row.map((_, c) => {
      // Cell centres straight from similar triangles: column to the right, row down.
      const x = Math.floor(k.cx + k.fx * (c - 4.5) * cell / distance), y = Math.floor(k.cy + k.fy * (r - 4.5) * cell / distance);
      return data[(y * width + x) * 4] > 128 ? 1 : 0;
    }));
    assert.deepEqual(seen, publishedGrid(id), `id ${id}`);
  }
});

/** A picture made straight from the published cells, without the renderer. */
function poster(grid, scale) {
  const width = 320, height = 240, data = new Uint8ClampedArray(width * height * 4).fill(170);
  grid.forEach((row, r) => row.forEach((white, c) => {
    for (let y = 0; y < scale; y++) {
      for (let x = 0; x < scale; x++) data.fill(white ? 250 : 20, ((40 + r * scale + y) * width + 60 + c * scale + x) * 4, ((40 + r * scale + y) * width + 60 + c * scale + x) * 4 + 3);
    }
  }));
  return {width, height, data};
}
const k = intrinsics(320, 240, 50);

test('published pictures are read with the right id, first corner at the top left', () => {
  for (const id of IDS) {
    const found = detectTags(poster(publishedGrid(id), 12), k, SIZE);
    assert.deepEqual(found.map((t) => t.id), [id]);
    [[72, 52], [168, 52], [168, 148], [72, 148]].forEach((corner, i) => {
      assert.ok(Math.hypot(found[0].corners[i][0] - corner[0], found[0].corners[i][1] - corner[1]) < 0.1, `id ${id} corner ${i}`);
    });
  }
});

test('a tag turned clockwise by a quarter keeps its id and its first corner turns with it', () => {
  const grid = publishedGrid(34), turned = grid.map((_, r) => grid.map((_, c) => grid[9 - c][r]));
  const [tag] = detectTags(poster(turned, 12), k, SIZE);
  assert.equal(tag.id, 34);
  assert.ok(Math.hypot(tag.corners[0][0] - 168, tag.corners[0][1] - 52) < 0.1);
});

test('a mirrored tag is not read', () => {
  for (const id of IDS) assert.deepEqual(detectTags(poster(publishedGrid(id).map((row) => [...row].reverse()), 12), k, SIZE), []);
});
