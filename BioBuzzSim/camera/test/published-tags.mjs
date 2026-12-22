// The 6 x 6 data cells of tag36h11 ids 30-45, top row first, 1 = white, transcribed by a script from
// the pictures AprilRobotics publishes: https://github.com/AprilRobotics/apriltag-imgs, folder tag36h11,
// tag36_11_00030.png to tag36_11_00045.png (BSD 2-Clause, The Regents of The University of Michigan).
// Independent of js-aruco2, which the camera helper draws and reads with.

/** @type {Record<number, string>} */
export const PUBLISHED = {
  30: '111001 001010 101110 100011 000001 110110',
  31: '001011 011101 111001 101010 001111 011010',
  32: '010000 111101 010000 001100 011001 111000',
  33: '010101 100010 000010 111110 001101 010001',
  34: '011001 001100 010001 111111 101001 100101',
  35: '011010 000110 110101 110000 000000 101010',
  36: '011011 000001 011001 100000 010111 101111',
  37: '011011 111011 111101 010000 101110 110100',
  38: '100011 010000 011011 010011 100111 011100',
  39: '100111 110101 001110 000101 011010 110101',
  40: '101011 011111 011101 000110 110111 001001',
  41: '101111 001001 101100 001000 010011 011101',
  42: '110100 101001 000010 101010 011101 111011',
  43: '110110 011110 001010 001011 001100 000101',
  44: '111001 001101 110101 011100 010001 010100',
  45: '111110 101101 001011 111110 011011 110010',
};

/** The whole sticker as 10 rows of 0/1: white edge, black border, data. @param {number} id @returns {number[][]} */
export function publishedGrid(id) {
  const data = PUBLISHED[id].split(' ');
  return Array.from({length: 10}, (_, r) => Array.from({length: 10}, (_, c) => {
    const ring = Math.min(r, c, 9 - r, 9 - c);
    return ring === 0 ? 1 : ring === 1 ? 0 : Number(data[r - 2][c - 2]);
  }));
}
