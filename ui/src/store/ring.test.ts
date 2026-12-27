import { describe, expect, it } from 'vitest';
import { Ring } from './ring';

describe('Ring', () => {
  it('downsamples into 1 s buckets, keeping the newest value', () => {
    const r = new Ring(10, 1);
    for (let i = 0; i < 25; i++) r.push(i / 10, [i]);
    expect(r.columns()).toEqual([[0, 1, 2], [9, 19, 24]]);
  });

  it('wraps around at capacity, oldest first', () => {
    const r = new Ring(3, 1);
    for (let t = 0; t < 5; t++) r.push(t, [t * 2]);
    expect(r.columns()).toEqual([[2, 3, 4], [4, 6, 8]]);
    expect(r.latest()).toEqual([4, 8]);
  });

  it('ignores samples older than the newest bucket', () => {
    const r = new Ring(3, 1);
    r.push(5, [1]);
    r.push(2, [9]);
    expect(r.columns()).toEqual([[5], [1]]);
  });
});
