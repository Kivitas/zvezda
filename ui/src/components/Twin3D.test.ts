import { describe, expect, it } from 'vitest';
import { buildPointCloudBuffers, MAX_POINT_CLOUD_POINTS } from './Twin3D';

describe('Twin3D 100k-point GPU BufferGeometry helper', () => {
  it('builds exact 100,000-point Float32Array position and color buffers', () => {
    const cloud = buildPointCloudBuffers(100_000);
    expect(cloud.count).toBe(100_000);
    expect(cloud.positions).toBeInstanceOf(Float32Array);
    expect(cloud.colors).toBeInstanceOf(Float32Array);
    expect(cloud.positions.length).toBe(300_000);
    expect(cloud.colors.length).toBe(300_000);
  });

  it('produces strictly finite positions and normalized RGB colors within radiusM', () => {
    const radiusM = 2.0;
    const cloud = buildPointCloudBuffers(100_000, radiusM, 42);

    let nonFiniteCount = 0;
    let minDist = Infinity;
    let maxDist = -Infinity;
    let minColor = Infinity;
    let maxColor = -Infinity;

    for (let i = 0; i < cloud.count; i++) {
      const i3 = i * 3;
      const x = cloud.positions[i3];
      const y = cloud.positions[i3 + 1];
      const z = cloud.positions[i3 + 2];
      const r = cloud.colors[i3];
      const g = cloud.colors[i3 + 1];
      const b = cloud.colors[i3 + 2];

      if (
        !Number.isFinite(x) ||
        !Number.isFinite(y) ||
        !Number.isFinite(z) ||
        !Number.isFinite(r) ||
        !Number.isFinite(g) ||
        !Number.isFinite(b)
      ) {
        nonFiniteCount++;
      }

      const dist = Math.hypot(x, y, z);
      if (dist < minDist) minDist = dist;
      if (dist > maxDist) maxDist = dist;

      if (r < minColor) minColor = r;
      if (g < minColor) minColor = g;
      if (b < minColor) minColor = b;
      if (r > maxColor) maxColor = r;
      if (g > maxColor) maxColor = g;
      if (b > maxColor) maxColor = b;
    }

    expect(nonFiniteCount).toBe(0);
    expect(minDist).toBeGreaterThan(0);
    expect(maxDist).toBeLessThanOrEqual(radiusM);
    expect(minColor).toBeGreaterThanOrEqual(0);
    expect(maxColor).toBeLessThanOrEqual(1);
  });

  it('is deterministic across repeated calls with the same seed and differs across seeds', () => {
    const a = buildPointCloudBuffers(100_000, 1.75, 1337);
    const b = buildPointCloudBuffers(100_000, 1.75, 1337);
    const c = buildPointCloudBuffers(100_000, 1.75, 99);

    let posDiffs = 0;
    let colorDiffs = 0;
    for (let i = 0; i < a.positions.length; i++) {
      if (a.positions[i] !== b.positions[i]) posDiffs++;
      if (a.colors[i] !== b.colors[i]) colorDiffs++;
    }
    expect(posDiffs).toBe(0);
    expect(colorDiffs).toBe(0);
    expect(a.positions.slice(0, 30)).not.toEqual(c.positions.slice(0, 30));
  });

  it('respects custom radius bounds, allows >= 100k points, and clamps extreme counts safely', () => {
    const custom = buildPointCloudBuffers(120_000, 0.85, 7);
    expect(custom.count).toBe(120_000);
    expect(custom.positions.length).toBe(360_000);
    let customMaxDist = 0;
    for (let i = 0; i < custom.count; i++) {
      const i3 = i * 3;
      const dist = Math.hypot(custom.positions[i3], custom.positions[i3 + 1], custom.positions[i3 + 2]);
      if (dist > customMaxDist) customMaxDist = dist;
    }
    expect(customMaxDist).toBeLessThanOrEqual(0.85);

    const capped = buildPointCloudBuffers(10_000_000);
    expect(MAX_POINT_CLOUD_POINTS).toBeGreaterThanOrEqual(100_000);
    expect(capped.count).toBe(MAX_POINT_CLOUD_POINTS);
    expect(capped.positions.length).toBe(MAX_POINT_CLOUD_POINTS * 3);

    const empty = buildPointCloudBuffers(-10);
    expect(empty.count).toBe(0);
    expect(empty.positions.length).toBe(0);
    expect(empty.colors.length).toBe(0);
  });
});
