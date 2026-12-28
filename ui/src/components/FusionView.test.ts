import { describe, expect, it } from 'vitest';
import type { FusionGrid } from '../types';
import {
  clampStuckRangeM,
  computeGridDisagreementSummary,
  FUSION_LAYERS,
  formatRadarVector,
  gridLayerMatrix,
  normalizeFusionSnapshot,
  occupancyCellColor,
  sonarConeAngles,
  thermalTempToRgb,
  worldAngleToCanvasAngle,
  worldToCanvas,
} from './FusionView';
import { formatLidarSectorMm, isLidarSectorValid, LIDAR_INVALID_MM } from './SensorScopes';

const SAMPLE_GRID: FusionGrid = {
  size: 2,
  extent_m: 2.0,
  resolution_m: 2.0,
  origin_m: [-2.0, -2.0],
  sonar_dead_zone_m: 0.22,
  isolated_sonar_channels: [1],
  fused: [
    [0.12, 0.5],
    [0.88, 0.96],
  ],
  sensors: {
    lidar: [
      [0.1, 0.5],
      [0.9, 0.95],
    ],
    sonar: [
      [0.2, 0.5],
      [0.75, 0.5],
    ],
    radar: [
      [0.5, 0.5],
      [0.5, 0.92],
    ],
  },
  confidence: [
    [0.05, 0.2],
    [0.7, 0.95],
  ],
  disagreement: [
    [0.0, 0.1],
    [0.2, 0.5],
  ],
  blind_spots: [
    [1, 0],
    [0, 0],
  ],
  stats: {
    max_disagreement: 0.5,
    mean_confidence: 0.475,
    blind_spot_cells: 1,
    dead_zone_cells: 1,
    dropout_cells: 0,
    occupied_cells: 2,
    free_cells: 1,
  },
};

describe('FusionView layer color mapping and grid helpers', () => {
  it('exposes all 7 occupancy-grid layer definitions', () => {
    expect(FUSION_LAYERS.map((l) => l.id)).toEqual([
      'fused',
      'lidar',
      'sonar',
      'radar',
      'confidence',
      'disagreement',
      'blind_spots',
    ]);
  });

  it('maps occupancy, confidence, disagreement, and blind_spots values to distinct RGB colors', () => {
    const prior = occupancyCellColor(0.5, 'fused');
    const free = occupancyCellColor(0.05, 'fused');
    const occHigh = occupancyCellColor(0.95, 'fused');
    const occMax = occupancyCellColor(1.0, 'fused');
    expect(prior).toBe('rgb(12,20,38)');
    expect(free).not.toBe(prior);
    expect(occHigh).toBe('rgb(255,104,87)');
    expect(occMax).toBe('rgb(255,77,94)');

    expect(occupancyCellColor(1.0, 'lidar')).toBe('rgb(79,214,255)');
    expect(occupancyCellColor(1.0, 'sonar')).toBe('rgb(126,224,200)');
    expect(occupancyCellColor(1.0, 'radar')).toBe('rgb(183,148,255)');

    expect(occupancyCellColor(0.0, 'confidence')).toBe('rgb(8,16,32)');
    expect(occupancyCellColor(1.0, 'confidence')).toBe('rgb(70,216,155)');

    expect(occupancyCellColor(0.0, 'disagreement')).toBe('rgb(10,18,34)');
    expect(occupancyCellColor(1.0, 'disagreement')).toBe('rgb(255,77,94)');

    expect(occupancyCellColor(1, 'blind_spots')).toBe('rgb(96,30,44)');
    expect(occupancyCellColor(0, 'blind_spots')).toBe('rgb(11,22,40)');

    // Safe handling of non-finite inputs
    expect(occupancyCellColor(Number.NaN, 'confidence')).toBe('rgb(8,16,32)');
  });

  it('selects the matching matrix for each layer and computes disagreement summary', () => {
    expect(gridLayerMatrix(SAMPLE_GRID, 'fused')).toBe(SAMPLE_GRID.fused);
    expect(gridLayerMatrix(SAMPLE_GRID, 'lidar')).toBe(SAMPLE_GRID.sensors.lidar);
    expect(gridLayerMatrix(SAMPLE_GRID, 'sonar')).toBe(SAMPLE_GRID.sensors.sonar);
    expect(gridLayerMatrix(SAMPLE_GRID, 'radar')).toBe(SAMPLE_GRID.sensors.radar);
    expect(gridLayerMatrix(SAMPLE_GRID, 'confidence')).toBe(SAMPLE_GRID.confidence);
    expect(gridLayerMatrix(SAMPLE_GRID, 'disagreement')).toBe(SAMPLE_GRID.disagreement);
    expect(gridLayerMatrix(SAMPLE_GRID, 'blind_spots')).toBe(SAMPLE_GRID.blind_spots);

    const summary = computeGridDisagreementSummary(SAMPLE_GRID);
    expect(summary.max).toBeCloseTo(0.5, 6);
    expect(summary.mean).toBeCloseTo(0.2, 6);
  });

  it('maps MLX90640 temperatures onto ironbow RGB stops cleanly', () => {
    expect(thermalTempToRgb(20, 20, 50)).toEqual([10, 18, 56]);
    expect(thermalTempToRgb(50, 20, 50)).toEqual([255, 250, 224]);
    expect(thermalTempToRgb(22, 22, 22)).toEqual([10, 18, 56]);
  });
});

describe('SensorScopes geometry and radar formatting helpers', () => {
  it('converts world (+x forward, +y left) coordinates and angles to top-down canvas coordinates', () => {
    const [cx, cy] = [200, 200];
    const scale = 100;
    // +x forward maps UP (-Y on canvas)
    expect(worldToCanvas(1.0, 0.0, cx, cy, scale)).toEqual([200, 100]);
    // +y left maps LEFT (-X on canvas)
    expect(worldToCanvas(0.0, 0.5, cx, cy, scale)).toEqual([150, 200]);
    // -y right maps RIGHT (+X on canvas)
    expect(worldToCanvas(0.0, -0.5, cx, cy, scale)).toEqual([250, 200]);

    expect(worldAngleToCanvasAngle(0)).toBeCloseTo(-Math.PI / 2, 6);
    expect(worldAngleToCanvasAngle(Math.PI / 2)).toBeCloseTo(-Math.PI, 6);
    expect(worldAngleToCanvasAngle(-Math.PI / 2)).toBeCloseTo(0, 6);
  });

  it('computes 30-degree ultrasonic cone start/end angles around mount angle', () => {
    const fov = (30 * Math.PI) / 180;
    const front = sonarConeAngles(0, fov);
    expect(front.startRad).toBeCloseTo((-15 * Math.PI) / 180, 6);
    expect(front.endRad).toBeCloseTo((15 * Math.PI) / 180, 6);
    expect(front.canvasStart - front.canvasEnd).toBeCloseTo(fov, 6);

    const left = sonarConeAngles((35 * Math.PI) / 180, fov);
    expect(left.startRad).toBeCloseTo((20 * Math.PI) / 180, 6);
    expect(left.endRad).toBeCloseTo((50 * Math.PI) / 180, 6);
  });

  it('formats HLK-LD2450 radar target vectors with sign and units', () => {
    expect(
      formatRadarVector({
        target_id: 0,
        x_m: 1.32,
        y_m: -0.24,
        speed_mps: -0.18,
        snr_db: 17.5,
      }),
    ).toBe('T0 (+1.32, -0.24)m -0.18 m/s');

    expect(
      formatRadarVector({
        target_id: 2,
        x_m: 0.9,
        y_m: 0.45,
        speed_mps: 0.31,
        snr_db: 14.0,
      }),
    ).toBe('T2 (+0.90, +0.45)m +0.31 m/s');
  });
});

describe('FusionSnapshot schema normalization', () => {
  it('accepts a real FusionSnapshot.to_dict() payload and rejects invalid inputs', () => {
    const rawSample = {
      t_aligned_us: 180000,
      mode: 'DEGRADED',
      isolated_channels: ['sonar.1'],
      grid: SAMPLE_GRID,
      sonar: [
        {
          t_aligned_us: 180000,
          channel: 1,
          mount_angle_rad: 0,
          mount_angle_deg: 0,
          fov_rad: 0.523599,
          fov_deg: 30,
          range_m: 0.85,
          raw_echo_us: 4956,
          valid: true,
          in_dead_zone: false,
          is_ghost: false,
          ghost_range_m: null,
          stuck_fault: true,
          ringdown_m: 0.22,
          module: 'JSN-SR04T',
          name: 'front',
          isolated: true,
          stuck_count: 5,
          recovery_good_count: 0,
          fault_injected: true,
        },
      ],
      sonar_mounts: [
        {
          channel: 1,
          name: 'front',
          angle_rad: 0,
          angle_deg: 0,
          fov_rad: 0.523599,
          fov_deg: 30,
          min_range_m: 0.22,
          max_range_m: 4.0,
        },
      ],
      lidar: {
        t_aligned_us: 180000,
        module: 'RPLIDAR-A1',
        beam_count: 180,
        dropout_count: 4,
        dropout_angles_rad: [-0.65],
        max_range_m: 6.0,
        sector_mins_mm: { left: 920, front: 780, right: 810 },
        points: [[0.78, 0.0, 0.78, 0.9]],
      },
      radar: {
        t_aligned_us: 180000,
        module: 'HLK-LD2450',
        max_targets: 3,
        max_range_m: 6.0,
        fov_deg: 120.0,
        targets: [{ target_id: 0, x_m: 1.32, y_m: 0.32, speed_mps: -0.24, snr_db: 18.0 }],
      },
      thermal_ir: {
        t_aligned_us: 180000,
        module: 'MLX90640',
        width: 32,
        height: 24,
        refresh_hz: 4.0,
        accuracy_c: 1.5,
        assumed_emissivity: 0.95,
        min_c: 21.8,
        max_c: 45.4,
        temps_c: Array.from({ length: 24 }, () => Array(32).fill(22.0)),
      },
      scene_obstacles: [
        {
          id: 'kapton_target',
          label: 'Kapton-taped thermal target',
          shape: 'cylinder',
          pos: [0.92, -0.04, 0.0],
          size: [0.14, 0.14, 0.38],
          yaw_rad: 0.0,
          velocity: [0.0, 0.0, 0.0],
          lidar_reflectivity: 0.88,
          acoustic_reflectivity: 0.88,
          emissivity: 0.88,
          temp_c: 46.0,
        },
      ],
      events: [],
      mode_history: [],
      metrics: {
        ...SAMPLE_GRID.stats,
        stuck_n: 5,
        re_enable_n: 5,
        isolated_count: 1,
        lidar_dropouts: 4,
        radar_target_count: 1,
        sonar_slot_period_ms: 60.0,
      },
    };

    const norm = normalizeFusionSnapshot(rawSample);
    expect(norm).not.toBeNull();
    expect(norm?.mode).toBe('DEGRADED');
    expect(norm?.isolated_channels).toEqual(['sonar.1']);
    expect(norm?.radar.max_targets).toBe(3);
    expect(norm?.thermal_ir.width).toBe(32);
    expect(norm?.thermal_ir.height).toBe(24);
    expect(norm?.lidar.sector_mins_mm.front).toBe(780);

    expect(normalizeFusionSnapshot(null)).toBeNull();
    expect(normalizeFusionSnapshot({ grid: { size: 'bad' } })).toBeNull();

    // Accepts optional sector_valid_mask when finite
    const withMask = normalizeFusionSnapshot({
      ...rawSample,
      lidar: { ...rawSample.lidar, sector_valid_mask: 0b101 },
    });
    expect(withMask?.lidar.sector_valid_mask).toBe(0b101);
  });

  it('rejects malformed nested grid, lidar, radar, and thermal_ir payloads cleanly', () => {
    const valid = {
      t_aligned_us: 180000,
      mode: 'NOMINAL',
      isolated_channels: [],
      grid: SAMPLE_GRID,
      sonar: [],
      sonar_mounts: [],
      lidar: {
        t_aligned_us: 180000,
        module: 'RPLIDAR-A1',
        beam_count: 180,
        dropout_count: 0,
        dropout_angles_rad: [],
        max_range_m: 6.0,
        sector_mins_mm: { left: 920, front: 780, right: 810 },
        points: [[0.78, 0.0, 0.78, 0.9]],
      },
      radar: {
        t_aligned_us: 180000,
        module: 'HLK-LD2450',
        max_targets: 3,
        max_range_m: 6.0,
        fov_deg: 120.0,
        targets: [],
      },
      thermal_ir: {
        t_aligned_us: 180000,
        module: 'MLX90640',
        width: 32,
        height: 24,
        refresh_hz: 4.0,
        accuracy_c: 1.5,
        assumed_emissivity: 0.95,
        min_c: 20.0,
        max_c: 30.0,
        temps_c: Array.from({ length: 24 }, () => Array(32).fill(22.0)),
      },
      scene_obstacles: [],
      events: [],
      mode_history: [],
      metrics: {},
    };

    expect(normalizeFusionSnapshot(valid)).not.toBeNull();
    // Grid nested checks
    expect(normalizeFusionSnapshot({ ...valid, grid: { ...SAMPLE_GRID, size: 0 } })).toBeNull();
    expect(normalizeFusionSnapshot({ ...valid, grid: { ...SAMPLE_GRID, extent_m: -1 } })).toBeNull();
    expect(
      normalizeFusionSnapshot({ ...valid, grid: { ...SAMPLE_GRID, sensors: { lidar: [], sonar: 'bad', radar: [] } } }),
    ).toBeNull();
    expect(
      normalizeFusionSnapshot({ ...valid, grid: { ...SAMPLE_GRID, sensors: { lidar: [[]], sonar: [[]], radar: null } } }),
    ).toBeNull();
    expect(normalizeFusionSnapshot({ ...valid, grid: { ...SAMPLE_GRID, confidence: [1, 2] } })).toBeNull();
    expect(normalizeFusionSnapshot({ ...valid, grid: { ...SAMPLE_GRID, disagreement: null } })).toBeNull();
    expect(normalizeFusionSnapshot({ ...valid, grid: { ...SAMPLE_GRID, blind_spots: 'bad' } })).toBeNull();
    expect(
      normalizeFusionSnapshot({
        ...valid,
        grid: { ...SAMPLE_GRID, stats: { ...SAMPLE_GRID.stats, mean_confidence: Number.NaN } },
      }),
    ).toBeNull();
    expect(normalizeFusionSnapshot({ ...valid, grid: { ...SAMPLE_GRID, stats: null } })).toBeNull();

    // LiDAR nested checks
    expect(normalizeFusionSnapshot({ ...valid, lidar: null })).toBeNull();
    expect(
      normalizeFusionSnapshot({ ...valid, lidar: { ...valid.lidar, sector_mins_mm: { left: 100, front: 'x', right: 200 } } }),
    ).toBeNull();
    expect(normalizeFusionSnapshot({ ...valid, lidar: { ...valid.lidar, points: 'bad' } })).toBeNull();
    expect(normalizeFusionSnapshot({ ...valid, lidar: { ...valid.lidar, dropout_angles_rad: null } })).toBeNull();
    expect(normalizeFusionSnapshot({ ...valid, lidar: { ...valid.lidar, sector_valid_mask: 'bad' } })).toBeNull();

    // Radar nested checks
    expect(normalizeFusionSnapshot({ ...valid, radar: null })).toBeNull();
    expect(normalizeFusionSnapshot({ ...valid, radar: { ...valid.radar, targets: null } })).toBeNull();

    // Thermal IR nested checks
    expect(normalizeFusionSnapshot({ ...valid, thermal_ir: null })).toBeNull();
    expect(normalizeFusionSnapshot({ ...valid, thermal_ir: { ...valid.thermal_ir, width: 0 } })).toBeNull();
    expect(normalizeFusionSnapshot({ ...valid, thermal_ir: { ...valid.thermal_ir, height: -2 } })).toBeNull();
    expect(normalizeFusionSnapshot({ ...valid, thermal_ir: { ...valid.thermal_ir, temps_c: [22.0] } })).toBeNull();
  });
});

describe('LiDAR sector_valid_mask, 0xFFFF sentinel, and stuck_m helpers', () => {
  it('validates and formats LiDAR sector ranges with sector_valid_mask and 0xFFFF sentinel', () => {
    const base = { sector_mins_mm: { left: 920, front: 780, right: 810 } };
    expect(isLidarSectorValid(base, 'left')).toBe(true);
    expect(isLidarSectorValid(base, 'front')).toBe(true);
    expect(isLidarSectorValid(base, 'right')).toBe(true);
    expect(formatLidarSectorMm(base, 'front')).toBe('780');

    // 0xFFFF sentinel marks sector invalid even if mask bit is set
    const withInvalidSentinel = {
      sector_mins_mm: { left: LIDAR_INVALID_MM, front: 780, right: 0xffff },
      sector_valid_mask: 0b111,
    };
    expect(isLidarSectorValid(withInvalidSentinel, 'left')).toBe(false);
    expect(isLidarSectorValid(withInvalidSentinel, 'front')).toBe(true);
    expect(isLidarSectorValid(withInvalidSentinel, 'right')).toBe(false);
    expect(formatLidarSectorMm(withInvalidSentinel, 'left')).toBe('--');
    expect(formatLidarSectorMm(withInvalidSentinel, 'front')).toBe('780');
    expect(formatLidarSectorMm(withInvalidSentinel, 'right')).toBe('--');

    // Bitmask [2:0] = {right, front, left}
    const maskedFrontOff = {
      sector_mins_mm: { left: 920, front: 450, right: 810 },
      sector_valid_mask: 0b101,
    };
    expect(isLidarSectorValid(maskedFrontOff, 'left')).toBe(true);
    expect(isLidarSectorValid(maskedFrontOff, 'front')).toBe(false);
    expect(isLidarSectorValid(maskedFrontOff, 'right')).toBe(true);
    expect(formatLidarSectorMm(maskedFrontOff, 'front')).toBe('--');

    const onlyFront = {
      sector_mins_mm: { left: 920, front: 450, right: 810 },
      sector_valid_mask: 0b010,
    };
    expect(isLidarSectorValid(onlyFront, 'left')).toBe(false);
    expect(isLidarSectorValid(onlyFront, 'front')).toBe(true);
    expect(isLidarSectorValid(onlyFront, 'right')).toBe(false);

    // Null-safe handling
    expect(isLidarSectorValid(null, 'left')).toBe(false);
    expect(formatLidarSectorMm(undefined, 'right')).toBe('--');
  });

  it('clamps stuck-at range inputs to [0.0, 4.0] with 0.45 m fallback for NaN', () => {
    expect(clampStuckRangeM(0.45)).toBe(0.45);
    expect(clampStuckRangeM(-0.5)).toBe(0);
    expect(clampStuckRangeM(9.2)).toBe(4);
    expect(clampStuckRangeM(Number.NaN)).toBe(0.45);
  });
});
