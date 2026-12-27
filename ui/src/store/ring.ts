/**
 * Fixed-capacity time series, downsampled into time buckets: a sample landing in the
 * same bucket as the newest one replaces it (predictions arrive at 10 Hz, graphs need 1 Hz).
 */
export class Ring {
  private readonly buf: Float64Array;
  private readonly stride: number;
  private head = 0; // next write slot
  size = 0;

  constructor(
    readonly capacity: number,
    readonly width: number,
    readonly bucketS = 1,
  ) {
    this.stride = width + 1;
    this.buf = new Float64Array(capacity * this.stride);
  }

  push(tS: number, values: number[]): void {
    const bucket = Math.floor(tS / this.bucketS) * this.bucketS;
    let slot = this.head;
    const last = (this.head - 1 + this.capacity) % this.capacity;
    if (this.size > 0 && this.buf[last * this.stride] >= bucket) {
      // same bucket (or slightly out of order): overwrite the newest sample
      if (this.buf[last * this.stride] > bucket) return;
      slot = last;
    } else {
      this.head = (this.head + 1) % this.capacity;
      this.size = Math.min(this.size + 1, this.capacity);
    }
    const o = slot * this.stride;
    this.buf[o] = bucket;
    for (let i = 0; i < this.width; i++) this.buf[o + 1 + i] = values[i] ?? NaN;
  }

  /** Columns oldest-first: [t, v0, v1, ...]. */
  columns(): number[][] {
    const out: number[][] = Array.from({ length: this.stride }, () => new Array<number>(this.size));
    const start = (this.head - this.size + this.capacity) % this.capacity;
    for (let n = 0; n < this.size; n++) {
      const o = ((start + n) % this.capacity) * this.stride;
      for (let c = 0; c < this.stride; c++) out[c][n] = this.buf[o + c];
    }
    return out;
  }

  latest(): number[] | undefined {
    if (!this.size) return undefined;
    const o = ((this.head - 1 + this.capacity) % this.capacity) * this.stride;
    return Array.from(this.buf.subarray(o, o + this.stride));
  }
}
