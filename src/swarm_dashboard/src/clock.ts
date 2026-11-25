// HUD estimate of the sim clock, built only from what the drones publish (no simulator topic): the newest publication_time seen,
// advanced by wall time since it arrived. If every feed stops, ages keep growing, so data goes stale instead of looking fresh.
export const CLOCK_RESET_S = 30; // [ENG] a publication_time this far behind the estimate means the sim restarted

export class ClockEstimator {
  private anchorS = 0;
  private anchorWallMs = 0;
  private seen = false;
  constructor(private wallMs: () => number = () => performance.now()) {}
  observe(publicationS: number): void {
    if (!Number.isFinite(publicationS) || publicationS <= 0) return;
    if (this.seen && publicationS <= this.anchorS && publicationS > this.now() - CLOCK_RESET_S) return;
    this.anchorS = publicationS; this.anchorWallMs = this.wallMs(); this.seen = true;
  }
  now(): number { return this.seen ? this.anchorS + (this.wallMs() - this.anchorWallMs) / 1000 : 0; }
}
