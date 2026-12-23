const longestCatchUp = 0.05;
const busiest = 14;

export class Clock {
  paused = false;
  factor = 1;
  realTime = 1;
  private last: number | null = null;
  private owed = 0;
  private window = { wall: 0, simulated: 0 };

  reset() {
    this.paused = false;
    this.owed = 0;
  }

  tick(now: number, timestep: number, step: () => void) {
    const elapsed = this.last === null ? 0 : (now - this.last) / 1000;
    this.last = now;
    let simulated = 0;
    if (!this.paused) {
      this.owed = Math.min(this.owed + elapsed * this.factor, longestCatchUp * this.factor);
      while (this.owed >= timestep) {
        step();
        this.owed -= timestep;
        simulated += timestep;
        if (performance.now() - now > busiest) break;
      }
    }
    this.window.wall += elapsed;
    this.window.simulated += simulated;
    if (this.window.wall > 0.5) {
      this.realTime = this.window.simulated / this.window.wall;
      this.window = { wall: 0, simulated: 0 };
    }
  }
}
