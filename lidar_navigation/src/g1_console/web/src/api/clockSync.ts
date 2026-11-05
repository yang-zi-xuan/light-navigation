// 用最短 RTT 样本校准浏览器与网关的单调时钟，避免将传输积压当作新样本。
export class ClockSync {
  offsetMs = 0;
  uncertaintyMs = Infinity;

  sample(startMs: number, endMs: number, serverSeconds: number) {
    const uncertainty = Math.max(0, endMs - startMs) / 2;
    if (uncertainty <= this.uncertaintyMs) {
      this.offsetMs = serverSeconds * 1000 - (startMs + endMs) / 2;
      this.uncertaintyMs = uncertainty;
    }
  }

  age(nowMs: number, receivedSeconds: number, serverAge = 0) {
    return Math.max(serverAge, (nowMs + this.offsetMs) / 1000 - receivedSeconds, 0);
  }
}
