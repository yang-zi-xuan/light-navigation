// 浏览器单调时钟上的 1 s 滑动窗口，独立统计收帧、场景提交与渲染。
export class FrameRate {
  private times: number[] = [];
  count = 0;

  mark(now: number) {
    this.count++;
    this.times.push(now);
    if (this.times.length > 256) this.times.shift();
    return this.hz(now);
  }

  hz(now: number) {
    while (this.times.length && this.times[0] <= now - 1000) this.times.shift();
    return this.times.length;
  }
}
