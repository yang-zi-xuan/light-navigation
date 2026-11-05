import { expect, it } from 'vitest';
import { ClockSync } from './clockSync';
import { displayAge } from './displayAge';
import { DisplayBuffer } from './displayBuffer';

it('uses the lowest RTT clock offset and includes queued transport age exactly once', () => {
  const clock = new ClockSync();
  clock.sample(1000, 1020, 11.01);
  clock.sample(2000, 2200, 12.2);
  expect(clock.offsetMs).toBe(10000);
  expect(clock.uncertaintyMs).toBe(10);
  const buffer = new DisplayBuffer();
  buffer.ingest(
    {
      kind: 'display',
      topic: '/cloud',
      type: 'sensor_msgs/msg/PointCloud2',
      frame: 'map',
      received_at: 10,
      age_seconds: clock.age(6000, 10, 0.01),
      message: { width: 1, height: 1 },
    },
    6000,
  );
  const data = buffer.flush().get('/cloud')!;
  expect(data.age_seconds).toBe(6);
  expect(displayAge(data, 6500)).toBe(6.5);
});
