import { expect, it } from 'vitest';
import { desiredTopics, type Layout } from './plotLayout';

it('releases topics used only by hidden curves while retaining explicitly watched topics', () => {
  const layout: Layout = {
    panels: [
      {
        id: 'p',
        mode: 'time',
        series: [
          { id: 'visible', topic: '/a', path: 'x', color: '#fff' },
          { id: 'hidden', topic: '/b', path: 'y', color: '#fff', hidden: true },
          { id: 'watched', topic: '/c', path: 'z', color: '#fff', hidden: true },
        ],
      },
    ],
    active: 'p',
    windowSeconds: 30,
    watching: ['/c'],
  };
  expect(desiredTopics(layout)).toEqual(['/a', '/c']);
});
