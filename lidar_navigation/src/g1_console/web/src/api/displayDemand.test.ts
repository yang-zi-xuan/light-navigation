import { expect, it } from 'vitest';
import { displayDemand } from './displayDemand';
import type { Config } from './types';

const config = {
  layers: [
    { id: 'map', view: 'map' },
    { id: 'dynamic_obstacles', view: 'map' },
    { id: 'static_history_obstacles', view: 'map' },
    { id: 'forward_controller_status', view: 'map' },
    { id: 'relative_goal_result', view: 'map' },
  ],
} as Config;

it('requests only visible layers and the navigation panel data actually on screen', () => {
  expect(displayDemand(config, new Set(['map']), true)).toEqual([
    'map',
    'forward_controller_status',
    'relative_goal_result',
  ]);
  expect(displayDemand(config, new Set(['map']), false)).toEqual([]);
  expect(displayDemand(undefined, new Set(), true)).toEqual([]);
});

it('releases the projected obstacle stream while keeping the visible map and panel data', () => {
  expect(
    displayDemand(config, new Set(['map', 'dynamic_obstacles', 'static_history_obstacles']), true),
  ).toEqual([
    'map',
    'dynamic_obstacles',
    'static_history_obstacles',
    'forward_controller_status',
    'relative_goal_result',
  ]);
  expect(displayDemand(config, new Set(['map']), true)).not.toContain('dynamic_obstacles');
  expect(displayDemand(config, new Set(['map']), true)).not.toContain('static_history_obstacles');
  expect(displayDemand(config, new Set(['map', 'dynamic_obstacles']), false)).toEqual([]);
});
