const box = (id, x, y, w, d, h = 0.4) => ({ id, kind: 'box', label: 'Cardboard box', x, y, w, d, h });
const divider = (id, x, y, w, d) => ({ id, kind: 'box', label: 'Divider', x, y, w, d, h: 0.5 });
const pillar = (id, x, y) => ({ id, kind: 'cylinder', label: 'Pillar', x, y, r: 0.12, h: 1.2 });
/** Four legs of 4 cm, `s` metres apart. */
const chair = (id, x, y, s = 0.4) => [[-1, -1], [1, -1], [-1, 1], [1, 1]].map(([a, b], i) =>
  ({ id: `${id}-leg-${i + 1}`, kind: 'cylinder', label: 'Chair', x: x + (a * s) / 2, y: y + (b * s) / 2, r: 0.02, h: 0.45 }));

/**
 * Rooms of 5 x 4 m to test in, each with one thing that makes it hard, and a place to drive to that
 * can be reached. `living` is the room the simulator starts with.
 */
export const ROOMS = Object.freeze({
  living: { label: 'Living room', goal: { x: 3.4, y: 1.4 } },
  open: { label: 'Open floor', goal: { x: 3.2, y: 2.0 }, things: () => [box('b1', 4.3, 0.6, 0.4, 0.4), box('b2', 4.2, 3.4, 0.5, 0.4)] },
  door: { label: 'Door', goal: { x: 3.4, y: 2.3 }, things: () => [divider('d1', 2.2, 0.95, 0.08, 1.8), divider('d2', 2.2, 3.3, 0.08, 1.3)] },
  corridor: { label: 'Corridor', goal: { x: 3.4, y: 2.0 }, things: () => [divider('c1', 2.3, 1.5, 3.6, 0.08), divider('c2', 2.3, 2.5, 3.6, 0.08)] },
  gap: { label: 'Narrow gap', goal: { x: 3.2, y: 2.0 }, things: () => [box('g1', 2.0, 1.4, 0.5, 0.6), box('g2', 2.0, 2.6, 0.5, 0.6)] },
  chairs: { label: 'Chairs', goal: { x: 3.4, y: 2.0 }, things: () => [...chair('ch1', 1.95, 2.05), ...chair('ch2', 2.6, 1.2)] },
  twoboxes: { label: 'Two boxes', goal: { x: 3.4, y: 2.0 }, things: () => [box('t1', 1.7, 1.85, 0.3, 0.5), box('t2', 2.8, 2.2, 0.3, 0.5)] },
  corner: { label: 'Around a corner', goal: { x: 2.7, y: 3.2 }, things: () => [divider('k1', 1.55, 2.7, 1.2, 0.08), box('k2', 3.6, 2.0, 0.4, 0.8)] },
  pillars: { label: 'Pillars', goal: { x: 3.45, y: 2.1 }, things: () => [pillar('p1', 1.6, 2.1), pillar('p2', 2.3, 1.5), pillar('p3', 2.5, 2.5), pillar('p4', 3.1, 1.9)] },
  clutter: { label: 'Clutter', goal: { x: 3.45, y: 2.45 }, things: () => [box('u1', 1.6, 1.3, 0.3, 0.3), box('u2', 2.0, 2.3, 0.25, 0.35), box('u3', 2.9, 1.7, 0.35, 0.25), box('u4', 3.1, 3.0, 0.3, 0.4), ...chair('u5', 1.4, 3.1)] },
  pocket: { label: 'Dead end', goal: { x: 3.4, y: 2.0 }, things: () => [divider('o1', 2.4, 2.0, 0.08, 1.2), divider('o2', 2.0, 2.6, 0.8, 0.08), divider('o3', 2.0, 1.4, 0.8, 0.08)] },
});

const WALLS = ['wall-s', 'wall-n', 'wall-w', 'wall-e'];

export function createWorld(room = 'living') {
  const { goal, things } = ROOMS[room];
  const world = livingRoom();
  if (things) world.obstacles = [...world.obstacles.filter((o) => WALLS.includes(o.id)), ...things()];
  return { ...world, room, goal: { ...goal } };
}

function livingRoom() {
  return {
    width: 5,
    depth: 4,
    start: { x: 0.7, y: 2.0, theta: 0 },
    obstacles: [
      { id: 'wall-s', kind: 'box', label: 'South wall', x: 2.5, y: 0.025, w: 5.0, d: 0.05, h: 0.5 },
      { id: 'wall-n', kind: 'box', label: 'North wall', x: 2.5, y: 3.975, w: 5.0, d: 0.05, h: 0.5 },
      { id: 'wall-w', kind: 'box', label: 'West wall', x: 0.025, y: 2.0, w: 0.05, d: 3.9, h: 0.5 },
      { id: 'wall-e', kind: 'box', label: 'East wall', x: 4.975, y: 2.0, w: 0.05, d: 3.9, h: 0.5 },

      { id: 'table', kind: 'box', label: 'Table', x: 1.8, y: 3.25, w: 1.1, d: 0.65, h: 0.75 },
      { id: 'box-1', kind: 'box', label: 'Cardboard box', x: 1.1, y: 0.65, w: 0.45, d: 0.4, h: 0.35 },
      { id: 'box-2', kind: 'box', label: 'Cardboard box', x: 4.35, y: 3.35, w: 0.4, d: 0.4, h: 0.45 },

      { id: 'chair-leg-1', kind: 'cylinder', label: 'Chair', x: 2.02, y: 0.67, r: 0.02, h: 0.45 },
      { id: 'chair-leg-2', kind: 'cylinder', label: 'Chair', x: 2.38, y: 0.67, r: 0.02, h: 0.45 },
      { id: 'chair-leg-3', kind: 'cylinder', label: 'Chair', x: 2.02, y: 1.03, r: 0.02, h: 0.45 },
      { id: 'chair-leg-4', kind: 'cylinder', label: 'Chair', x: 2.38, y: 1.03, r: 0.02, h: 0.45 },

      { id: 'pillar', kind: 'cylinder', label: 'Pillar', x: 3.1, y: 3.2, r: 0.16, h: 1.5 },

      { id: 'passage-a', kind: 'box', label: 'Passage box', x: 3.6, y: 0.85, w: 0.5, d: 0.5, h: 0.4 },
      { id: 'passage-b', kind: 'box', label: 'Passage box', x: 3.6, y: 1.95, w: 0.5, d: 0.5, h: 0.4 },
    ],
  };
}
