export function createWorld() {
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
