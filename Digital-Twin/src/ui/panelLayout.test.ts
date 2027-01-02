import { describe, expect, it } from 'vitest';
import {
  clampExplorerWidth,
  clampInspectorWidth,
  clampMotionHeight,
  clampPanelLayoutForViewport,
  DEFAULT_EXPLORER_WIDTH,
  DEFAULT_INSPECTOR_WIDTH,
  DEFAULT_PANEL_LAYOUT,
  loadPanelLayout,
  MAX_EXPLORER_WIDTH,
  MAX_INSPECTOR_WIDTH,
  MIN_EXPLORER_WIDTH,
  MIN_INSPECTOR_WIDTH,
  MIN_MOTION_HEIGHT,
  MIN_VIEWPORT_HEIGHT,
  MIN_VIEWPORT_WIDTH,
  PANEL_LAYOUT_STORAGE_KEY,
  savePanelLayout,
  TOOLBAR_HEIGHT,
  type StorageLike,
} from './panelLayout';

function createMemoryStorage(initial: Record<string, string> = {}): StorageLike {
  const map = new Map<string, string>(Object.entries(initial));
  return {
    getItem: (key) => map.get(key) ?? null,
    setItem: (key, value) => {
      map.set(key, value);
    },
  };
}

describe('panelLayout', () => {
  it('clamps explorer width within min, max, and viewport bounds', () => {
    expect(clampExplorerWidth(50, 1440, true, 272)).toBe(MIN_EXPLORER_WIDTH);
    expect(clampExplorerWidth(900, 1440, true, 272)).toBe(MAX_EXPLORER_WIDTH);
    expect(clampExplorerWidth(312.6, 1440, true, 272)).toBe(313);
    // Tight window with inspector open: 900 - 260 - 272 = 368
    expect(clampExplorerWidth(480, 900, true, 272)).toBe(368);
    // Tight window with inspector closed: 900 - 260 = 640 -> capped at MAX_EXPLORER_WIDTH
    expect(clampExplorerWidth(600, 900, false, 272)).toBe(MAX_EXPLORER_WIDTH);
    // Extremely tight window still respects MIN_EXPLORER_WIDTH
    expect(clampExplorerWidth(300, 400, true, 272)).toBe(MIN_EXPLORER_WIDTH);
  });

  it('clamps inspector width within min, max, and viewport bounds', () => {
    expect(clampInspectorWidth(100, 1440, true, 248)).toBe(MIN_INSPECTOR_WIDTH);
    expect(clampInspectorWidth(900, 1440, true, 248)).toBe(MAX_INSPECTOR_WIDTH);
    expect(clampInspectorWidth(288.4, 1440, true, 248)).toBe(288);
    // Tight window with explorer open: 900 - 260 - 248 = 392
    expect(clampInspectorWidth(500, 900, true, 248)).toBe(392);
    // Inspector open alone: 600 - 260 = 340
    expect(clampInspectorWidth(500, 600, false, 248)).toBe(340);
  });

  it('clamps motion height within min and viewport bounds', () => {
    expect(clampMotionHeight(30, 900)).toBe(MIN_MOTION_HEIGHT);
    expect(clampMotionHeight(800, 900)).toBe(900 - TOOLBAR_HEIGHT - MIN_VIEWPORT_HEIGHT);
    expect(clampMotionHeight(245.7, 900)).toBe(246);
    // Very short window falls back to MIN_MOTION_HEIGHT
    expect(clampMotionHeight(300, 200)).toBe(MIN_MOTION_HEIGHT);
  });

  it('shrinks sidebars cleanly when both are open on narrow screens', () => {
    const layout = {
      explorerWidth: 420,
      inspectorWidth: 460,
      motionHeight: 500,
    };
    const clamped = clampPanelLayoutForViewport(layout, {
      width: 900,
      height: 600,
      explorerOpen: true,
      inspectorOpen: true,
    });
    expect(clamped.explorerWidth + clamped.inspectorWidth).toBeLessThanOrEqual(
      900 - MIN_VIEWPORT_WIDTH,
    );
    expect(clamped.explorerWidth).toBeGreaterThanOrEqual(MIN_EXPLORER_WIDTH);
    expect(clamped.inspectorWidth).toBeGreaterThanOrEqual(MIN_INSPECTOR_WIDTH);
    expect(clamped.motionHeight).toBe(600 - TOOLBAR_HEIGHT - MIN_VIEWPORT_HEIGHT);
  });

  it('splits proportionally when total available width is below sum of minimums', () => {
    const clamped = clampPanelLayoutForViewport(
      { explorerWidth: 300, inspectorWidth: 300, motionHeight: null },
      { width: 520, height: 800, explorerOpen: true, inspectorOpen: true },
    );
    expect(clamped.explorerWidth + clamped.inspectorWidth).toBe(520 - MIN_VIEWPORT_WIDTH);
    expect(clamped.motionHeight).toBeNull();
  });

  it('preserves null motionHeight and ignores closed sidebar in clamping', () => {
    const clamped = clampPanelLayoutForViewport(
      { explorerWidth: 400, inspectorWidth: 400, motionHeight: null },
      { width: 700, height: 800, explorerOpen: true, inspectorOpen: false },
    );
    expect(clamped.explorerWidth).toBe(400);
    expect(clamped.motionHeight).toBeNull();
  });

  it('round-trips valid layout via storage and falls back on malformed JSON', () => {
    const storage = createMemoryStorage();
    expect(loadPanelLayout(storage)).toEqual(DEFAULT_PANEL_LAYOUT);

    savePanelLayout({ explorerWidth: 320, inspectorWidth: 340, motionHeight: 260 }, storage);
    expect(loadPanelLayout(storage)).toEqual({
      explorerWidth: 320,
      inspectorWidth: 340,
      motionHeight: 260,
    });

    savePanelLayout({ explorerWidth: 280, inspectorWidth: 300, motionHeight: null }, storage);
    expect(loadPanelLayout(storage)).toEqual({
      explorerWidth: 280,
      inspectorWidth: 300,
      motionHeight: null,
    });

    const broken = createMemoryStorage({ [PANEL_LAYOUT_STORAGE_KEY]: '{bad json' });
    expect(loadPanelLayout(broken)).toEqual(DEFAULT_PANEL_LAYOUT);

    const partial = createMemoryStorage({
      [PANEL_LAYOUT_STORAGE_KEY]: JSON.stringify({ explorerWidth: 'nope', inspectorWidth: null }),
    });
    expect(loadPanelLayout(partial)).toEqual({
      explorerWidth: DEFAULT_EXPLORER_WIDTH,
      inspectorWidth: DEFAULT_INSPECTOR_WIDTH,
      motionHeight: null,
    });
  });
});
