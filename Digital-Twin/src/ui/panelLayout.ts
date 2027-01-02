export const PANEL_LAYOUT_STORAGE_KEY = 'digital_twin.panel_layout.v1';

export const DEFAULT_EXPLORER_WIDTH = 248;
export const MIN_EXPLORER_WIDTH = 160;
export const MAX_EXPLORER_WIDTH = 520;

export const DEFAULT_INSPECTOR_WIDTH = 272;
export const MIN_INSPECTOR_WIDTH = 200;
export const MAX_INSPECTOR_WIDTH = 560;

export const MIN_MOTION_HEIGHT = 88;

export const MIN_VIEWPORT_WIDTH = 260;
export const MIN_VIEWPORT_HEIGHT = 140;
export const TOOLBAR_HEIGHT = 40;

export interface PanelLayoutSizes {
  explorerWidth: number;
  inspectorWidth: number;
  motionHeight: number | null;
}

export interface ViewportClampContext {
  width: number;
  height: number;
  explorerOpen: boolean;
  inspectorOpen: boolean;
}

export interface StorageLike {
  getItem(key: string): string | null;
  setItem(key: string, value: string): void;
}

export const DEFAULT_PANEL_LAYOUT: PanelLayoutSizes = {
  explorerWidth: DEFAULT_EXPLORER_WIDTH,
  inspectorWidth: DEFAULT_INSPECTOR_WIDTH,
  motionHeight: null,
};

function clampInt(value: number, min: number, max: number): number {
  const safeMax = Math.max(min, max);
  return Math.round(Math.max(min, Math.min(safeMax, value)));
}

export function clampExplorerWidth(
  desired: number,
  windowWidth: number,
  inspectorOpen: boolean,
  inspectorWidth: number,
): number {
  const available = windowWidth - MIN_VIEWPORT_WIDTH - (inspectorOpen ? inspectorWidth : 0);
  const maxWidth = Math.max(MIN_EXPLORER_WIDTH, Math.min(MAX_EXPLORER_WIDTH, available));
  return clampInt(desired, MIN_EXPLORER_WIDTH, maxWidth);
}

export function clampInspectorWidth(
  desired: number,
  windowWidth: number,
  explorerOpen: boolean,
  explorerWidth: number,
): number {
  const available = windowWidth - MIN_VIEWPORT_WIDTH - (explorerOpen ? explorerWidth : 0);
  const maxWidth = Math.max(MIN_INSPECTOR_WIDTH, Math.min(MAX_INSPECTOR_WIDTH, available));
  return clampInt(desired, MIN_INSPECTOR_WIDTH, maxWidth);
}

export function clampMotionHeight(desired: number, windowHeight: number): number {
  const maxHeight = Math.max(MIN_MOTION_HEIGHT, windowHeight - TOOLBAR_HEIGHT - MIN_VIEWPORT_HEIGHT);
  return clampInt(desired, MIN_MOTION_HEIGHT, maxHeight);
}

export function clampPanelLayoutForViewport(
  layout: PanelLayoutSizes,
  ctx: ViewportClampContext,
): PanelLayoutSizes {
  let explorerWidth = Math.round(Math.max(MIN_EXPLORER_WIDTH, Math.min(MAX_EXPLORER_WIDTH, layout.explorerWidth)));
  let inspectorWidth = Math.round(Math.max(MIN_INSPECTOR_WIDTH, Math.min(MAX_INSPECTOR_WIDTH, layout.inspectorWidth)));

  const maxSidebarsTotal = Math.max(0, ctx.width - MIN_VIEWPORT_WIDTH);

  if (ctx.explorerOpen && ctx.inspectorOpen) {
    if (explorerWidth + inspectorWidth > maxSidebarsTotal) {
      const minSum = MIN_EXPLORER_WIDTH + MIN_INSPECTOR_WIDTH;
      if (maxSidebarsTotal <= minSum) {
        const expShare = MIN_EXPLORER_WIDTH / minSum;
        explorerWidth = Math.round(maxSidebarsTotal * expShare);
        inspectorWidth = Math.max(0, Math.round(maxSidebarsTotal - explorerWidth));
      } else {
        const excess = explorerWidth + inspectorWidth - maxSidebarsTotal;
        const expSlack = explorerWidth - MIN_EXPLORER_WIDTH;
        const inspSlack = inspectorWidth - MIN_INSPECTOR_WIDTH;
        const totalSlack = expSlack + inspSlack;
        if (totalSlack > 0) {
          const expReduce = Math.round((excess * expSlack) / totalSlack);
          const inspReduce = excess - expReduce;
          explorerWidth = Math.max(MIN_EXPLORER_WIDTH, explorerWidth - expReduce);
          inspectorWidth = Math.max(MIN_INSPECTOR_WIDTH, inspectorWidth - inspReduce);
          const remainder = explorerWidth + inspectorWidth - maxSidebarsTotal;
          if (remainder > 0) {
            const takeFromExp = Math.min(remainder, explorerWidth - MIN_EXPLORER_WIDTH);
            explorerWidth -= takeFromExp;
            inspectorWidth -= remainder - takeFromExp;
          }
        }
      }
    }
  } else if (ctx.explorerOpen) {
    explorerWidth = clampExplorerWidth(explorerWidth, ctx.width, false, 0);
  } else if (ctx.inspectorOpen) {
    inspectorWidth = clampInspectorWidth(inspectorWidth, ctx.width, false, 0);
  }

  const motionHeight =
    layout.motionHeight === null ? null : clampMotionHeight(layout.motionHeight, ctx.height);

  return {
    explorerWidth,
    inspectorWidth,
    motionHeight,
  };
}

function getDefaultStorage(): StorageLike | null {
  try {
    if (typeof window !== 'undefined' && window.localStorage) {
      return window.localStorage;
    }
  } catch {
    return null;
  }
  return null;
}

export function loadPanelLayout(storage: StorageLike | null = getDefaultStorage()): PanelLayoutSizes {
  if (!storage) return { ...DEFAULT_PANEL_LAYOUT };
  try {
    const raw = storage.getItem(PANEL_LAYOUT_STORAGE_KEY);
    if (!raw) return { ...DEFAULT_PANEL_LAYOUT };
    const parsed = JSON.parse(raw) as Partial<Record<keyof PanelLayoutSizes, unknown>>;
    if (!parsed || typeof parsed !== 'object') {
      return { ...DEFAULT_PANEL_LAYOUT };
    }
    const explorerWidth =
      typeof parsed.explorerWidth === 'number' && Number.isFinite(parsed.explorerWidth)
        ? Math.round(parsed.explorerWidth)
        : DEFAULT_EXPLORER_WIDTH;
    const inspectorWidth =
      typeof parsed.inspectorWidth === 'number' && Number.isFinite(parsed.inspectorWidth)
        ? Math.round(parsed.inspectorWidth)
        : DEFAULT_INSPECTOR_WIDTH;
    const motionHeight =
      parsed.motionHeight === null
        ? null
        : typeof parsed.motionHeight === 'number' && Number.isFinite(parsed.motionHeight)
          ? Math.round(parsed.motionHeight)
          : null;
    return {
      explorerWidth,
      inspectorWidth,
      motionHeight,
    };
  } catch {
    return { ...DEFAULT_PANEL_LAYOUT };
  }
}

export function savePanelLayout(
  layout: PanelLayoutSizes,
  storage: StorageLike | null = getDefaultStorage(),
): void {
  if (!storage) return;
  try {
    storage.setItem(PANEL_LAYOUT_STORAGE_KEY, JSON.stringify(layout));
  } catch {
    // Ignore storage quota or access errors
  }
}
