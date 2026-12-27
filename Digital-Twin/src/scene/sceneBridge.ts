import type { SceneManager } from './SceneManager';

let activeManager: SceneManager | null = null;

export function registerSceneManager(manager: SceneManager | null): void {
  activeManager = manager;
}

export function getSceneManager(): SceneManager | null {
  return activeManager;
}
