import { useEffect, useRef, useState } from 'react';

export interface ResizeHandleProps {
  orientation: 'vertical' | 'horizontal';
  edge: 'left-panel' | 'right-panel' | 'bottom-panel';
  ariaLabel: string;
  title?: string;
  onDragStart: () => number;
  onDragDelta: (startSize: number, deltaPx: number) => void;
  onDragEnd: () => void;
  onReset: () => void;
  onStep?: (stepPx: number) => void;
}

export function ResizeHandle({
  orientation,
  edge,
  ariaLabel,
  title,
  onDragStart,
  onDragDelta,
  onDragEnd,
  onReset,
  onStep,
}: ResizeHandleProps) {
  const [dragging, setDragging] = useState(false);
  const cleanupRef = useRef<(() => void) | null>(null);

  useEffect(() => {
    return () => {
      cleanupRef.current?.();
      cleanupRef.current = null;
    };
  }, []);

  const handlePointerDown = (e: React.PointerEvent<HTMLDivElement>) => {
    if (e.button !== 0) return;
    e.preventDefault();
    e.stopPropagation();

    cleanupRef.current?.();

    const startCoord = orientation === 'vertical' ? e.clientX : e.clientY;
    const startSize = onDragStart();
    const bodyClass = orientation === 'vertical' ? 'is-resizing-col' : 'is-resizing-row';

    setDragging(true);
    document.body.classList.add(bodyClass);

    const onPointerMove = (moveEvent: PointerEvent) => {
      const currentCoord = orientation === 'vertical' ? moveEvent.clientX : moveEvent.clientY;
      onDragDelta(startSize, currentCoord - startCoord);
    };

    const finishDrag = () => {
      window.removeEventListener('pointermove', onPointerMove);
      window.removeEventListener('pointerup', finishDrag);
      window.removeEventListener('pointercancel', finishDrag);
      document.body.classList.remove(bodyClass);
      setDragging(false);
      cleanupRef.current = null;
      onDragEnd();
    };

    cleanupRef.current = () => {
      window.removeEventListener('pointermove', onPointerMove);
      window.removeEventListener('pointerup', finishDrag);
      window.removeEventListener('pointercancel', finishDrag);
      document.body.classList.remove(bodyClass);
    };

    window.addEventListener('pointermove', onPointerMove);
    window.addEventListener('pointerup', finishDrag);
    window.addEventListener('pointercancel', finishDrag);
  };

  const handleKeyDown = (e: React.KeyboardEvent<HTMLDivElement>) => {
    if (e.key === 'Home') {
      e.preventDefault();
      onReset();
      return;
    }
    if (!onStep) return;
    const step = e.shiftKey ? 48 : 16;
    if (orientation === 'vertical') {
      if (e.key === 'ArrowLeft') {
        e.preventDefault();
        onStep(-step);
      } else if (e.key === 'ArrowRight') {
        e.preventDefault();
        onStep(step);
      }
    } else {
      if (e.key === 'ArrowUp') {
        e.preventDefault();
        onStep(-step);
      } else if (e.key === 'ArrowDown') {
        e.preventDefault();
        onStep(step);
      }
    }
  };

  return (
    <div
      role="separator"
      aria-orientation={orientation}
      aria-label={ariaLabel}
      title={title}
      tabIndex={0}
      data-resize-handle={edge}
      className={`resize-handle resize-handle-${orientation} resize-handle-${edge}${
        dragging ? ' is-dragging' : ''
      }`}
      onPointerDown={handlePointerDown}
      onDoubleClick={onReset}
      onKeyDown={handleKeyDown}
    />
  );
}
