// A button with a small panel under it. A touch anywhere else, or Escape, puts
// the panel away.
import { useEffect, useRef, type ReactNode } from 'react';
import { focusedByPointer, useUi, type PopoverId } from './hooks';

interface Props {
  id: PopoverId;
  label: string;
  title: string;
  className: string;
  button: ReactNode;
  children: ReactNode;
}

export function Popover({ id, label, title, className, button, children }: Props) {
  const open = useUi((s) => s.popover === id);
  const root = useRef<HTMLDivElement>(null);
  const trigger = useRef<HTMLButtonElement>(null);

  useEffect(() => {
    if (!open) return;
    const away = (e: PointerEvent) => {
      const target = e.target as Element;
      if (root.current?.contains(target)) return;
      useUi.getState().setPopover(null);
      // A touch on the engine only closes the panel; it doesn't also pick a part.
      if (target instanceof HTMLCanvasElement) e.stopPropagation();
    };
    window.addEventListener('pointerdown', away, true);
    return () => window.removeEventListener('pointerdown', away, true);
  }, [open]);

  return (
    <div
      ref={root}
      className="popover"
      onKeyDown={(e) => {
        if (e.key !== 'Escape' || !open || e.defaultPrevented) return;
        e.preventDefault();
        useUi.getState().setPopover(null);
        // Back to the button for someone using the keyboard; no ring for a mouse.
        if (focusedByPointer()) (e.target as HTMLElement).blur();
        else trigger.current?.focus();
      }}
    >
      <button
        ref={trigger}
        type="button"
        className={className}
        aria-label={label}
        title={title}
        aria-expanded={open}
        onClick={() => {
          useUi.getState().setSheet(false);
          useUi.getState().setPopover(open ? null : id);
        }}
      >
        {button}
      </button>
      {open && (
        <div className={`panel ${id}`} role="dialog" aria-label={label} data-covers>
          {children}
        </div>
      )}
    </div>
  );
}
