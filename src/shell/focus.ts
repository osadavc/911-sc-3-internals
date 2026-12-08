// Whether the focused control got its focus from a click or tap. A key pressed
// next should then act on the page, not on that control.
let pointing = false;
let byPointer = false;
addEventListener('pointerdown', () => (pointing = true), true);
addEventListener('keydown', () => (pointing = false), true);
addEventListener('focusin', () => (byPointer = pointing), true);

export const focusedByPointer = () => byPointer;
