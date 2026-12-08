const PATHS = {
  search: 'M7.5 13a5.5 5.5 0 1 0 0-11 5.5 5.5 0 0 0 0 11Zm4-1.5L14 14',
  close: 'M4 4l8 8M12 4l-8 8',
  prev: 'M10 3.5 5.5 8l4.5 4.5',
  next: 'M6 3.5 10.5 8 6 12.5',
};

const SOLID = {
  play: 'M5 3.2v9.6L13 8Z',
  reverse: 'M11 3.2v9.6L3 8Z',
  pause: 'M4.5 3h2.4v10H4.5zM9.1 3h2.4v10H9.1z',
};

export function Icon({ name }: { name: keyof typeof PATHS | keyof typeof SOLID }) {
  return (
    <svg viewBox="0 0 16 16" width="16" height="16" aria-hidden="true">
      {name in SOLID ? (
        <path d={SOLID[name as keyof typeof SOLID]} fill="currentColor" />
      ) : (
        <path d={PATHS[name as keyof typeof PATHS]} fill="none" stroke="currentColor" strokeWidth="1.5" strokeLinecap="round" strokeLinejoin="round" />
      )}
    </svg>
  );
}
