const SVG_OPEN =
  '<svg width="18" height="18" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.5" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true">';
const SVG_CLOSE = '</svg>';

export const ICONS = {
  collapse: `${SVG_OPEN}<path d="M15 18l-6-6 6-6"/>${SVG_CLOSE}`,
  expand: `${SVG_OPEN}<path d="M9 18l6-6-6-6"/>${SVG_CLOSE}`,
  math: `${SVG_OPEN}<path d="M4 7h6M7 4v6M14 7h6M4 17h6M14 15l6 4M20 15l-6 4"/>${SVG_CLOSE}`,
  sun: `${SVG_OPEN}<circle cx="12" cy="12" r="4"/><path d="M12 2v2M12 20v2M4.93 4.93l1.41 1.41M17.66 17.66l1.41 1.41M2 12h2M20 12h2M4.93 19.07l1.41-1.41M17.66 6.34l1.41-1.41"/>${SVG_CLOSE}`,
  moon: `${SVG_OPEN}<path d="M21 12.79A9 9 0 1 1 11.21 3 7 7 0 0 0 21 12.79z"/>${SVG_CLOSE}`,
  play: `${SVG_OPEN}<polygon points="6 4 20 12 6 20 6 4"/>${SVG_CLOSE}`,
  pause: `${SVG_OPEN}<rect x="6" y="4" width="4" height="16"/><rect x="14" y="4" width="4" height="16"/>${SVG_CLOSE}`,
  reset: `${SVG_OPEN}<path d="M3 12a9 9 0 1 0 3-6.7L3 8"/><path d="M3 3v5h5"/>${SVG_CLOSE}`,
  link: `${SVG_OPEN}<path d="M10 13a5 5 0 0 0 7.54.54l3-3a5 5 0 0 0-7.07-7.07l-1.72 1.71"/><path d="M14 11a5 5 0 0 0-7.54-.54l-3 3a5 5 0 0 0 7.07 7.07l1.71-1.71"/>${SVG_CLOSE}`,
  ok: `${SVG_OPEN}<circle cx="12" cy="12" r="9"/><path d="M9 12l2 2 4-4"/>${SVG_CLOSE}`,
  warn: `${SVG_OPEN}<path d="M12 3L2 20h20L12 3z"/><path d="M12 9v5M12 17h.01"/>${SVG_CLOSE}`,
} as const;
