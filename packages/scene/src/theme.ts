export type ThemeMode = 'light' | 'dark';

export interface ThemeTokens {
  readonly bg: string;
  readonly panel: string;
  readonly border: string;
  readonly text: string;
  readonly muted: string;
  readonly signal: string;
  readonly amber: string;
  readonly red: string;
  readonly gridMinor: string;
  readonly gridMajor: string;
  readonly outline: string;
}

export const THEMES: Record<ThemeMode, ThemeTokens> = {
  light: {
    bg: '#F2EEE6',
    panel: '#EAE4D9',
    border: '#CFC8BA',
    text: '#22252A',
    muted: '#535861',
    signal: '#D9501E',
    amber: '#9C5B00',
    red: '#B82B2B',
    gridMinor: '#DED8CC',
    gridMajor: '#BEB6A6',
    outline: '#22252A',
  },
  dark: {
    bg: '#0F141C',
    panel: '#151C27',
    border: '#273244',
    text: '#E4E8EE',
    muted: '#9AA5B5',
    signal: '#D9501E',
    amber: '#E0961F',
    red: '#E04848',
    gridMinor: '#192230',
    gridMajor: '#2A374C',
    outline: '#0A0E14',
  },
};

export function applyTheme(mode: ThemeMode): ThemeTokens {
  const tokens = THEMES[mode];
  if (typeof document !== 'undefined') {
    const root = document.documentElement;
    root.dataset['theme'] = mode;
    root.style.setProperty('--bg', tokens.bg);
    root.style.setProperty('--panel', tokens.panel);
    root.style.setProperty('--border', tokens.border);
    root.style.setProperty('--text', tokens.text);
    root.style.setProperty('--muted', tokens.muted);
    root.style.setProperty('--signal', tokens.signal);
    root.style.setProperty('--amber', tokens.amber);
    root.style.setProperty('--red', tokens.red);
  }
  return tokens;
}
