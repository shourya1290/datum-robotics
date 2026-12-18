export function createDatumWordmark(subtitle: string): string {
  return `
    <span class="datum-mark">
      <svg width="20" height="20" viewBox="0 0 24 24" fill="none" aria-hidden="true">
        <path d="M4 19L12 5L20 19H4Z" stroke="currentColor" stroke-width="1.5" stroke-linejoin="round"/>
        <circle cx="12" cy="14.5" r="2" fill="#D9501E"/>
        <path d="M2 19H22" stroke="currentColor" stroke-width="1.5" stroke-linecap="round"/>
      </svg>
      <span class="datum-title">DATUM</span>
      <span class="datum-sub">${subtitle}</span>
    </span>
  `.trim();
}

export const FAVICON_SVG_DATA_URI =
  'data:image/svg+xml,' +
  encodeURIComponent(
    '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 24 24" fill="none">' +
      '<rect width="24" height="24" rx="3" fill="#F2EEE6"/>' +
      '<path d="M4 19L12 5L20 19H4Z" stroke="#22252A" stroke-width="1.75" stroke-linejoin="round"/>' +
      '<circle cx="12" cy="14.5" r="2.2" fill="#D9501E"/>' +
    '</svg>',
  );
