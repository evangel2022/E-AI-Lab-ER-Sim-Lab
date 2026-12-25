/** Scenario routing lives in the URL hash: #/home, #/warehouse, #/arena. */

export function readScenarioHash(): string | null {
  if (typeof window === 'undefined') return null;
  const raw = window.location.hash.replace(/^#\/?/, '').trim();
  if (!raw) return null;
  try {
    const decoded = decodeURIComponent(raw);
    return /^[a-z0-9_-]+$/i.test(decoded) ? decoded : null;
  } catch {
    return null;
  }
}

export function writeScenarioHash(id: string): void {
  if (typeof window === 'undefined') return;
  const next = `#/${encodeURIComponent(id)}`;
  if (window.location.hash === next) return;
  try {
    window.history.replaceState(null, '', next);
  } catch {
    window.location.hash = next;
  }
}
