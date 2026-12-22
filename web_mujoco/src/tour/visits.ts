const storageKey = 'ur10-tour-v1';

export type Visit = 'completed' | 'skipped';

export function isFirstVisit(): boolean {
  try {
    return localStorage.getItem(storageKey) === null;
  } catch {
    return false;
  }
}

export function rememberVisit(visit: Visit) {
  try {
    localStorage.setItem(storageKey, visit);
  } catch {
    return;
  }
}
