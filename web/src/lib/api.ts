import type {
  ApiMeta,
  ScenarioCatalog,
  ScenarioManifest,
  ScenarioSummary,
} from '../types';

export class ApiError extends Error {
  readonly status: number | null;

  constructor(message: string, status: number | null = null) {
    super(message);
    this.name = 'ApiError';
    this.status = status;
  }
}

async function getJson<T>(path: string, signal?: AbortSignal): Promise<T> {
  let response: Response;
  try {
    response = await fetch(path, {
      signal,
      cache: 'no-store',
      headers: { Accept: 'application/json' },
    });
  } catch (error) {
    if (signal?.aborted) throw error;
    throw new ApiError(`Network unreachable while requesting ${path}`, null);
  }

  if (!response.ok) {
    throw new ApiError(`${path} responded ${response.status} ${response.statusText}`.trim(), response.status);
  }

  try {
    return (await response.json()) as T;
  } catch {
    throw new ApiError(`${path} returned invalid JSON`, response.status);
  }
}

export async function fetchCatalog(signal?: AbortSignal): Promise<ScenarioSummary[]> {
  const payload = await getJson<ScenarioCatalog>('/api/scenarios', signal);
  if (!payload || !Array.isArray(payload.scenarios) || payload.scenarios.length === 0) {
    throw new ApiError('Scenario catalog is empty or malformed', 200);
  }
  return payload.scenarios.filter(
    (entry): entry is ScenarioSummary =>
      !!entry && typeof entry.id === 'string' && typeof entry.title === 'string',
  );
}

export async function fetchMeta(signal?: AbortSignal): Promise<ApiMeta | null> {
  try {
    return await getJson<ApiMeta>('/api/meta', signal);
  } catch {
    // /api/meta is supplementary; the console can boot from /api/scenarios alone.
    return null;
  }
}

export async function fetchManifest(id: string, signal?: AbortSignal): Promise<ScenarioManifest> {
  const payload = await getJson<ScenarioManifest>(
    `/api/scenarios/${encodeURIComponent(id)}`,
    signal,
  );
  if (!payload || payload.id !== id || !Array.isArray(payload.robots)) {
    throw new ApiError(`Manifest for "${id}" is malformed`, 200);
  }
  return payload;
}

export function describeError(error: unknown): string {
  if (error instanceof ApiError) return error.message;
  if (error instanceof Error) return error.message;
  return String(error);
}
