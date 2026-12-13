/** Static example builds are an optional second store behind the browser's own cache.
 *  Keys come from the core. A missing site asset must never prevent a local build. */
import { coreIdentity } from '../core/wasm.js';
import type { SurfaceStore } from './surface-store.js';

interface Index {
  core: string;
  models: Record<string, string>;
  solutions?: Record<string, string>;
  surfaces: Record<string, string>;
}

export class Published {
  private index?: Promise<Index | undefined>;
  private current?: Index;

  constructor(private identity: string | undefined, private root = 'dist/examples/') {}

  private async load(): Promise<Index | undefined> {
    if (!this.identity) return;
    try {
      const response = await fetch(this.root + 'compiled.json', { signal: AbortSignal.timeout(5000) });
      if (!response.ok) return;
      const index: Index = await response.json();
      if (index.core === this.identity && index.models && index.surfaces) return this.current = index;
    } catch { /* development server, offline, or a deployment in progress */ }
  }

  private async asset(digest: string, suffix: string): Promise<Uint8Array | undefined> {
    if (!/^[a-f0-9]{64}$/.test(digest)) return;
    try {
      const response = await fetch(this.root + 'objects/' + digest + suffix, { signal: AbortSignal.timeout(10000) });
      if (!response.ok) return;
      const data = await response.arrayBuffer();
      const hash = new Uint8Array(await crypto.subtle.digest('SHA-256', data));
      if (Array.from(hash, b => b.toString(16).padStart(2, '0')).join('') === digest) return new Uint8Array(data);
    } catch { /* the core can build it from source */ }
  }

  /** Fetch the index in parallel with the sources needed for validation. */
  prepare(): void {
    this.index ??= this.load();
  }

  async model(path: string): Promise<Uint8Array | undefined> {
    this.prepare();
    const index = await this.index;
    const solution = index?.solutions?.[path];
    if (solution) {
      const bytes = await this.asset(solution, '.svs');
      if (bytes) return bytes;
    }
    const digest = index?.models[path];
    if (digest) return this.asset(digest, '.svo');
  }

  get hasSurfaces(): boolean { return !!this.current; }

  surfaces(keys: string[], store: SurfaceStore | null): Promise<Map<string, Uint8Array>> {
    const local = store?.get(keys) ?? Promise.resolve(new Map<string, Uint8Array>());
    const index = this.current;
    if (!index) return local;
    return local.catch(() => new Map<string, Uint8Array>()).then(async hits => {
      await Promise.all(keys.map(async key => {
        if (hits.has(key) || !index.surfaces[key]) return;
        const bytes = await this.asset(index.surfaces[key], '.surface');
        if (bytes) {
          hits.set(key, bytes);
          void store?.put(key, bytes).catch(() => {});
        }
      }));
      return hits;
    });
  }
}

export const published = new Published(coreIdentity());
