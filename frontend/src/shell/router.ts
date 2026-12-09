/**
 * The app's places and their hash routes (Phase 8 S1, ADR-0031):
 * `#/build`, `#/simulate` (the default), `#/hardware`, `#/lab`, each with an
 * optional sub-path (`#/build/hardware` is the editor's Hardware tab).
 *
 * Hash routes need no server support and keep the query (`?robot=`,
 * `?theme=`, `?selftest`) untouched. Back and forward fire `hashchange`
 * (or only `popstate` when the query changed too); the router follows both.
 * `parseRoute` and `routeHash` are pure
 * (unit-tested in `tests/unit/router.test.ts`).
 */

export const PLACES = ['build', 'simulate', 'hardware', 'lab'] as const;
export type Place = (typeof PLACES)[number];

export const DEFAULT_PLACE: Place = 'simulate';

export interface Route {
  place: Place;
  /** What follows the place, e.g. `hardware` in `#/build/hardware`; '' for none. */
  sub: string;
}

/** The route a hash names; anything unknown is the default place. */
export function parseRoute(hash: string): Route {
  const parts = hash
    .replace(/^#\/?/, '')
    .split('/')
    .filter((p) => p !== '');
  const place = parts[0]?.toLowerCase() ?? '';
  if (!(PLACES as readonly string[]).includes(place)) return { place: DEFAULT_PLACE, sub: '' };
  return { place: place as Place, sub: parts.slice(1).join('/') };
}

/** The hash for a route: `#/build/hardware`, `#/lab`. */
export function routeHash(route: Route): string {
  return route.sub ? `#/${route.place}/${route.sub}` : `#/${route.place}`;
}

/** True when the hash is already in the app's own form (not empty, not an old `#tab`). */
export function isCanonical(hash: string): boolean {
  return routeHash(parseRoute(hash)) === hash;
}

export type RouteListener = (route: Route, previous: Route | null) => void;

/** Follows `location.hash`; `go` adds a history entry, `replace` doesn't. */
export class Router {
  private current: Route | null = null;
  private readonly listeners = new Set<RouteListener>();

  constructor(private readonly win: Window = window) {
    win.addEventListener('hashchange', () => this.sync());
    // Back/Forward between entries whose query differs too (e.g. `?robot=` changed) fire only popstate.
    win.addEventListener('popstate', () => this.sync());
  }

  get route(): Route {
    return this.current ?? parseRoute(this.win.location.hash);
  }

  /** Listen to route changes; call `start()` once every listener is in. */
  subscribe(listener: RouteListener): () => void {
    this.listeners.add(listener);
    return () => this.listeners.delete(listener);
  }

  /** Read the hash once and tell the listeners. */
  start(): void {
    this.sync();
  }

  /** Go to a route: a new history entry (Back returns). */
  go(route: Route): void {
    const hash = routeHash(route);
    if (this.win.location.hash === hash) return;
    this.win.location.hash = hash; // fires hashchange
  }

  /** Change the sub-path in place (no history entry, no listener call): e.g. the editor's tab. */
  replaceSub(sub: string): void {
    const route = { place: this.route.place, sub };
    this.writeHash(routeHash(route));
    this.current = route;
  }

  /** Rewrite the hash without a history entry or a `hashchange`. */
  private writeHash(hash: string): void {
    const url = new URL(this.win.location.href);
    url.hash = hash;
    this.win.history.replaceState(this.win.history.state, '', url);
  }

  private sync(): void {
    const { hash } = this.win.location;
    // No hash, an old `#tab` or an unknown place: write the route it stands for.
    if (!isCanonical(hash)) this.writeHash(routeHash(parseRoute(hash)));
    const next = parseRoute(hash);
    const previous = this.current;
    if (previous && previous.place === next.place && previous.sub === next.sub) return;
    this.current = next;
    for (const listener of [...this.listeners]) listener(next, previous);
  }
}
