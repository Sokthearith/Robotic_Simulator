/**
 * Network devices (ADR-0010): an address as typed and as shown, the recent
 * addresses and the notice the wizard remembers in this browser.
 */
/** A network device's address (ADR-0010). */
export interface NetAddress {
  host: string;
  port: number;
}

/** The port a network board listens on unless its config says otherwise (ADR-0010). */
export const DEFAULT_TCP_PORT = 5757;
/** Recent network addresses kept. */
export const MAX_RECENT = 5;

/**
 * Where the wizard keeps what it remembers in this browser: recent network
 * addresses and that the network notice was read. By default `browserMemory()`
 * (localStorage); tests pass a map. Nothing in it is needed: it can be empty,
 * or fail.
 */
export interface WizardMemory {
  get(key: string): string | null;
  set(key: string, value: string): void;
}

export const RECENT_KEY = 'robosim.wizard.recentAddresses';
export const NOTICE_KEY = 'robosim.wizard.networkNoticeRead';

/** localStorage, when the browser allows it; otherwise nothing is remembered. */
export function browserMemory(): WizardMemory {
  return {
    get(key) {
      try {
        return window.localStorage.getItem(key);
      } catch {
        return null;
      }
    },
    set(key, value) {
      try {
        window.localStorage.setItem(key, value);
      } catch {
        // private window, blocked storage: just don't remember
      }
    },
  };
}

/** Remembers nothing. */
export const NO_MEMORY: WizardMemory = {
  get: () => null,
  set: () => undefined,
};

/** ADR-0010: said before the first network connect. */
export const NETWORK_NOTICE =
  'Anyone on this network could connect to this device. Use it only on a network you trust, and keep the E-stop within reach.';

/**
 * The address fields as typed → an address, or why not (null error and null
 * address: nothing typed yet). `host` may carry the port (`robot.local:5757`,
 * `[fe80::1]:5757`); an empty port means 5757.
 */
export function parseNetAddress(
  hostText: string,
  portText: string,
): { address: NetAddress | null; error: string | null } {
  let host = hostText.trim();
  let portPart = portText.trim();
  if (!host) return { address: null, error: null };
  if (/^[a-z][a-z0-9+.-]*:\/\//i.test(host))
    return {
      address: null,
      error: 'Type only the address, without http:// (for example 192.168.1.40).',
    };
  if (/[\s/?#@]/.test(host))
    return {
      address: null,
      error: 'An address has no spaces, slashes or paths: a name like robot.local or an IP address.',
    };
  const withPort = /^(?:\[([^\]]+)\]|([^:]+)):(\d+)$/.exec(host);
  if (withPort) {
    if (portPart !== '' && portPart !== withPort[3])
      return {
        address: null,
        error: `The address says port ${withPort[3]!} and the Port field ${portPart}: give the port once.`,
      };
    host = (withPort[1] ?? withPort[2])!;
    portPart = withPort[3]!;
  } else if (host.startsWith('[') && host.endsWith(']')) {
    host = host.slice(1, -1);
  }
  if (!host || host.length > 253) return { address: null, error: 'That address is too long.' };
  // What the backend accepts (api/schemas.py `_check_host`): an IP address, or a name of
  // dot-separated labels made of letters, digits and inner hyphens.
  if (host.includes(':') ? !isIpv6(host) : !isHostName(host))
    return {
      address: null,
      error: host.includes(':')
        ? "That isn't an IPv6 address. Put a port in the Port field, not after a name."
        : 'A name uses only letters, digits, hyphens and dots between its parts, like robot.local or my-robot-1.local.',
    };
  const port = portPart === '' ? DEFAULT_TCP_PORT : Number(portPart);
  if (!/^\d+$/.test(portPart === '' ? '0' : portPart) || !Number.isInteger(port) || port < 1 || port > 65535)
    return {
      address: null,
      error: 'The port is a whole number from 1 to 65535 (5757 unless your board says otherwise).',
    };
  return { address: { host, port }, error: null };
}

const HOST_LABEL = /^(?!-)[A-Za-z0-9-]{1,63}(?<!-)$/;

/** A host name (or an IPv4 address, which has the same shape): `robot.local`, `192.168.1.40`. */
function isHostName(host: string): boolean {
  return host
    .replace(/\.$/, '')
    .split('.')
    .every((label) => HOST_LABEL.test(label));
}

/** An IPv6 address, with an optional zone (`fe80::1%eth0`), as the URL parser reads one. */
function isIpv6(host: string): boolean {
  const [addr, zone, ...rest] = host.split('%');
  if (rest.length || zone === '' || (zone !== undefined && !/^[A-Za-z0-9_.-]+$/.test(zone))) return false;
  // Only hex digits, colons and dots: the URL parser alone would take `::1]\` (a backslash ends its host).
  if (!/^[0-9A-Fa-f:.]+$/.test(addr!)) return false;
  try {
    return new URL(`http://[${addr!}]/`).hostname.startsWith('[');
  } catch {
    return false;
  }
}

/** `robot.local:5757`, `[fe80::1]:5757`. */
export function formatAddress(a: NetAddress): string {
  return a.host.includes(':') ? `[${a.host}]:${a.port}` : `${a.host}:${a.port}`;
}

export function sameAddress(a: NetAddress, b: NetAddress): boolean {
  return a.host.toLowerCase() === b.host.toLowerCase() && a.port === b.port;
}

export function loadRecent(memory: WizardMemory): NetAddress[] {
  try {
    const data: unknown = JSON.parse(memory.get(RECENT_KEY) ?? '[]');
    if (!Array.isArray(data)) return [];
    return data
      .filter(
        (a): a is NetAddress =>
          typeof a === 'object' && a !== null && typeof a.host === 'string' && Number.isInteger(a.port),
      )
      .map((a) => ({ host: a.host, port: a.port }))
      .slice(0, MAX_RECENT);
  } catch {
    return [];
  }
}
