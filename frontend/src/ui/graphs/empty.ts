/**
 * The dock's empty states (UI_DESIGN.md §2 and §5: every empty state offers
 * its next action). Pure: no DOM.
 */

export interface EmptyInput {
  /** Connected devices and the fields each streams (`hw.device` `telemetry`). */
  devices: { device: string; telemetry: readonly string[] }[];
  /** Joints mapped to a channel in this tab. */
  mapped: readonly { joint: string; device: string }[];
  /** Joints chosen for charts. */
  selected: readonly string[];
  /** Selected joints that have received at least one sample. */
  withData: readonly string[];
}

export interface EmptyState {
  /** Short, shown in bold. */
  title: string;
  text: string;
  /** The next action's button, if it is a button (else the text says what to do). */
  action: 'connect' | 'map' | null;
}

/** What the dock says instead of charts, or null when there is something to draw. */
export function emptyState(s: EmptyInput): EmptyState | null {
  if (!s.devices.length) {
    return {
      title: 'No telemetry yet.',
      text: "Connect a device to see each joint's target, position and error here, live. (Simulated joints have no telemetry.)",
      action: 'connect',
    };
  }
  if (!s.mapped.length) {
    return {
      title: 'No telemetry yet.',
      text: "The device is connected, but no joint is mapped to one of its channels. Map the robot's joints in the connect wizard.",
      action: 'map',
    };
  }
  if (!s.selected.length) {
    return { title: 'No joint chosen.', text: 'Tick a joint above to see its graphs.', action: null };
  }
  if (s.withData.length) return null;
  const devices = [...new Set(s.mapped.filter((m) => s.selected.includes(m.joint)).map((m) => m.device))];
  const silent = s.devices.filter((d) => devices.includes(d.device) && d.telemetry.length === 0);
  if (silent.length) {
    return {
      title: 'No telemetry yet.',
      text: `${silent.map((d) => d.device).join(', ')} sends no telemetry right now. Check the connection (status bar), or reconnect it in the connect wizard.`,
      action: 'map',
    };
  }
  return {
    title: 'Waiting for telemetry…',
    text: `Nothing from ${devices.join(', ') || 'the device'} yet. The graphs start with the first frame.`,
    action: null,
  };
}
