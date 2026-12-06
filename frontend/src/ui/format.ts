/** Display formatting, unchanged from v4. */

/** A joint value in its UI unit: "+12.3°", "-4.0°", "150.0mm". */
export function fmtJoint(val: number, unit: string): string {
  return `${val >= 0 && unit !== 'mm' ? '+' : ''}${val.toFixed(1)}${unit}`;
}

/** A coordinate in metres: "+0.26 m". */
export function fmtM(v: number): string {
  return `${v >= 0 ? '+' : ''}${v.toFixed(2)} m`;
}
