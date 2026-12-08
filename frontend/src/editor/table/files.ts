/**
 * The editor's local file helpers (P6-T7): start a download, and the largest
 * URDF it reads. Every call to the backend (open, save, import, export,
 * preview) is in `api/rest.ts`.
 */

/** Let the browser save `text` as `filename` (a download, no server round trip). */
export function download(filename: string, text: string, type = 'application/xml'): void {
  const url = URL.createObjectURL(new Blob([text], { type }));
  const a = document.createElement('a');
  a.href = url;
  a.download = filename;
  a.hidden = true;
  document.body.append(a);
  a.click();
  a.remove();
  setTimeout(() => URL.revokeObjectURL(url), 10_000);
}

/** The largest URDF the editor reads (the backend refuses bodies over 2 MB). */
export const MAX_URDF_BYTES = 2 * 1024 * 1024 - 1024;
