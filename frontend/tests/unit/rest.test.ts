import { afterEach, describe, expect, it, vi } from 'vitest';
import {
  RestError,
  checkProfile,
  deleteRobot,
  fetchHardwareCatalog,
  fetchUrdf,
  importUrdf,
  makeSketch,
  meshUrl,
  openDraft,
  previewDraft,
  saveProfile,
  saveRobot,
  urdfUrl,
  validateDraft,
} from '../../src/api/rest';

type Call = { url: string; method: string; body: unknown };

/** Replace `fetch`: record each call and answer `reply`. */
function serve(reply: () => Response): Call[] {
  const calls: Call[] = [];
  vi.stubGlobal('fetch', (url: string, init: RequestInit = {}) => {
    calls.push({ url, method: init.method ?? 'GET', body: init.body ? JSON.parse(init.body as string) : undefined });
    return Promise.resolve(reply());
  });
  return calls;
}

const ok = (data: unknown): Response => new Response(JSON.stringify(data), { status: 200 });

afterEach(() => vi.unstubAllGlobals());

describe('the robot editor calls', () => {
  it('send the request each route expects and return the reply', async () => {
    const calls = serve(() => ok({ problems: [{ path: 'joints[0].dh.a', message: 'not a length' }] }));
    const draft = { name: 'my_arm' };
    expect(await validateDraft(draft)).toEqual([{ path: 'joints[0].dh.a', message: 'not a length' }]);
    expect(await checkProfile({ robot: 'my_arm' })).toHaveLength(1);
    await previewDraft(draft);
    await previewDraft(draft, [0.1, -0.2]);
    await openDraft('my arm');
    await saveRobot('my arm', draft);
    await deleteRobot('my_arm');
    await importUrdf('<robot name="r"/>');
    await fetchHardwareCatalog();
    await saveProfile('bench', { robot: 'my_arm' });
    await makeSketch({ robot: 'my_arm' });
    expect(calls).toEqual([
      { url: '/api/editor/validate', method: 'POST', body: { robot: draft } },
      { url: '/api/editor/hardware/check', method: 'POST', body: { profile: { robot: 'my_arm' } } },
      { url: '/api/editor/preview', method: 'POST', body: { robot: draft } },
      { url: '/api/editor/preview', method: 'POST', body: { robot: draft, q: [0.1, -0.2] } },
      { url: '/api/editor/robots/my%20arm/draft', method: 'GET', body: undefined },
      { url: '/api/editor/robots/my%20arm', method: 'PUT', body: { robot: draft } },
      { url: '/api/editor/robots/my_arm', method: 'DELETE', body: undefined },
      { url: '/api/editor/urdf/import', method: 'POST', body: { urdf: '<robot name="r"/>' } },
      { url: '/api/editor/hardware/catalog', method: 'GET', body: undefined },
      { url: '/api/editor/profiles/bench', method: 'PUT', body: { profile: { robot: 'my_arm' } } },
      { url: '/api/editor/hardware/sketch', method: 'POST', body: { profile: { robot: 'my_arm' } } },
    ]);
  });

  it('build download and mesh URLs that keep the path but escape names', async () => {
    expect(urdfUrl('two_link_arm')).toBe('/api/editor/robots/two_link_arm.urdf');
    expect(meshUrl('my arm', 'demo/upper arm.glb')).toBe('/api/robots/my%20arm/meshes/demo/upper%20arm.glb');
    serve(() => new Response('<robot name="two_link_arm"/>', { status: 200 }));
    expect(await fetchUrdf('two_link_arm')).toEqual({ text: '<robot name="two_link_arm"/>', warnings: [] });
  });

  it('keep the URDF warnings header, and the file when the header is malformed', async () => {
    const urdf = (header: string): Response =>
      new Response('<robot name="r"/>', { status: 200, headers: { 'X-Urdf-Warnings': header } });
    serve(() => urdf('["mesh scale dropped", "J\\u00b0"]'));
    expect(await fetchUrdf('r')).toEqual({ text: '<robot name="r"/>', warnings: ['mesh scale dropped', 'J°'] });
    serve(() => urdf('not json'));
    expect(await fetchUrdf('r')).toEqual({ text: '<robot name="r"/>', warnings: [] });
  });

  it('open a robot file as a draft, with the reply as it is', async () => {
    const reply = { name: 'scara', source: 'builtin', robot: { name: 'scara' } };
    serve(() => ok(reply));
    expect(await openDraft('scara')).toEqual(reply);
    serve(() => new Response(JSON.stringify({ detail: "no robot named 'nope'" }), { status: 404 }));
    await expect(openDraft('nope')).rejects.toMatchObject({ status: 404, message: "no robot named 'nope'" });
  });

  it("raise a RestError with the server's plain words", async () => {
    serve(() => new Response(JSON.stringify({ detail: "URDF import isn't built yet" }), { status: 501 }));
    const err = await importUrdf('<robot/>').catch((e: unknown) => e);
    expect(err).toBeInstanceOf(RestError);
    expect(err).toMatchObject({ status: 501, message: "URDF import isn't built yet", url: '/api/editor/urdf/import' });
  });

  it('keep the status line when the error body is not JSON', async () => {
    serve(() => new Response('Bad gateway', { status: 502 }));
    await expect(validateDraft({})).rejects.toThrow('POST /api/editor/validate -> HTTP 502');
  });
});
