/**
 * The Build place (Phase 8 S1, ADR-0031): the robot editor
 * (`editor/mount.ts`), imported and mounted the first time it is needed. The
 * editor's tab is the route's sub-path (`#/build/hardware`).
 */
import type { App } from '../../app/controller';
import type { EditorHandle } from '../../editor/mount';
import { byId } from '../../ui/dom';
import type { Router } from '../router';

export interface BuildPlaceDeps {
  app: App;
  router: Router;
}

export interface BuildPlace {
  /** Mount the editor (once); resolves when its markup, `#editor-hardware` included, exists. */
  load(): Promise<EditorHandle>;
  /** Build is the place shown: show the tab the route names. */
  show(): void;
}

export function mountBuildPlace({ app, router }: BuildPlaceDeps): BuildPlace {
  let editor: Promise<EditorHandle> | null = null;

  /** *Try in the simulator*: go to Simulate with this robot, and keep it in the URL. */
  const openInSimulator = (name: string): void => {
    router.go({ place: 'simulate', sub: '' });
    const url = new URL(location.href);
    url.searchParams.set('robot', name);
    history.replaceState(history.state, '', url);
    void app.openNewRobot(name);
  };

  const load = (): Promise<EditorHandle> => {
    editor ??= import('../../editor/mount').then(({ mountEditor }) =>
      mountEditor(byId('build-body'), {
        onTabShown: (tab) => {
          if (router.route.place === 'build') router.replaceSub(tab);
        },
        openInSimulator,
      }),
    );
    return editor;
  };

  return {
    load,
    show() {
      void load().then((handle) => {
        if (router.route.place === 'build') handle.show(router.route.sub);
      });
    },
  };
}
